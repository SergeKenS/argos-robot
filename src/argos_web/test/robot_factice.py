"""Robot factice : la page web contre le VRAI code du robot, sans ROS ni matériel.

Tourne sur n'importe quel PC (Windows compris), en Python seul :
  - le vrai répartiteur (argos_mission), avec ses vrais rôles ;
  - le vrai nœud tourelle (argos_base), branché sur un faux ESP32 qui se comporte
    comme le croquis suivi_fluide.ino (mouvement progressif, lignes « P », sonde) ;
  - à la place de ROS : un faux rclpy (messages, éditeurs, abonnements,
    minuteries) ;
  - à la place de rosbridge : un faux serveur rosbridge (protocole v2, port 9090) ;
  - à la place de Nav2, AMCL, pont_moteurs : un corps simulé (il roule vers le but,
    obéit à cmd_vel, publie l'odométrie) et une carte inventée (test/cartes/) ;
  - à la place du nœud camera : une image de synthèse (port 8081) ;
  - la page elle-même, servie sur le port 8080.

Ce que ce banc ne montre pas : le vrai Nav2 (trajets, obstacles), le vrai
rosbridge (détails de QoS), le vrai matériel. Pour cela : simulation Gazebo et
recette du robot (outils/recette_robot.py).

Usage (depuis la racine du dépôt) :
  python src/argos_web/test/robot_factice.py            puis http://localhost:8080
  python src/argos_web/test/robot_factice.py --place    robot déjà placé sur la carte
Les tests de la page (test_page.py) le démarrent eux-mêmes et y injectent des pannes
(ESP32 muet, répartiteur arrêté...).
"""
import argparse
import asyncio
import enum
import importlib
import io
import itertools
import json
import math
import os
import queue
import shutil
import sys
import tempfile
import threading
import time
import types
from functools import partial
from http.server import BaseHTTPRequestHandler, SimpleHTTPRequestHandler, ThreadingHTTPServer

import websockets
import yaml

RACINE = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
DOSSIER_WEB = os.path.join(RACINE, 'src', 'argos_web', 'web')
for paquet in ('argos_mission', 'argos_base', 'argos_vision'):
    sys.path.insert(0, os.path.join(RACINE, 'src', paquet))


# =============================================================================
# 1. Faux ROS : messages, bus, nœuds, rclpy
# =============================================================================

class Msg(types.SimpleNamespace):
    """Message ROS factice : tout champ inconnu est un message vide (comme Objet)."""

    def __getattr__(self, nom):
        if nom.startswith('__'):
            raise AttributeError(nom)
        valeur = Msg()
        setattr(self, nom, valeur)
        return valeur


def type_message(_nom):
    """Classe de message : Msg(**champs). Request() pour les services."""
    classe = type('Message', (Msg,), {})
    classe.Request = Msg
    return classe


def vers_dict(objet):
    """Message → dict JSON (pour rosbridge)."""
    if isinstance(objet, types.SimpleNamespace):
        return {k: vers_dict(v) for k, v in vars(objet).items()}
    if isinstance(objet, (list, tuple)):
        return [vers_dict(v) for v in objet]
    return objet


def depuis_dict(donnees):
    """dict JSON (venu de la page) → message."""
    if isinstance(donnees, dict):
        return Msg(**{k: depuis_dict(v) for k, v in donnees.items()})
    if isinstance(donnees, list):
        return [depuis_dict(v) for v in donnees]
    return donnees


def nom_complet(nom):
    return nom if nom.startswith('/') else '/' + nom


class Bus:
    """Tous les topics : relie éditeurs, abonnements des nœuds et clients rosbridge."""

    def __init__(self):
        """Aucun topic au départ."""
        self.verrou = threading.Lock()
        self.abonnements = {}        # topic → [(nœud, fonction)]
        self.ponts = []              # fonctions appelées pour chaque message (rosbridge)
        self.espions = {}            # topic → [messages] : ce que les tests veulent voir
        self.compteurs_ponts = {}    # topic → nombre d'abonnés rosbridge

    def abonner(self, noeud, topic, fonction):
        with self.verrou:
            self.abonnements.setdefault(nom_complet(topic), []).append((noeud, fonction))

    def publier(self, topic, message, source=None):
        topic = nom_complet(topic)
        with self.verrou:
            abonnes = list(self.abonnements.get(topic, []))
            ponts = list(self.ponts)
            if topic in self.espions:
                self.espions[topic].append(vers_dict(message))
        for noeud, fonction in abonnes:
            noeud.a_faire.put((fonction, message))
        if source != 'pont':
            for pont in ponts:
                pont(topic, message)

    def abonnes(self, topic):
        topic = nom_complet(topic)
        with self.verrou:
            return len(self.abonnements.get(topic, [])) + self.compteurs_ponts.get(topic, 0)

    def espionner(self, topic):
        """Les messages publiés sur ce topic à partir de maintenant (liste vivante)."""
        with self.verrou:
            return self.espions.setdefault(nom_complet(topic), [])


BUS = Bus()


class Editeur:
    def __init__(self, topic):
        """Éditeur d'un topic du bus."""
        self.topic = topic

    def publish(self, message):
        BUS.publier(self.topic, message)

    def get_subscription_count(self):
        return BUS.abonnes(self.topic)


class Journal:
    def __init__(self, nom):
        """Journal d'un nœud (terminal)."""
        self.nom = nom
        self.silencieux = False

    def _ecrire(self, niveau, texte):
        if not self.silencieux:
            print(f'[{niveau}] [{self.nom}] {texte}', flush=True)

    def info(self, texte):
        self._ecrire('INFO', texte)

    def warn(self, texte):
        self._ecrire('WARN', texte)

    def error(self, texte):
        self._ecrire('ERROR', texte)


class Futur:
    """Futur déjà résolu (réponse de service immédiate)."""

    def __init__(self, resultat):
        """Résultat connu d'avance."""
        self._resultat = resultat

    def result(self):
        return self._resultat

    def add_done_callback(self, fonction):
        fonction(self)


class Noeud:
    """Faux rclpy.node.Node : file de réceptions, minuteries, services factices."""

    def __init__(self, node_name='', **_):
        """Nœud sans rien."""
        self.nom = node_name
        self.a_faire = queue.Queue()
        self.minuteries = []
        self.parametres = PARAMETRES.get(node_name, {})
        self.journal = Journal(node_name)

    def declare_parameter(self, nom, defaut=None):
        return types.SimpleNamespace(value=self.parametres.get(nom, defaut))

    def create_publisher(self, _type, topic, _qos):
        return Editeur(topic)

    def create_subscription(self, _type, topic, fonction, _qos, raw=False):
        BUS.abonner(self, topic, fonction)

    def create_timer(self, periode, fonction):
        minuterie = types.SimpleNamespace(timer_period_ns=int(periode * 1e9), fonction=fonction,
                                          prochaine=time.monotonic() + periode)
        self.minuteries.append(minuterie)
        return minuterie

    def destroy_timer(self, minuterie):
        if minuterie in self.minuteries:
            self.minuteries.remove(minuterie)

    def create_client(self, _type, nom):
        return ClientService(nom)

    def count_publishers(self, topic):
        return 1 if nom_complet(topic) == '/scan' else 0

    def get_logger(self):
        return self.journal

    def get_clock(self):
        return types.SimpleNamespace(now=lambda: types.SimpleNamespace(
            to_msg=lambda: Msg(sec=int(time.time()), nanosec=0)))

    def destroy_node(self):
        pass

    def tourner_une_fois(self, delai):
        """Exécute une réception en attente, ou une minuterie échue, ou attend."""
        maintenant = time.monotonic()
        for minuterie in list(self.minuteries):
            if minuterie.prochaine <= maintenant:
                minuterie.prochaine = maintenant + minuterie.timer_period_ns / 1e9
                minuterie.fonction()
                return
        try:
            fonction, message = self.a_faire.get(timeout=delai)
        except queue.Empty:
            return
        fonction(message)


class ClientService:
    """Client de service factice (état de cycle de vie de bt_navigator)."""

    def __init__(self, nom):
        """Service toujours présent."""
        self.nom = nom

    def service_is_ready(self):
        return CORPS.navigation_lancee

    def call_async(self, _requete):
        etat = 3 if CORPS.place_une_fois and CORPS.nav_active else 2   # actif une fois placé
        return Futur(Msg(current_state=Msg(id=etat)))


PARAMETRES = {}
ARRET = threading.Event()


def spin_once(noeud, timeout_sec=0.1):
    noeud.tourner_une_fois(timeout_sec)


def faux_rclpy():
    """Modules qui remplacent ROS, installés dans sys.modules."""
    msg = type_message
    module = types.ModuleType
    rclpy = module('rclpy')
    rclpy.spin_once = spin_once
    rclpy.ok = lambda: not ARRET.is_set()
    rclpy.init = rclpy.shutdown = lambda **_: None
    qos = types.SimpleNamespace(QoSProfile=lambda **_: None,
                                DurabilityPolicy=types.SimpleNamespace(TRANSIENT_LOCAL=1),
                                ReliabilityPolicy=types.SimpleNamespace(RELIABLE=1))
    return {
        'rclpy': rclpy,
        'rclpy.node': types.SimpleNamespace(Node=Noeud),
        'rclpy.qos': qos,
        'rclpy.signals': types.SimpleNamespace(SignalHandlerOptions=Msg()),
        'rclpy.serialization': types.SimpleNamespace(deserialize_message=lambda brut, _t: brut),
        'rclpy.executors': types.SimpleNamespace(ExternalShutdownException=RuntimeError),
        'ament_index_python': module('ament_index_python'),
        'ament_index_python.packages': types.SimpleNamespace(
            get_package_share_directory=lambda _: '/factice'),
        'geometry_msgs': module('geometry_msgs'),
        'geometry_msgs.msg': types.SimpleNamespace(
            PoseStamped=msg('PoseStamped'), PoseWithCovarianceStamped=msg('Pose'),
            Twist=msg('Twist'), Vector3=msg('Vector3')),
        'lifecycle_msgs': module('lifecycle_msgs'),
        'lifecycle_msgs.msg': types.SimpleNamespace(State=Msg(PRIMARY_STATE_ACTIVE=3)),
        'lifecycle_msgs.srv': types.SimpleNamespace(GetState=msg('GetState')),
        'nav_msgs': module('nav_msgs'),
        'nav_msgs.msg': types.SimpleNamespace(OccupancyGrid=msg('Grille'), Odometry=msg('Odom')),
        'sensor_msgs': module('sensor_msgs'),
        'sensor_msgs.msg': types.SimpleNamespace(LaserScan=msg('Scan')),
        'std_msgs': module('std_msgs'),
        'std_msgs.msg': types.SimpleNamespace(String=msg('String')),
        'nav2_simple_commander': module('nav2_simple_commander'),
        'nav2_simple_commander.robot_navigator': types.SimpleNamespace(
            BasicNavigator=Navigateur, TaskResult=Resultat),
        'argos_mission.cycle_de_vie': faux_cycle_de_vie(),
        'argos_mission.competences.nav_libre': types.SimpleNamespace(NavLibre=NavLibreFactice),
    }


# =============================================================================
# 2. Corps simulé (remplace Nav2, AMCL, pont_moteurs, le LiDAR)
# =============================================================================

class Resultat(enum.Enum):
    SUCCEEDED = 1
    CANCELED = 2
    FAILED = 3


class Corps:
    """Position du robot, trajets « Nav2 », conduite cmd_vel, odométrie, AMCL."""

    VITESSE = 1.0          # m/s pendant un trajet (plus vite que le vrai : tests rapides)

    def __init__(self):
        """Robot au point « base » de la carte d'essai, pas encore placé."""
        self.verrou = threading.Lock()
        self.x, self.y, self.t = 9.13, -10.41, 2.08
        self.v = self.w = 0.0
        self.heure_cmd = 0.0
        self.but = None            # (x, y, theta) visé par Nav2
        self.resultat = None
        self.place = False
        self.place_une_fois = False
        self.navigation_lancee = True     # serveurs Nav2 présents
        self.nav_active = True     # panne : Nav2 resté inactif (démarrage abandonné)
        self.lidar = True
        self.grille = None         # carte (occupation) pour refuser un but dans un mur
        self.heure_amcl = 0.0
        self.amcl_repond = True    # panne : AMCL ne reprend pas une position donnée

    def demarrer(self):
        BUS.abonner(NOEUD_CORPS, 'cmd_vel', self.recevoir_cmd)
        BUS.abonner(NOEUD_CORPS, 'cmd_vel_nav', self.recevoir_cmd)
        BUS.abonner(NOEUD_CORPS, 'initialpose', self.recevoir_placement)
        threading.Thread(target=self.boucle, daemon=True).start()

    def recevoir_cmd(self, msg):
        with self.verrou:
            self.v, self.w = float(msg.linear.x), float(msg.angular.z)
            self.heure_cmd = time.monotonic()

    def recevoir_placement(self, msg):
        p = msg.pose.pose
        with self.verrou:
            self.x, self.y = float(p.position.x), float(p.position.y)
            self.t = 2 * math.atan2(float(p.orientation.z), float(p.orientation.w))
        self.place = self.place_une_fois = True
        # AMCL répond peu après (au scan suivant du LiDAR).
        if self.amcl_repond:
            threading.Timer(0.3, self.publier_amcl).start()

    def libre(self, x, y):
        """True si le point est dans une case libre de la carte."""
        g = self.grille
        if g is None:
            return True
        info = g['info']
        col = int((x - info['origin']['position']['x']) / info['resolution'])
        lig = int((y - info['origin']['position']['y']) / info['resolution'])
        if not (0 <= col < info['width'] and 0 <= lig < info['height']):
            return False
        return g['data'][lig * info['width'] + col] == 0

    def aller(self, x, y, theta):
        if not self.place or not self.navigation_lancee or not self.nav_active:
            return False                   # Nav2 inactif tant que le robot n'est pas placé
        with self.verrou:
            self.but, self.resultat = (x, y, theta), None
        return True

    def annuler(self):
        with self.verrou:
            if self.but is not None:
                self.but, self.resultat = None, Resultat.CANCELED

    def boucle(self):
        periode = 0.05
        while not ARRET.is_set():
            time.sleep(periode)
            with self.verrou:
                if self.but is not None:
                    self.suivre_but(periode)
                elif time.monotonic() - self.heure_cmd < 0.5:     # chien de garde des roues
                    self.t += self.w * periode
                    self.x += self.v * math.cos(self.t) * periode
                    self.y += self.v * math.sin(self.t) * periode
                else:
                    self.v = self.w = 0.0
            self.publier_odom()
            if self.lidar:
                BUS.publier('scan', Msg(ranges=[2.0] * 360))   # LiDAR factice : un cercle à 2 m
            if self.place and time.monotonic() - self.heure_amcl > 0.5 and (
                    self.but is not None or self.v or self.w):
                self.publier_amcl()

    def suivre_but(self, periode):
        bx, by, bt = self.but
        if not self.libre(bx, by):
            self.but, self.resultat = None, Resultat.FAILED
            return
        d = math.hypot(bx - self.x, by - self.y)
        pas = self.VITESSE * periode
        if d <= pas:
            self.x, self.y, self.t = bx, by, bt
            self.but, self.resultat = None, Resultat.SUCCEEDED
            self.v = self.w = 0.0
            return
        self.t = math.atan2(by - self.y, bx - self.x)
        self.x += (bx - self.x) / d * pas
        self.y += (by - self.y) / d * pas
        self.v, self.w = self.VITESSE, 0.0

    def pose(self):
        return Msg(position=Msg(x=self.x, y=self.y, z=0.0),
                   orientation=Msg(x=0.0, y=0.0, z=math.sin(self.t / 2), w=math.cos(self.t / 2)))

    def publier_odom(self):
        BUS.publier('odom', Msg(header=Msg(frame_id='odom'), pose=Msg(pose=self.pose()),
                                twist=Msg(twist=Msg(linear=Msg(x=self.v), angular=Msg(z=self.w)))))

    def publier_amcl(self):
        self.heure_amcl = time.monotonic()
        BUS.publier('amcl_pose', Msg(header=Msg(frame_id='map'),
                                     pose=Msg(pose=self.pose(), covariance=[0.0] * 36)))


class Navigateur(Noeud):
    """Faux BasicNavigator : trajets confiés au corps simulé."""

    def __init__(self, node_name=''):
        """Clients Nav2 factices."""
        super().__init__(node_name)
        self.nav_to_pose_client = types.SimpleNamespace(
            server_is_ready=lambda: CORPS.navigation_lancee,
            wait_for_server=lambda timeout_sec=0: CORPS.navigation_lancee)
        self.change_maps_srv = types.SimpleNamespace(service_is_ready=lambda: True)
        self.clear_costmap_local_srv = self.clear_costmap_global_srv = self.change_maps_srv

    def goToPose(self, pose, behavior_tree=''):
        q = pose.pose.orientation
        return CORPS.aller(pose.pose.position.x, pose.pose.position.y,
                           2 * math.atan2(q.z, q.w))

    def isTaskComplete(self):
        self.tourner_une_fois(0.1)
        return CORPS.but is None

    def cancelTask(self):
        CORPS.annuler()

    def getResult(self):
        return CORPS.resultat

    def changeMap(self, chemin):
        publier_carte(chemin)

    def clearAllCostmaps(self):
        pass

    def setInitialPose(self, pose):
        BUS.publier('initialpose', Msg(header=pose.header, pose=Msg(pose=pose.pose)))


# Ordres « redemarrer » et « eteindre » reçus (au lieu de les exécuter).
ORDRES_SYSTEME = []


def faux_cycle_de_vie():
    """cycle_de_vie.py factice : SLAM toujours d'accord, carte « enregistrée » copiée."""
    cycle = types.ModuleType('argos_mission.cycle_de_vie')
    cycle.preparer = lambda noeud: None
    cycle.demarrer = lambda noeud: True
    cycle.arreter = lambda noeud: True
    cycle.endormir = lambda noeud: True
    cycle.cartes_de_couts_actives = lambda noeud: True
    cycle.reveiller = lambda noeud, lidar_repond: True

    def redemarrer_navigation(noeud):
        noeud.attendre(lambda: False, 1.0)
        CORPS.nav_active = True
        return True
    cycle.redemarrer_navigation = redemarrer_navigation

    def sauvegarder(noeud, chemin):
        if os.path.basename(chemin) == 'maison':
            return True          # carte complétée : « maison » écrasée par elle-même
        for extension in ('.yaml', '.pgm'):
            shutil.copy(os.path.join(DOSSIER_CARTES, 'maison' + extension), chemin + extension)
        texte = open(chemin + '.yaml', encoding='utf-8').read()
        nom = os.path.basename(chemin)
        open(chemin + '.yaml', 'w', encoding='utf-8').write(
            texte.replace('maison.pgm', nom + '.pgm'))
        return True
    cycle.sauvegarder = sauvegarder

    # Mémoire de SLAM : deux fichiers témoins (de quoi « compléter » la carte ensuite).
    def ecrire_memoire(noeud, chemin):
        for extension in ('.posegraph', '.data'):
            open(chemin + extension, 'w', encoding='utf-8').write('factice')
        return True
    cycle.ecrire_memoire = ecrire_memoire
    cycle.relire_memoire = lambda noeud, chemin, x, y, theta: True
    return cycle


def lire_grille(chemin_yaml):
    """Carte au format de map_server (YAML + PGM) → message OccupancyGrid (dict)."""
    with open(chemin_yaml, encoding='utf-8') as fichier:
        meta = yaml.safe_load(fichier)
    with open(os.path.join(os.path.dirname(chemin_yaml), meta['image']), 'rb') as fichier:
        contenu = fichier.read()
    # En-tête PGM binaire (P5) : magique, largeur, hauteur, maximum, puis les pixels.
    champs, position = [], 0
    while len(champs) < 4:
        while contenu[position:position + 1].isspace():
            position += 1
        if contenu[position:position + 1] == b'#':
            position = contenu.index(b'\n', position)
            continue
        fin = position
        while not contenu[fin:fin + 1].isspace():
            fin += 1
        champs.append(contenu[position:fin])
        position = fin
    largeur, hauteur = int(champs[1]), int(champs[2])
    pixels = contenu[position + 1:position + 1 + largeur * hauteur]
    data = []
    for ligne in range(hauteur - 1, -1, -1):            # ligne 0 du message = bas de l'image
        for colonne in range(largeur):
            valeur = pixels[ligne * largeur + colonne]
            data.append(100 if valeur < 50 else 0 if valeur > 250 else -1)
    origine = meta['origin']
    return {
        'header': {'frame_id': 'map'},
        'info': {'width': largeur, 'height': hauteur, 'resolution': meta['resolution'],
                 'origin': {'position': {'x': origine[0], 'y': origine[1], 'z': 0.0},
                            'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0}}},
        'data': data,
    }


class NavLibreFactice:
    """competences/nav_libre.py factice : le vrai rôle Suivi s'en sert ; il fait rouler le
    corps simulé par cmd_vel_nav (sans Nav2 : tout droit vers la personne)."""

    def __init__(self, noeud):
        """Écoute le regard (seulement retenu pendant un suivi)."""
        self.pret, self.actif, self.trajet = True, False, False
        self.cible = self.heure_cible = None
        self.vitesse = Editeur('cmd_vel_nav')
        self.designation = Editeur('/argos/regard/designer')
        BUS.abonner(noeud, '/argos/regard/cible', self.recevoir_cible)

    def recevoir_cible(self, m):
        if self.actif:
            self.cible, self.heure_cible = json.loads(m.data), time.time()

    def demarrer(self):
        self.actif, self.trajet = True, False
        self.cible = self.heure_cible = None

    def arreter(self):
        self.freiner()
        self.actif = False

    def rouler(self, avance, rotation):
        self.vitesse.publish(Msg(linear=Msg(x=avance), angular=Msg(z=rotation)))

    def freiner(self):
        self.trajet = False
        self.rouler(0.0, 0.0)

    def suivre(self, points):
        if self.actif and points:
            self.trajet = True
            x, y, cap = CORPS.x, CORPS.y, CORPS.t
            ecart = math.remainder(math.atan2(points[-1][1] - y, points[-1][0] - x) - cap,
                                   2 * math.pi)
            self.rouler(0.4, 2.0 * ecart)

    def planifier(self, but, rappel):
        rappel([(CORPS.x, CORPS.y), but])
        return True

    def tourner(self, rotation):
        self.trajet = False
        self.rouler(0.0, rotation)

    def designer(self, texte):
        self.designation.publish(Msg(data=str(texte)))

    def en_route(self):
        return self.trajet

    def pose(self):
        return (CORPS.x, CORPS.y, CORPS.t)

    def points(self):
        return None

    def heure(self):
        return time.time()


class RegardFactice:
    """Nœud « regard » factice : pendant un suivi, deux personnes immobiles devant le robot
    au départ (1 : 2,5 m droit devant, proposée ; 2 : 3,5 m, 1 m à gauche). Il les montre
    à choisir jusqu'à un numéro reçu sur /argos/regard/designer, puis suit celle-là
    (« choix » : on rechoisit). Pannes pour les tests : mode = 'panne', 'cherche' ou 'muet'."""

    # Personne : (numéro, devant (m), à gauche (m), cadre dans l'image x1, y1, x2, y2)
    PERSONNES = ((1, 2.5, 0.0, (0.42, 0.20, 0.58, 0.95)),
                 (2, 3.5, 1.0, (0.18, 0.30, 0.30, 0.80)))

    def __init__(self, etat):
        """etat() : état publié par le répartiteur."""
        self.etat, self.mode = etat, 'suit'
        self.places, self.choisie = None, None
        self.designations = BUS.espionner('/argos/regard/designer')
        threading.Thread(target=self.boucle, daemon=True).start()

    def boucle(self):
        while not ARRET.is_set():
            time.sleep(0.1)
            lues = []
            while self.designations:            # liste vivante, remplie par le bus
                lues.append(self.designations.pop(0))
            if not (self.etat() or '').startswith('SUIVI'):
                self.places = self.choisie = None
                continue
            if self.places is None:     # les personnes sont posées au début du suivi
                c, s = math.cos(CORPS.t), math.sin(CORPS.t)
                self.places = {n: (CORPS.x + devant * c - gauche * s,
                                   CORPS.y + devant * s + gauche * c)
                               for n, devant, gauche, _ in self.PERSONNES}
            for m in lues:
                texte = m.get('data', '')
                if texte == 'choix':
                    self.choisie = None
                elif texte.isdigit() and int(texte) in self.places:
                    self.choisie = int(texte)
            if self.mode != 'muet':
                self.publier()

    def publier(self):
        from argos_vision import cible
        champs = {}
        if self.mode == 'panne':
            mode = 'panne'
        elif self.choisie is None:
            mode = 'choix'
            champs = {'personnes': 2, 'proposee': 1, 'pistes': [
                [n, *cadre, round(math.dist(self.places[n], (CORPS.x, CORPS.y)), 2)]
                for n, _, _, cadre in self.PERSONNES]}
        else:
            mode = self.mode
            x, y = self.places[self.choisie]
            champs = {'x': x, 'y': y, 'vx': 0.0, 'vy': 0.0, 'personnes': 2,
                      'age': 0.0 if mode == 'suit' else 1.0}
            if mode == 'suit':
                champs.update(sure=True, distance=math.hypot(x - CORPS.x, y - CORPS.y))
        BUS.publier(cible.TOPIC, Msg(data=cible.ecrire(time.time(), mode, **champs)))


def publier_carte(chemin_yaml):
    grille = lire_grille(chemin_yaml)
    CORPS.grille = grille
    BUS.publier('map', depuis_dict(grille))


# =============================================================================
# 3. Faux ESP32 de la tête (comme suivi_fluide.ino)
# =============================================================================

class FauxESP32:
    """Port série factice : la tête rejoint la cible à 300 °/s au plus, annonce « P »."""

    def __init__(self):
        """Tête au centre du croquis (105, 30)."""
        self.verrou = threading.Lock()
        self.position = [105.0, 30.0]
        self.cible = [105.0, 30.0]
        self.a_lire = b''
        self.heure = time.monotonic()
        self.muet = False          # panne : ne répond plus (ESP32 planté)
        self.bloque = False        # panne : n'accepte plus d'écriture
        self.lignes_recues = []

    def write(self, donnees):
        import serial
        if self.bloque:
            raise serial.SerialTimeoutException('Write timeout')
        ligne = donnees.decode().strip()
        with self.verrou:
            self.lignes_recues.append(ligne)
            if self.muet:
                return
            morceaux = ligne.split(',')
            try:
                if morceaux[0][:1].isalpha():
                    self.a_lire += 'Réglages : V 300, A 2000, G 15.0, J 2.40 2.10\n'.encode()
                else:
                    self.cible = [min(max(float(morceaux[0]), 60.0), 150.0),
                                  min(max(float(morceaux[1]), 0.0), 75.0)]
            except (ValueError, IndexError):
                pass

    @property
    def in_waiting(self):
        return len(self.a_lire)

    def read(self, taille):
        time.sleep(0.02)
        with self.verrou:
            maintenant = time.monotonic()
            duree, self.heure = maintenant - self.heure, maintenant
            if not self.muet:
                bouge = False
                for i in (0, 1):
                    ecart = self.cible[i] - self.position[i]
                    pas = 300.0 * duree
                    if abs(ecart) > 0.01:
                        self.position[i] += max(-pas, min(pas, ecart))
                        bouge = True
                if bouge:
                    self.a_lire += (f'P,{int(maintenant * 1000)},{self.position[0]:.2f},'
                                    f'{self.position[1]:.2f}\n').encode()
            morceau, self.a_lire = self.a_lire[:taille], self.a_lire[taille:]
        return morceau

    def close(self):
        pass


# =============================================================================
# 4. Faux rosbridge (protocole v2, ce que roslib.js utilise)
# =============================================================================

class Rosbridge:
    """Serveur WebSocket : la page s'abonne, publie, appelle des services."""

    def __init__(self, port):
        """Aucun client au départ."""
        self.port = port
        self.boucle = None
        self.clients = set()
        self.bloque = False          # panne : la page n'atteint plus le robot
        BUS.ponts.append(self.diffuser)

    def diffuser(self, topic, message):
        if self.boucle is None:
            return
        donnees = vers_dict(message)
        for client in list(self.clients):
            for abonnement in list(client.abonnements.get(topic, [])):
                maintenant = time.monotonic() * 1000
                if maintenant - abonnement['dernier'] < abonnement['throttle']:
                    continue
                abonnement['dernier'] = maintenant
                texte = json.dumps({'op': 'publish', 'topic': topic, 'msg': donnees})
                asyncio.run_coroutine_threadsafe(client.envoyer(texte), self.boucle)

    async def servir(self, connexion):
        client = ClientRosbridge(connexion)
        self.clients.add(client)
        try:
            async for texte in connexion:
                if not self.bloque:
                    await self.traiter(client, json.loads(texte))
        except websockets.ConnectionClosed:
            pass
        finally:
            self.clients.discard(client)
            for topic, liste in client.abonnements.items():
                BUS.compteurs_ponts[topic] = BUS.compteurs_ponts.get(topic, 0) - len(liste)

    async def traiter(self, client, message):
        op = message.get('op')
        topic = nom_complet(message.get('topic', '/')) if 'topic' in message else None
        if op == 'subscribe':
            client.abonnements.setdefault(topic, []).append({
                'id': message.get('id'), 'throttle': message.get('throttle_rate', 0) or 0,
                'dernier': 0})
            BUS.compteurs_ponts[topic] = BUS.compteurs_ponts.get(topic, 0) + 1
        elif op == 'unsubscribe':
            liste = client.abonnements.get(topic, [])
            restants = [a for a in liste if a['id'] != message.get('id')]
            if message.get('id') is None:
                restants = []
            BUS.compteurs_ponts[topic] = BUS.compteurs_ponts.get(topic, 0) - (
                len(liste) - len(restants))
            client.abonnements[topic] = restants
        elif op == 'publish':
            BUS.publier(topic, depuis_dict(message.get('msg', {})), source='pont')
        elif op == 'call_service':
            reponse = repondre_service(message.get('service', ''), message.get('args', {}))
            await client.envoyer(json.dumps({
                'op': 'service_response', 'id': message.get('id'),
                'service': message.get('service'), 'values': reponse, 'result': True}))

    def lancer(self):
        """Démarre le serveur dans son propre fil (boucle asyncio)."""
        pret = threading.Event()

        def fil():
            self.boucle = asyncio.new_event_loop()
            asyncio.set_event_loop(self.boucle)

            async def principal():
                async with websockets.serve(self.servir, '0.0.0.0', self.port,
                                            max_size=None):
                    pret.set()
                    while not ARRET.is_set():
                        await asyncio.sleep(0.2)
            self.boucle.run_until_complete(principal())
        threading.Thread(target=fil, daemon=True).start()
        pret.wait(5)

    def couper_clients(self):
        """Panne réseau : ferme les connexions des pages (elles se reconnectent seules)."""
        for client in list(self.clients):
            asyncio.run_coroutine_threadsafe(client.connexion.close(), self.boucle)


class ClientRosbridge:
    def __init__(self, connexion):
        """Une page connectée."""
        self.connexion = connexion
        self.abonnements = {}

    async def envoyer(self, texte):
        try:
            await self.connexion.send(texte)
        except websockets.ConnectionClosed:
            pass


MARGE = {'valeur': 0.25}


def repondre_service(service, arguments):
    """Services des cartes de coûts (marge de sécurité)."""
    if service.endswith('/get_parameters'):
        return {'values': [{'type': 3, 'double_value': MARGE['valeur']}]}
    if service.endswith('/set_parameters'):
        MARGE['valeur'] = arguments['parameters'][0]['value']['double_value']
        return {'results': [{'successful': True, 'reason': ''}]}
    return {}


# =============================================================================
# 5. Image de la caméra et page web
# =============================================================================

class Camera(BaseHTTPRequestHandler):
    """Flux MJPEG de synthèse (comme le nœud camera : /flux, en-tête CORS)."""

    def log_message(self, *_):
        pass

    def do_GET(self):
        from PIL import Image, ImageDraw
        if not self.path.startswith('/flux'):
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=image')
        self.send_header('Access-Control-Allow-Origin', '*')
        self.end_headers()
        try:
            while not ARRET.is_set():
                image = Image.new('RGB', (640, 360), (18, 26, 33))
                dessin = ImageDraw.Draw(image)
                bas, haut = ESP32.position
                # Le décor glisse quand la tête tourne : on voit qu'elle bouge.
                for k in range(-6, 7):
                    x = 320 + k * 60 + (bas - 105) * 8
                    dessin.line([(x, 0), (x, 360)], fill=(40, 60, 70))
                y = 180 + (haut - 30) * 6
                dessin.line([(0, y), (640, y)], fill=(80, 120, 110), width=2)
                dessin.text((20, 20), f'ROBOT FACTICE  tete {bas - 105:+.0f} / {haut - 30:+.0f}',
                            fill=(230, 234, 238))
                tampon = io.BytesIO()
                image.save(tampon, 'JPEG', quality=60)
                jpeg = tampon.getvalue()
                self.wfile.write(b'--image\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                 + str(len(jpeg)).encode() + b'\r\n\r\n' + jpeg + b'\r\n')
                time.sleep(0.2)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass


class Page(SimpleHTTPRequestHandler):
    def log_message(self, *_):
        pass

    def end_headers(self):
        self.send_header('Cache-Control', 'no-store')    # toujours la dernière version
        super().end_headers()


def serveur_http(port, gestionnaire):
    serveur = ThreadingHTTPServer(('0.0.0.0', port), gestionnaire)
    serveur.daemon_threads = True
    threading.Thread(target=serveur.serve_forever, daemon=True).start()
    return serveur


# =============================================================================
# 6. Démarrage
# =============================================================================

CORPS = Corps()
NOEUD_CORPS = None
ESP32 = FauxESP32()
DOSSIER_CARTES = None


class Factice:
    """Le robot factice démarré : ses pièces, accessibles aux tests."""

    def __init__(self, repartiteur, tourelle, rosbridge, serveurs):
        """Rassemble les pièces."""
        self.repartiteur = repartiteur
        self.tourelle = tourelle
        self.rosbridge = rosbridge
        self.serveurs = serveurs
        self.corps = CORPS
        self.esp32 = ESP32
        self.bus = BUS
        self.dossier_cartes = DOSSIER_CARTES
        self.repartiteur_suspendu = threading.Event()

    def arreter(self):
        ARRET.set()
        for serveur in self.serveurs:
            serveur.shutdown()


def tourner(noeud, factice_suspendu=None):
    while not ARRET.is_set():
        if factice_suspendu is not None and factice_suspendu.is_set():
            time.sleep(0.05)
            continue
        noeud.tourner_une_fois(0.05)


def demarrer(port_page=8080, port_rosbridge=9090, port_camera=8081, place=False,
             silencieux=False):
    """Démarre tout ; renvoie l'objet Factice (les fils tournent en arrière-plan)."""
    global NOEUD_CORPS, DOSSIER_CARTES
    DOSSIER_CARTES = tempfile.mkdtemp(prefix='argos_factice_')
    # Carte inventée (test/cartes/) : les vraies cartes restent sur le Pi.
    cartes_essai = os.path.join(os.path.dirname(__file__), 'cartes')
    for nom in ('maison.yaml', 'maison.pgm', 'maison_points.yaml'):
        shutil.copy(os.path.join(cartes_essai, nom), DOSSIER_CARTES)
    # Une deuxième carte, pour essayer « Charger la carte ».
    shutil.copy(os.path.join(cartes_essai, 'maison.pgm'),
                os.path.join(DOSSIER_CARTES, 'atelier.pgm'))
    texte = open(os.path.join(DOSSIER_CARTES, 'maison.yaml'), encoding='utf-8').read()
    open(os.path.join(DOSSIER_CARTES, 'atelier.yaml'), 'w', encoding='utf-8').write(
        texte.replace('maison.pgm', 'atelier.pgm'))
    PARAMETRES['repartiteur'] = {
        'fichier_points': os.path.join(DOSSIER_CARTES, 'maison_points.yaml')}

    for nom, module in faux_rclpy().items():
        sys.modules[nom] = module
    import argos_mission
    argos_mission.cycle_de_vie = sys.modules['argos_mission.cycle_de_vie']
    repartiteur_module = importlib.import_module('argos_mission.repartiteur')
    # Redémarrer, éteindre : notés, jamais exécutés (systeme.py).
    repartiteur_module.systeme.programmer = lambda action: ORDRES_SYSTEME.append(action)
    tourelle_module = importlib.import_module('argos_base.tourelle')
    from argos_base import liaison_tourelle

    NOEUD_CORPS = Noeud('corps')
    CORPS.demarrer()
    threading.Thread(target=tourner, args=(NOEUD_CORPS,), daemon=True).start()

    repartiteur = repartiteur_module.Repartiteur()
    repartiteur.journal.silencieux = silencieux
    # Processeur factice (pas de /proc sous Windows) : valeurs fixes, vérifiées par les tests.
    repartiteur.sante.processeur = types.SimpleNamespace(charge=lambda: 23, temperature=lambda: 51)
    # Comme map_server (carte gardée pour les nouveaux abonnés) : publiée une fois
    # que le répartiteur existe.
    publier_carte(os.path.join(DOSSIER_CARTES, 'maison.yaml'))
    if place:
        CORPS.place = CORPS.place_une_fois = True
        CORPS.publier_amcl()
    suspendu = threading.Event()

    def boucle_repartiteur():
        while not ARRET.is_set():
            if suspendu.is_set():          # panne : répartiteur arrêté
                time.sleep(0.05)
                continue
            repartiteur.tour()
    threading.Thread(target=boucle_repartiteur, daemon=True).start()

    # Nœud tourelle : relancé s'il s'arrête (comme respawn dans robot.launch.py).
    tourelle_module.trouver_port = lambda: '/dev/factice'
    tourelle_module.LiaisonTourelle = lambda port: liaison_tourelle.LiaisonTourelle(
        port, liaison=ESP32, demarrage=0.2)
    etat = {'noeud': None}

    def vie_tourelle():
        while not ARRET.is_set():
            noeud = tourelle_module.Tourelle()
            noeud.journal.silencieux = silencieux
            etat['noeud'] = noeud
            try:
                tourner(noeud)
            except SystemExit:
                noeud.get_logger().error('Nœud tourelle arrêté : relance dans 3 s.')
                noeud.liaison.fermer()
                time.sleep(3)
    threading.Thread(target=vie_tourelle, daemon=True).start()

    rosbridge = Rosbridge(port_rosbridge)
    rosbridge.lancer()
    serveurs = [serveur_http(port_page, partial(Page, directory=DOSSIER_WEB)),
                serveur_http(port_camera, Camera)]
    factice = Factice(repartiteur, etat, rosbridge, serveurs)
    factice.repartiteur_suspendu = suspendu
    factice.regard = RegardFactice(lambda: repartiteur.etat_publie)
    return factice


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--place', action='store_true', help='robot déjà placé sur la carte')
    parser.add_argument('--port', type=int, default=8080, help='port de la page')
    arguments = parser.parse_args()
    sys.stdout.reconfigure(encoding='utf-8')      # accents lisibles dans le terminal Windows
    demarrer(port_page=arguments.port, place=arguments.place)
    print(f'Robot factice prêt : http://localhost:{arguments.port}  (Ctrl+C pour arrêter)')
    try:
        for _ in itertools.count():
            time.sleep(1)
    except KeyboardInterrupt:
        ARRET.set()


if __name__ == '__main__':
    main()
