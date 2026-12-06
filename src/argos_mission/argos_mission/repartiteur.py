"""Répartiteur : reçoit les commandes et les confie au bon rôle.

Un seul rôle actif à la fois (dossier roles/) :
  Service      : « appel <point> », « base », « patrouille »
  Cartographie : « cartographier », puis « enregistrer <nom> » ou « abandonner »
  Manuel       : « manuel » (puis conduite depuis la page), « aligner »
Aucun actif = REPOS : le robot ne fait rien (état de repos sûr, état au démarrage).
Après DELAI_VEILLE s au REPOS sans commande : VEILLE (navigation en pause, LiDAR
arrêté, pour la batterie). Toute commande sauf « actualiser » réveille le robot.

Commandes communes, traitées ici (texte sur /argos/commande) :
  « repos »                    : arrête le rôle actif
  « veille »                   : arrête le rôle actif et met le robot en veille
  « reveiller »                : sort de la veille (comme toute commande), sans rien d'autre
  « redemarrer »               : relance tout le programme du robot (service argos)
  « eteindre »                 : éteint le Pi (menu ⏻ de la page ; systeme.py)
  « ajouter <nom> »            : enregistre la position actuelle du robot
  « ajouter <nom> <x> <y> »    : enregistre un point choisi sur la carte
  « supprimer <nom> »
  « definir_patrouille <nom> <nom>... » : ordre de patrouille (vide = aucune)
  « carte <nom> »              : charge maps/<nom>.yaml et ses points maps/<nom>_points.yaml
  « redemarrer_navigation »    : relance Nav2 si son démarrage a avorté
  « placer <x> <y> <theta> »   : indique à la navigation où est le robot (m, m, rad)
  « actualiser »               : republie état, points, position et carte
                                 (page qui vient de se connecter)
Toute autre commande va au rôle qui la comprend.
Une commande peut porter un identifiant : le répartiteur répond alors sur
/argos/reponse (format : protocole.py). Les commandes attendent dans une file et
sont toutes traitées, dans l'ordre ; une commande trop ancienne est refusée.

Publié :
  /argos/etat    : « REPOS », « VEILLE », « APPEL alpha », « PATROUILLE beta », « ECHEC alpha »,
                   « CARTOGRAPHIE »
  /argos/points  : points, patrouille, carte actuelle, cartes disponibles (JSON)
  /argos/journal : messages pour l'utilisateur (JSON : niveau, texte)
  /argos/position : dernière position AMCL, republiée sur « actualiser »
  /argos/carte    : dernière carte (/map), republiée sur « actualiser »
  /argos/reponse : réponses aux commandes qui portent un identifiant (JSON)
  /argos/sante   : santé du robot (JSON), une fois par seconde, seulement si
                   quelqu'un écoute (la page)
  cmd_vel        : conduite du rôle Manuel libre (vers pont_moteurs)
  cmd_vel_manuel_lidar : conduite du rôle Manuel avec LiDAR (vers garde_manuel,
                   collision_monitor qui ralentit puis arrête le robot devant un mur)
  /argos/tete/viser : angles visés par la tête (« aligner » du rôle Manuel)
Reçu, en plus des commandes : /argos/manuel/corps (conduite de la page),
  odom (cap du corps), /argos/tete/angles (angles de la tête),
  /argos/tete/etat (« ok » ou « muette », nœud tourelle).

Usage :
  ros2 run argos_mission repartiteur --ros-args -p fichier_points:=<chemin du YAML>
"""
import json
import math
import os
import sys
import time
import traceback
from collections import deque

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist, Vector3
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from argos_mission import cycle_de_vie
from argos_mission import freinage
from argos_mission import protocole
from argos_mission import systeme
from argos_mission.cartes import Cartes, ORIGINE
from argos_mission import localisation
from argos_mission.processeur import Processeur
from argos_mission.roles.cartographie import Cartographie
from argos_mission.roles.manuel import Manuel
from argos_mission.roles.service import Service

# Les rôles du robot. En ajouter un = une ligne ici.
ROLES = [Service, Cartographie, Manuel]

# Le rôle actif est appelé au plus tant de fois par seconde (tic) : assez pour la
# tête et le corps, sans calcul inutile. (L'ancienne limite de l'ESP32, 25 ordres/s,
# venait de la bibliothèque ESP32Servo ; le croquis suivi_fluide en accepte 500.)
PERIODE_TIC = 0.1

# Surveillance (s) : santé publiée à chaque fois (si quelqu'un écoute), état de la
# navigation demandé toutes les PERIODE_NAVIGATION s. Une minuterie, pas la boucle
# principale : elle tourne aussi pendant que la boucle attend Nav2.
PERIODE_SANTE = 1.0
PERIODE_NAVIGATION = 5.0
# Sans nouvelle de la tête depuis ce temps (s), elle est « absente » (le nœud
# tourelle publie son état au moins toutes les 5 s).
TETE_ABSENTE = 12.0
# Sans scan depuis ce temps (s), le LiDAR est déclaré muet (il tourne à 10 Hz).
LIDAR_MUET = 1.0
# Localisation (LiDAR comparé à la carte, localisation.py) : calculée au plus toutes
# les PERIODE_LOCALISATION s, robot à l'arrêt (vitesses sous ces seuils), si une page écoute.
PERIODE_LOCALISATION = 5.0
ARRET_LINEAIRE = 0.01            # m/s
ARRET_ANGULAIRE = 0.02           # rad/s
# Commandes qui ne réveillent pas le robot : elles ne font que lire, l'endormir,
# ou arrêter tout le programme (le réveiller serait inutile).
SANS_REVEIL = ('actualiser', 'veille', 'redemarrer', 'eteindre')
# Veille : après tant de secondes au REPOS sans commande (décision utilisateur
# 2026-12-05 : 2 min). « actualiser » ne compte pas : une page ouverte ne réveille pas.
DELAI_VEILLE = 120.0

# Attentes d'un autre nœud (s). Pendant ces attentes, ROS tourne : les commandes
# reçues obtiennent leur « reçu » et la santé continue d'être publiée.
DELAI_NAVIGATION = 5.0     # serveur NavigateToPose
DELAI_CARTE = 10.0         # map_server (changer de carte)
DELAI_COSTMAPS = 5.0       # services d'effacement des cartes de coûts
DELAI_PLACEMENT = 5.0      # AMCL confirme la position donnée par « placer »

# Incertitude d'un placement à la main : mêmes valeurs que RViz (2D Pose Estimate).
# 0,25 m² en x et y, ~0,07 rad² en angle. Avec une incertitude nulle, AMCL
# mettrait toutes ses hypothèses au point cliqué et ne corrigerait plus l'erreur du doigt.
COVARIANCE_PLACEMENT = {0: 0.25, 7: 0.25, 35: 0.06853891945200942}

# Arbre de comportement fourni par Nav2 (celui par défaut) : recalcule le chemin
# chaque seconde. Le robot prend un raccourci dès que le LiDAR le voit (ex. porte
# fermée sur la carte mais ouverte : combination_method 0 dans nav2_params.yaml).
# Jusqu'au 2026-12-06 : « replanning only if path becomes invalid », choisi pour
# éviter que le robot hésite entre deux chemins de coût presque égal ; si cette
# hésitation revient, essayer nav_to_pose_with_consistent_replanning_and_if_path_
# becomes_invalid.xml (recalcul toutes les 10 s ou si le chemin est bloqué).
ARBRE_NAVIGATION = os.path.join(
    get_package_share_directory('nav2_bt_navigator'), 'behavior_trees',
    'navigate_to_pose_w_replanning_and_recovery.xml')


def pose_vers_point(pose):
    """Pose ROS → point {x, y, theta} ; sans pose connue, l'origine de la carte."""
    if pose is None:
        return dict(ORIGINE)
    q = pose.orientation
    theta = math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)
    return {'x': round(pose.position.x, 2), 'y': round(pose.position.y, 2),
            'theta': round(theta, 2)}


class Repartiteur(BasicNavigator):
    """Nœud unique : hérite de BasicNavigator pour envoyer les trajets à Nav2.

    BasicNavigator fait tourner ROS lui-même à chaque appel (goToPose, cancelTask...).
    On ne doit donc JAMAIS l'appeler depuis une fonction de réception de message :
    la réception se contente de noter la commande, la boucle principale la traite.
    """

    def __init__(self):
        super().__init__(node_name='repartiteur')
        # Messages pour l'utilisateur, affichés dans le journal de la page web.
        self.pub_journal = self.create_publisher(String, '/argos/journal', 10)

        # Fichier de points passé au lancement : maps/<carte>_points.yaml.
        self.cartes = Cartes(self.declare_parameter('fichier_points', '').value)
        # Place du LiDAR sur le robot (base_link → laser), pour la localisation.
        # robot.launch.py les donne ; 0 par défaut (simulation : LiDAR au centre, à l'endroit).
        self.lidar = (self.declare_parameter('lidar_x', 0.0).value, 0.0,
                      self.declare_parameter('lidar_cap', 0.0).value)
        if self.cartes.charger():
            self.signaler('avertissement', 'Points de patrouille inconnus ignorés.')

        self.roles = [classe(self) for classe in ROLES]
        self.active = None             # rôle actif (None = REPOS)
        self.trajet_en_cours = False   # Nav2 conduit le robot vers un point
        self.endormi = False           # veille : navigation en pause, LiDAR arrêté
        self.heure_activite = time.monotonic()   # dernière commande ou tâche en cours
        self.etat_publie = None
        # Commandes reçues, pas encore traitées : (identifiant, texte, heure de réception).
        self.file = deque()
        # Pendant le traitement d'une commande : les niveaux des messages signalés
        # (ils donnent le statut de la réponse). None le reste du temps.
        self.niveaux_commande = None
        self.textes_commande = []
        self.commande_en_cours = None  # (texte, heure de début) pendant un traitement
        self.identifiant_courant = None
        self.reponse_reportee = False  # la commande en cours répondra plus tard (placer)
        self.attente_placement = None  # (identifiant, x, y, heure) : « placer » attend AMCL
        # Après un placement : obstacles de Nav2 à effacer (1 = attendre la position
        # d'AMCL, 2 = à faire dans la boucle principale).
        self.obstacles_a_effacer = 0
        # Une position AMCL reçue depuis le dernier chargement de carte (ou placement).
        self.place = False
        self.etat_tete = None          # « ok » ou « muette » (nœud tourelle)
        self.heure_etat_tete = None
        self.etat_navigation = None    # 'active', 'inactive', 'absente', ou None (inconnu)
        self.heure_navigation = 0.0
        self.heure_scan = None         # dernier scan du LiDAR
        self.scan_brut = None          # dernier scan, non décodé (décodé seulement s'il sert)
        self.odom = None               # pose de l'odométrie (x, y, cap)
        self.vitesse_corps = (0.0, 0.0)  # |avance| m/s, |rotation| rad/s (odométrie)
        self.odom_amcl = None          # odométrie au moment de la dernière pose AMCL
        self.murs = None               # (carte, localisation.Murs) : calculé une fois par carte
        self.localisation = None       # % des points du LiDAR sur les murs (None : inconnu)
        self.heure_localisation = 0.0
        self.pose_robot = None         # dernière position estimée par AMCL
        self.message_pose = None       # le message AMCL entier (republié par « actualiser »)
        self.message_carte = None      # dernière carte reçue (republiée par « actualiser »)
        self.pose_slam = None          # dernière position estimée par SLAM Toolbox
        self.pose_depart_slam = None   # position au début de la cartographie (→ base)
        self.cap = None                # cap du corps selon l'odométrie (rad)
        self.heure_cap = 0.0
        self.angles = None             # angles de la tête par rapport au corps (°)
        self.heure_tic = 0.0

        # Commandes communes : premier mot → (fonction, nombres de mots acceptés après lui).
        self.outils = {
            'ajouter': (self.ajouter_point, (1, 3, 4)),
            'supprimer': (self.supprimer_point, (1,)),
            'definir_patrouille': (self.definir_patrouille, None),
            'carte': (self.changer_carte, (1,)),
            'redemarrer_navigation': (self.redemarrer_navigation, None),
            'placer': (self.placer_robot, (3,)),
            'actualiser': (self.actualiser, (0,)),
            'reveiller': (lambda arguments: None, (0,)),   # le réveil a déjà eu lieu
            'redemarrer': (lambda arguments: self.arreter_systeme('redemarrer'), (0,)),
            'eteindre': (lambda arguments: self.arreter_systeme('eteindre'), (0,)),
        }

        # « TRANSIENT_LOCAL » : le dernier message reste disponible, même pour un
        # abonné qui arrive plus tard (ex. la page web ouverte après coup).
        qos_dernier = QoSProfile(depth=1,
                                 reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_etat = self.create_publisher(String, '/argos/etat', qos_dernier)
        self.pub_points = self.create_publisher(String, '/argos/points', qos_dernier)
        self.pub_position = self.create_publisher(PoseWithCovarianceStamped, '/argos/position', 10)
        self.pub_carte = self.create_publisher(OccupancyGrid, '/argos/carte', 1)
        # Carte : publiée une seule fois par map_server ou SLAM Toolbox (dernier message gardé).
        self.create_subscription(OccupancyGrid, '/map',
                                 lambda msg: setattr(self, 'message_carte', msg), qos_dernier)
        self.pub_reponse = self.create_publisher(String, '/argos/reponse', 50)
        self.pub_sante = self.create_publisher(String, '/argos/sante', 1)
        self.processeur = Processeur()   # charge et température, affichées par la page
        self.pub_placement = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        # Profondeur 50 : des commandes envoyées d'affilée ne sont pas perdues par ROS.
        self.create_subscription(String, '/argos/commande', self.recevoir_commande, 50)
        # AMCL publie sa position avec la même QoS (voir robot_navigator.py).
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose',
                                 self.recevoir_pose, qos_dernier)
        # Pendant la cartographie, SLAM Toolbox publie la position du robot sur « pose ».
        self.create_subscription(PoseWithCovarianceStamped, 'pose', self.recevoir_pose_slam, 10)
        # Rôle Manuel : conduite de la page, cap du corps, angles de la tête.
        self.pub_vitesse = self.create_publisher(Twist, 'cmd_vel', 10)
        # Manuel avec LiDAR : entrée de garde_manuel (config/garde_manuel.yaml).
        self.pub_vitesse_lidar = self.create_publisher(Twist, 'cmd_vel_manuel_lidar', 10)
        self.pub_tete = self.create_publisher(Vector3, '/argos/tete/viser', 10)
        self.create_subscription(Twist, '/argos/manuel/corps', self.recevoir_conduite, 10)
        self.create_subscription(Odometry, 'odom', self.recevoir_odometrie, 10)
        self.create_subscription(Vector3, '/argos/tete/angles', self.recevoir_angles, qos_dernier)
        self.create_subscription(String, '/argos/tete/etat', self.recevoir_etat_tete, qos_dernier)
        # LiDAR : seulement l'heure du dernier scan. raw=True : le message n'est pas
        # décodé (aucun calcul sur les 500 mesures du tour).
        self.create_subscription(LaserScan, 'scan', self.recevoir_scan, 1, raw=True)
        # Clients des services de cycle de vie créés tout de suite (voir cycle_de_vie.client).
        cycle_de_vie.preparer(self)
        self.client_etat_navigation = self.create_client(GetState, 'bt_navigator/get_state')
        self.create_timer(PERIODE_SANTE, self.surveiller)

        self.publier_etat()
        self.publier_points()
        self.get_logger().info(f'Prêt. Points : {", ".join(self.cartes.points)}')

    # --- Réception ------------------------------------------------------------

    def recevoir_commande(self, msg):
        """Appelée par ROS à chaque message : la commande va dans la file.

        Aucun appel à Nav2 ici (voir la classe). Publier une réponse, en revanche,
        est sans danger : « reçu » part tout de suite, même pendant qu'une autre
        commande occupe la boucle principale (BasicNavigator fait tourner ROS pendant
        ses attentes, et cette fonction avec).
        """
        try:
            identifiant, texte = protocole.lire_commande(msg.data)
        except ValueError as erreur:
            self.get_logger().warn(f'Commande ignorée : {erreur}')
            return
        if len(self.file) >= protocole.TAILLE_FILE:
            if identifiant is not None:
                self.repondre(identifiant, 'refus', 'Trop de commandes en attente : réessayer.')
            return
        commande = (identifiant, texte, time.monotonic())
        if protocole.premier_mot(texte) in protocole.ARRETS:
            self.passer_devant(commande)
        else:
            self.file.append(commande)
        if identifiant is not None:
            self.repondre(identifiant, 'recu')

    def passer_devant(self, arret):
        """Un arrêt passe en tête de file ; les mouvements en attente sont annulés."""
        gardees = deque()
        for identifiant, texte, heure in self.file:
            if protocole.premier_mot(texte) in protocole.GARDEES_PAR_REPOS:
                gardees.append((identifiant, texte, heure))
            elif identifiant is not None:
                self.repondre(identifiant, 'refus', f'« {texte} » annulée : arrêt demandé.')
        self.file = gardees
        self.file.appendleft(arret)

    def repondre(self, identifiant, statut, texte='', etat=None):
        self.pub_reponse.publish(String(data=protocole.reponse(identifiant, statut, texte, etat)))

    def recevoir_pose(self, msg):
        """Mémorise la dernière position du robot (pour « ajouter <nom> »)."""
        self.pose_robot = msg.pose.pose
        self.odom_amcl = self.odom
        self.message_pose = msg
        self.place = True
        if self.obstacles_a_effacer == 1:
            self.obstacles_a_effacer = 2       # AMCL a pris la nouvelle position
        if self.attente_placement is not None:
            identifiant, x, y, _ = self.attente_placement
            position = msg.pose.pose.position
            # AMCL a repris la position donnée (à son incertitude près).
            if math.hypot(position.x - x, position.y - y) < 1.0:
                self.attente_placement = None
                self.repondre(identifiant, 'ok',
                              f'Robot placé : x {position.x:.2f}, y {position.y:.2f}.',
                              self.etat_publie)

    def recevoir_scan(self, message):
        self.heure_scan = time.monotonic()
        self.scan_brut = message

    def recevoir_etat_tete(self, msg):
        self.etat_tete = msg.data
        self.heure_etat_tete = time.monotonic()

    def recevoir_conduite(self, msg):
        """Conduite de la page : relayée aussitôt (pas d'appel à Nav2, seulement un envoi)."""
        if self.active is not None:
            self.active.conduite(msg.linear.x, msg.angular.z)

    def recevoir_odometrie(self, msg):
        q = msg.pose.pose.orientation
        self.cap = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.heure_cap = time.monotonic()
        p = msg.pose.pose.position
        self.odom = (p.x, p.y, self.cap)
        self.vitesse_corps = (abs(msg.twist.twist.linear.x), abs(msg.twist.twist.angular.z))

    def mesurer_localisation(self, maintenant):
        """Part des points du LiDAR sur les murs de la carte, en % (localisation.py).

        Robot à l'arrêt seulement (le scan et la position datent alors du même instant),
        au plus toutes les PERIODE_LOCALISATION s ; sinon on garde la dernière valeur.
        """
        if not self.place or (self.etat_publie or '').startswith('CARTOGRAPHIE'):
            self.localisation = None
            return
        if self.endormi:
            return                      # LiDAR arrêté : on garde la dernière mesure
        if (maintenant - self.heure_localisation < PERIODE_LOCALISATION
                or self.vitesse_corps[0] > ARRET_LINEAIRE
                or self.vitesse_corps[1] > ARRET_ANGULAIRE
                or None in (self.pose_robot, self.scan_brut, self.message_carte,
                            self.odom, self.odom_amcl)):
            return
        self.heure_localisation = maintenant
        try:
            carte = self.message_carte
            if self.murs is None or self.murs[0] is not carte:
                i = carte.info
                self.murs = (carte, localisation.Murs(
                    i.width, i.height, i.resolution, i.origin.position.x,
                    i.origin.position.y, carte.data))
            q = self.pose_robot.orientation
            amcl = (self.pose_robot.position.x, self.pose_robot.position.y,
                    math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            pose = localisation.pose_actuelle(amcl, self.odom_amcl, self.odom)
            scan = deserialize_message(self.scan_brut, LaserScan)
            part = localisation.accord(self.murs[1], pose, self.lidar, scan.ranges,
                                       scan.angle_min, scan.angle_increment)
        except (AttributeError, TypeError, ValueError):
            part = None                 # message incomplet (robot factice) : inconnu
        self.localisation = None if part is None else round(100 * part)

    def recevoir_angles(self, msg):
        self.angles = (msg.x, msg.y)

    def recevoir_pose_slam(self, msg):
        """Position sur la carte en cours de création ; la première devient la base."""
        # SLAM Toolbox ne publie que pendant la cartographie (remis à None au départ).
        self.pose_slam = msg.pose.pose
        if self.pose_depart_slam is None:
            self.pose_depart_slam = msg.pose.pose

    # --- Boucle principale et aiguillage ---------------------------------------

    def boucle(self):
        while rclpy.ok():
            self.tour()

    def tour(self):
        """Un tour de la boucle principale (environ 0,1 s)."""
        if self.trajet_en_cours:
            # Laisse ROS travailler ~0,1 s et indique si Nav2 a terminé.
            termine = self.isTaskComplete()
        else:
            # Pas de trajet : on laisse simplement ROS recevoir les messages.
            # En veille, tours plus espacés : une commande reçue réveille quand même
            # spin_once aussitôt (pas de délai ajouté).
            rclpy.spin_once(self, timeout_sec=0.5 if self.endormi else 0.1)
            termine = False

        # Les nouvelles commandes sont prioritaires sur la fin du trajet (si elles
        # n'ont pas lancé de nouveau trajet, Nav2 redira qu'il a fini au tour suivant).
        if self.file:
            while self.file:
                self.traiter_commande_recue(*self.file.popleft())
        elif termine:
            self.fin_de_trajet()

        maintenant = time.monotonic()
        if self.active is not None and maintenant - self.heure_tic >= PERIODE_TIC:
            self.heure_tic = maintenant
            self.active.tic()
            self.faire_le_point()
        if self.obstacles_a_effacer == 2:
            self.obstacles_a_effacer = 0
            # Nav2 pas encore actif (premier placement) : rien à effacer.
            if cycle_de_vie.cartes_de_couts_actives(self) and self.effacer_obstacles(0.0):
                self.signaler('info', 'Obstacles mémorisés effacés (robot replacé).')
        self.surveiller_inactivite(maintenant)

    def surveiller_inactivite(self, maintenant):
        """Met le robot en veille après DELAI_VEILLE s au REPOS sans commande.

        Ici, dans la boucle principale, et non dans la minuterie : endormir attend
        les réponses de Nav2 (voir cycle_de_vie.py).
        """
        if (self.active is not None or self.trajet_en_cours or self.file
                or self.attente_placement is not None):
            self.heure_activite = maintenant      # tâche en cours : pas d'inactivité
        elif (not self.endormi and self.place
              and maintenant - self.heure_activite >= DELAI_VEILLE):
            self.endormir()

    def attendre(self, condition, delai):
        """Fait tourner ROS jusqu'à condition() vraie, ou délai écoulé (False).

        Remplace les wait_for_service / wait_for_server de rclpy, qui dorment sans
        faire tourner ROS : pendant ce temps, les commandes n'obtenaient pas leur
        « reçu » et la page croyait le robot muet.
        """
        fin = time.monotonic() + delai
        while not condition():
            if time.monotonic() >= fin:
                return False
            rclpy.spin_once(self, timeout_sec=0.1)
        return True

    def traiter_commande_recue(self, identifiant, texte, heure):
        """Traite une commande de la file et, si elle a un identifiant, répond."""
        attente = time.monotonic() - heure
        if protocole.perimee(texte, attente):
            message = (f'« {texte} » ignorée : reçue il y a {attente:.0f} s, '
                       'pendant que le robot était occupé. La renvoyer si besoin.')
            self.signaler('avertissement', message)
            if identifiant is not None:
                self.repondre(identifiant, 'refus', message, self.etat_publie)
            return
        self.niveaux_commande, self.textes_commande = [], []
        self.commande_en_cours = (texte, time.monotonic())
        self.identifiant_courant, self.reponse_reportee = identifiant, False
        try:
            if protocole.premier_mot(texte) not in SANS_REVEIL:
                self.heure_activite = time.monotonic()
                if self.endormi:
                    self.reveiller()
            self.traiter_commande(texte)
        except Exception as erreur:  # noqa: B902 : le robot doit survivre à un bogue
            # Un bogue dans un rôle ne doit ni tuer le répartiteur ni laisser la page
            # sans réponse : il est écrit dans le terminal et signalé.
            self.get_logger().error(traceback.format_exc())
            self.signaler('erreur', f'Erreur interne sur « {texte} » : {erreur!r}')
        finally:
            niveaux, textes = self.niveaux_commande, self.textes_commande
            self.niveaux_commande, self.textes_commande = None, []
            self.commande_en_cours = None
        if identifiant is not None and not self.reponse_reportee:
            self.repondre(identifiant, protocole.statut_final(niveaux), ' '.join(textes),
                          self.etat_publie)

    def traiter_commande(self, texte):
        mots = texte.strip().lower().split()
        if not mots:
            self.signaler('avertissement', 'Commande vide.')
            return
        action = mots[0]
        active = self.active

        # « actualiser » ne change rien au robot : permis même dans un rôle exclusif
        # (une page rechargée pendant une cartographie doit retrouver l'état).
        if (active is not None and active.exclusive and action not in active.commandes
                and action != 'actualiser'):
            self.signaler('avertissement', active.exclusive)
        elif action == 'repos':
            self.basculer(None)
        elif action == 'veille':
            self.basculer(None)
            self.endormir()
        elif action in self.outils:
            outil, tailles = self.outils[action]
            if tailles is not None and len(mots) - 1 not in tailles:
                self.signaler('avertissement', f'Commande incomplète : « {texte} »')
            else:
                outil(mots[1:])
        else:
            cible = next((f for f in self.roles if action in f.commandes), None)
            if cible is None:
                self.signaler('avertissement', f'Commande inconnue : « {texte} »')
            elif cible is not active and action not in cible.entrees:
                self.signaler('avertissement',
                              f'« {action} » refusée : pas de {cible.nom} en cours.')
            elif self.basculer(cible):
                cible.commande(mots)
        self.faire_le_point()

    def fin_de_trajet(self):
        """Nav2 a terminé le trajet : le rôle actif décide de la suite."""
        self.trajet_en_cours = False
        resultat = {TaskResult.SUCCEEDED: 'reussi',
                    TaskResult.CANCELED: 'annule'}.get(self.getResult(), 'echec')
        if self.active is not None:
            self.active.fin_de_tache(resultat)
        self.faire_le_point()

    def basculer(self, nouvelle):
        """Quitte le rôle actif et entre dans le nouveau (None = repos)."""
        if nouvelle is self.active:
            return True
        if self.active is not None:
            self.active.sortir()
        self.active = None
        if nouvelle is not None and not nouvelle.entrer():
            return False
        self.active = nouvelle
        return True

    def faire_le_point(self):
        """Après chaque action : retour au repos si le rôle a fini, puis état."""
        if self.active is not None and self.active.etat() is None:
            self.active.sortir()
            self.active = None
        self.publier_etat()

    def endormir(self):
        """Veille : navigation en pause et LiDAR arrêté (cycle_de_vie.endormir)."""
        if self.endormi:
            return
        if not self.place:
            self.signaler('avertissement', "Veille : placer d'abord le robot sur la carte.")
        elif cycle_de_vie.endormir(self):
            self.endormi = True
            self.signaler('info', 'Veille : navigation et LiDAR arrêtés. '
                          'Toute commande réveille le robot.')
        else:
            self.signaler('avertissement', 'Veille impossible : la navigation ne se met '
                          'pas en pause. Nouvel essai dans 2 min.')
        # Pas de nouvel essai avant DELAI_VEILLE s (après un échec, ou une fois réveillé).
        self.heure_activite = time.monotonic()
        self.publier_etat()

    def reveiller(self):
        """Fin de la veille, avant d'exécuter la commande qui l'a interrompue."""
        self.signaler('info', 'Réveil du robot...')
        # État publié avant de relancer Nav2 : pont_moteurs reprend sa cadence normale
        # (odométrie à 20 Hz) avant que les cartes de coûts la réclament. Même en cas
        # d'échec, on ne prétend plus dormir (la page montre ce qui manque).
        self.endormi = False
        self.publier_etat()
        depart = time.monotonic()
        lidar = lambda: (self.heure_scan is not None           # noqa: E731
                         and self.heure_scan > depart)
        reprise = cycle_de_vie.reveiller(self, lidar)
        if not reprise:
            self.signaler('erreur', 'Réveil incomplet : la navigation ne reprend pas. '
                          'Service, Réglages, « Redémarrer la navigation ».')
        self.publier_etat()

    def publier_etat(self):
        if self.active is None:
            texte = 'VEILLE' if self.endormi else 'REPOS'
        else:
            texte = self.active.etat()
        if texte != self.etat_publie:
            self.etat_publie = texte
            self.pub_etat.publish(String(data=texte))
            self.get_logger().info(f'État : {texte}')

    # --- Outils du robot (les seuls que les rôles utilisent) -------------------
    # self.cartes en fait partie : points, patrouille, cartes disponibles.

    def signaler(self, niveau, texte):
        """Écrit un message dans le terminal ET dans le journal de la page web.

        niveau : 'info', 'avertissement' ou 'erreur'.
        """
        # Un appel distinct par niveau : rclpy refuse qu'une même ligne de code
        # écrive tantôt en info, tantôt en erreur (« Logger severity cannot be changed »).
        if niveau == 'erreur':
            self.get_logger().error(texte)
        elif niveau == 'avertissement':
            self.get_logger().warn(texte)
        else:
            self.get_logger().info(texte)
        self.pub_journal.publish(String(data=json.dumps({'niveau': niveau, 'texte': texte})))
        # Pendant une commande : ce message fait partie de sa réponse.
        if self.niveaux_commande is not None:
            self.niveaux_commande.append(niveau)
            self.textes_commande.append(texte)

    def aller_vers(self, nom):
        """Demande à Nav2 de conduire le robot au point nommé. False si Nav2 refuse."""
        # Sans serveur de navigation (Nav2 pas encore démarré, ou tombé), goToPose
        # attendrait sans fin et le robot ne répondrait plus à rien : on refuse.
        if not self.attendre(self.nav_to_pose_client.server_is_ready, DELAI_NAVIGATION):
            self.trajet_en_cours = False
            return False
        pose = self.creer_pose(self.cartes.points[nom])
        self.trajet_en_cours = bool(self.goToPose(pose, behavior_tree=ARBRE_NAVIGATION))
        return self.trajet_en_cours

    def annuler(self):
        """Arrête le trajet en cours, s'il y en a un."""
        if self.trajet_en_cours:
            self.cancelTask()
            self.trajet_en_cours = False

    def publier_points(self):
        self.pub_points.publish(String(data=json.dumps(self.cartes.donnees())))

    def conduire(self, avance, rotation, lidar=False):
        """Ordre aux roues (m/s, rad/s) : direct, ou par garde_manuel si lidar.

        0 = freinage ; ne plus rien envoyer = roue libre après 0,3 s (pont_moteurs).
        """
        message = Twist()
        message.linear.x, message.angular.z = float(avance), float(rotation)
        (self.pub_vitesse_lidar if lidar else self.pub_vitesse).publish(message)

    def arreter_roues(self):
        self.conduire(0.0, 0.0)

    def obstacle(self, en_avant):
        """Distance (m) du bord du robot au mur le plus proche devant (ou derrière).

        Inutilisé depuis garde_manuel : retiré avec freinage.py après validation.

        math.inf : rien dans le cône. None : pas de scan récent (LiDAR muet ou à
        l'arrêt). Le scan n'est décodé qu'ici, seulement quand on en a besoin.
        """
        if self.scan_brut is None or time.monotonic() - self.heure_scan > LIDAR_MUET:
            return None
        try:
            scan = deserialize_message(self.scan_brut, LaserScan)
            distance = freinage.distance_obstacle(scan.ranges, scan.angle_min,
                                                  scan.angle_increment, self.lidar[2], en_avant)
        except (AttributeError, TypeError, ValueError):
            return None                 # message incomplet (robot factice)
        return math.inf if distance is None else distance

    def viser_tete(self, gauche, haut):
        """Angles visés par la tête (°, par rapport au centre ; gauche +, haut +)."""
        self.pub_tete.publish(Vector3(x=float(gauche), y=float(haut), z=0.0))

    def angles_tete(self):
        return self.angles

    def cap_corps(self):
        """Cap du corps (rad), ou None si l'odométrie se tait depuis plus de 0,3 s."""
        return self.cap if time.monotonic() - self.heure_cap < 0.3 else None

    def afficher_carte(self, nom):
        """Donne la carte « nom » à Nav2 (service map_server/load_map, via BasicNavigator).

        Renvoie False si map_server ne répond pas. Sans cette vérification,
        changeMap attendrait sans fin et le robot ne répondrait plus à rien.
        """
        if not self.attendre(self.change_maps_srv.service_is_ready, DELAI_CARTE):
            self.signaler('erreur', f'Carte {nom} non chargée : map_server ne répond pas. '
                          'Relancer le robot.')
            return False
        # Bloque jusqu'à la réponse (quelques dixièmes de seconde).
        self.changeMap(self.cartes.chemin_carte(nom))
        # Les obstacles vus sur l'ancienne carte n'ont plus de sens sur la nouvelle.
        if not self.effacer_obstacles(DELAI_COSTMAPS):
            self.signaler('avertissement', 'Cartes de coûts non effacées : Nav2 ne répond pas.')
        return True

    def effacer_obstacles(self, delai):
        """Efface les obstacles mémorisés par Nav2 (cartes de coûts locale et globale).

        clearAllCostmaps attend ses services sans limite : on vérifie d'abord qu'ils
        sont là, au plus delai s (noms des clients : robot_navigator.py de Nav2 Jazzy).
        Renvoie False s'ils ne répondent pas.
        """
        clients = [getattr(self, nom, None)
                   for nom in ('clear_costmap_local_srv', 'clear_costmap_global_srv')]
        if not all(c is None or self.attendre(c.service_is_ready, delai) for c in clients):
            return False
        self.clearAllCostmaps()
        return True

    def placer(self, point):
        """Indique à la navigation où se trouve le robot sur la carte."""
        pose = self.creer_pose(point)
        # Heure 0 = « dernière position connue des repères ». Avec l'heure actuelle,
        # AMCL attendait une transformation pas encore arrivée (« extrapolation »).
        pose.header.stamp.sec, pose.header.stamp.nanosec = 0, 0
        self.setInitialPose(pose)

    def demarrer_slam(self):
        self.place = False             # la position AMCL ne vaut plus pour la nouvelle carte
        self.pose_slam = None
        self.pose_depart_slam = None
        return cycle_de_vie.demarrer(self)

    def arreter_slam(self):
        return cycle_de_vie.arreter(self)

    def sauvegarder_carte(self, nom):
        """Enregistre la carte en cours de création : <dossier>/<nom>.yaml et .pgm."""
        return cycle_de_vie.sauvegarder(self, os.path.join(self.cartes.dossier, nom))

    def ecrire_memoire(self, nom):
        """Enregistre la mémoire de SLAM de la carte « nom » (pour la compléter plus tard)."""
        return cycle_de_vie.ecrire_memoire(self, self.cartes.chemin_memoire(nom))

    def relire_memoire(self, nom, point):
        """SLAM reprend la carte « nom », le robot étant au point {x, y, theta} donné."""
        return cycle_de_vie.relire_memoire(self, self.cartes.chemin_memoire(nom),
                                           point['x'], point['y'], point['theta'])

    def position_amcl(self):
        """Position du robot sur la carte chargée ({x, y, theta}), None s'il n'est pas placé."""
        return pose_vers_point(self.pose_robot) if self.place and self.pose_robot else None

    def position_slam(self):
        return pose_vers_point(self.pose_slam)

    def depart_slam(self):
        return pose_vers_point(self.pose_depart_slam)

    def creer_pose(self, point):
        """Convertit un point {x, y, theta} en message PoseStamped dans le repère de la carte."""
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(point['x'])
        pose.pose.position.y = float(point['y'])
        # ROS exprime l'orientation en quaternion ; pour une simple rotation
        # autour de l'axe vertical, seuls z et w sont non nuls.
        pose.pose.orientation.z = math.sin(point['theta'] / 2)
        pose.pose.orientation.w = math.cos(point['theta'] / 2)
        return pose

    # --- Commandes communes ------------------------------------------------------

    def modifier_points(self, action, message):
        """Applique une modification des points, prévient l'utilisateur et la page."""
        try:
            action()
            self.signaler('info', message)
        except ValueError as refus:
            self.signaler('avertissement', str(refus))
            return
        except OSError as erreur:
            self.signaler('erreur',
                          f"Impossible d'écrire {self.cartes.chemin_points()} : {erreur}")
        self.publier_points()
        if self.active is not None:
            self.active.points_modifies()

    def ajouter_point(self, arguments):
        """Ajoute (ou remplace) un point : position du robot, ou x y [theta] donnés."""
        nom, coordonnees = arguments[0], arguments[1:]
        if coordonnees:
            # Point choisi sur la carte (geste appuyer, glisser, relâcher) : theta =
            # direction du regard à l'arrivée, 0 (droite de la carte) si absente.
            try:
                x, y, theta = (float(valeur) for valeur in (coordonnees + ['0'])[:3])
            except ValueError:
                self.signaler('avertissement', f'Coordonnées invalides : {coordonnees}')
                return
            point = {'x': round(x, 2), 'y': round(y, 2), 'theta': round(theta, 2)}
        else:
            # Position actuelle du robot, telle qu'estimée par AMCL.
            if self.pose_robot is None:
                self.signaler('avertissement',
                              'Position du robot inconnue : le placer sur la carte.')
                return
            point = pose_vers_point(self.pose_robot)
        self.modifier_points(lambda: self.cartes.ajouter(nom, point),
                             f'Point {nom} enregistré : x={point["x"]} y={point["y"]}')

    def supprimer_point(self, arguments):
        self.modifier_points(lambda: self.cartes.supprimer(arguments[0]),
                             f'Point {arguments[0]} supprimé.')

    def definir_patrouille(self, noms):
        self.modifier_points(lambda: self.cartes.definir_patrouille(noms),
                             f'Patrouille : {" → ".join(noms) or "aucune"}')

    def changer_carte(self, arguments):
        nom = arguments[0]
        if not self.cartes.existe(nom):
            self.signaler('avertissement', f'Carte introuvable : {nom}')
            return
        self.basculer(None)
        if not self.afficher_carte(nom):
            return
        self.place = False
        if self.cartes.charger(nom):
            self.signaler('avertissement', 'Points de patrouille inconnus ignorés.')
        self.publier_points()
        self.signaler('info', f'Carte {nom} chargée : replacer le robot sur la carte.')

    def placer_robot(self, arguments):
        """« placer x y theta » : position donnée à AMCL (bouton « Placer le robot »).

        Pas Repartiteur.placer (setInitialPose) : il donne une incertitude nulle,
        juste pour une position exacte (fin de cartographie), pas pour un doigt.
        La réponse part quand AMCL a repris la position (recevoir_pose), ou en
        erreur après DELAI_PLACEMENT s (surveiller).
        """
        try:
            x, y, theta = (float(valeur) for valeur in arguments)
        except ValueError:
            x = y = theta = math.nan
        if not all(math.isfinite(v) for v in (x, y, theta)):
            self.signaler('avertissement', f'Position invalide : {" ".join(arguments)}')
            return
        message = PoseWithCovarianceStamped()
        message.header.frame_id = 'map'
        # Heure 0 = « dernière position connue des repères » (voir placer).
        message.header.stamp.sec, message.header.stamp.nanosec = 0, 0
        message.pose.pose = self.creer_pose({'x': x, 'y': y, 'theta': theta}).pose
        covariance = [0.0] * 36
        for indice, valeur in COVARIANCE_PLACEMENT.items():
            covariance[indice] = valeur
        message.pose.covariance = covariance
        self.pub_placement.publish(message)
        self.place = False
        # Obstacles peints pendant que le robot se croyait ailleurs : décalés, on les
        # efface dès qu'AMCL a pris la nouvelle position (essais/navigation/README.md).
        self.obstacles_a_effacer = 1
        self.signaler('info', f'Placement demandé : x {x:.2f}, y {y:.2f}.')
        if self.identifiant_courant is not None:
            if self.attente_placement is not None:      # placement précédent pas encore confirmé
                self.repondre(self.attente_placement[0], 'refus',
                              'Remplacé par un placement plus récent.')
            self.attente_placement = (self.identifiant_courant, x, y, time.monotonic())
            self.reponse_reportee = True

    def surveiller(self):
        """Minuterie (1 fois par seconde) : délai du placement, santé du robot.

        Tourne aussi pendant que la boucle principale attend Nav2 : la page sait
        alors que le robot est occupé, et à quoi.
        """
        maintenant = time.monotonic()
        if self.attente_placement is not None:
            identifiant, _, _, heure = self.attente_placement
            if maintenant - heure > DELAI_PLACEMENT:
                self.attente_placement = None
                texte = ("Placement sans réponse d'AMCL : la localisation est-elle "
                         'démarrée ? (LiDAR, carte chargée)')
                self.signaler('erreur', texte)
                self.repondre(identifiant, 'erreur', texte, self.etat_publie)
        # Personne n'écoute : rien à calculer (sobriété).
        if self.pub_sante.get_subscription_count() == 0:
            return
        if maintenant - self.heure_navigation >= PERIODE_NAVIGATION:
            self.heure_navigation = maintenant
            self.demander_etat_navigation()
        self.mesurer_localisation(maintenant)
        self.publier_sante(maintenant)

    def demander_etat_navigation(self):
        """Demande à bt_navigator son état de cycle de vie, sans attendre la réponse.

        Le serveur NavigateToPose existe dès que bt_navigator est configuré, même
        inactif (démarrage avorté) : seul l'état dit si une destination sera acceptée.
        """
        if not self.client_etat_navigation.service_is_ready():
            self.etat_navigation = 'absente'
            return

        def recevoir(futur):
            reponse = futur.result()
            if reponse is not None:
                actif = reponse.current_state.id == State.PRIMARY_STATE_ACTIVE
                self.etat_navigation = 'active' if actif else 'inactive'
        self.client_etat_navigation.call_async(GetState.Request()).add_done_callback(recevoir)

    def publier_sante(self, maintenant):
        """Santé du robot pour la page (appelée seulement si quelqu'un écoute)."""
        if self.heure_etat_tete is None or maintenant - self.heure_etat_tete > TETE_ABSENTE:
            tete = 'absente'
        else:
            tete = self.etat_tete
        occupe = None
        if self.commande_en_cours is not None:
            texte, debut = self.commande_en_cours
            occupe = {'texte': texte, 'depuis': round(maintenant - debut, 1)}
        sante = {
            'role': self.etat_publie,
            'occupe': occupe,              # commande en cours de traitement, depuis quand (s)
            'navigation': self.etat_navigation,
            'place': self.place,
            'roues': self.cap_corps() is not None,
            'lidar': self.heure_scan is not None and maintenant - self.heure_scan < LIDAR_MUET,
            'tete': tete,
            'veille': self.endormi,       # navigation et LiDAR arrêtés exprès
            'file': len(self.file),
            'localisation': self.localisation,            # % des points du LiDAR sur les murs
            'processeur': self.processeur.charge(),        # % du Pi entier, None hors Linux
            'temperature': self.processeur.temperature(),  # °C
        }
        self.pub_sante.publish(String(data=json.dumps(sante, ensure_ascii=False)))

    def actualiser(self, arguments):
        """Republie état, points, position et carte (page qui vient de se connecter).

        Quand rosbridge s'est abonné avant que l'éditeur existe (démarrage du robot),
        il ne transmet pas le dernier message gardé (TRANSIENT_LOCAL) à une page qui
        se connecte après coup. Et AMCL ne republie sa position que quand le robot bouge.
        """
        self.etat_publie = None
        self.publier_etat()
        self.publier_points()
        if self.message_pose is not None:
            self.pub_position.publish(self.message_pose)
        if self.message_carte is not None:
            self.pub_carte.publish(self.message_carte)

    def arreter_systeme(self, action):
        """« redemarrer » (le programme) ou « eteindre » (le Pi) : rôle arrêté, puis l'ordre."""
        self.basculer(None)
        erreur = systeme.programmer(action)
        if erreur is not None:
            self.signaler('erreur', erreur)
        elif action == 'eteindre':
            self.signaler('info', "Le robot s'éteint. Attendre 10 s, puis couper la batterie.")
        else:
            self.signaler('info', 'Le robot redémarre : environ 1 min, puis le replacer '
                          'sur la carte.')

    def redemarrer_navigation(self, arguments):
        """Relance les serveurs de Nav2 si leur démarrage a avorté (voir cycle_de_vie.py)."""
        # Leur activation attend que le robot soit placé : inutile d'essayer avant.
        if self.pose_robot is None:
            self.signaler('avertissement', "Placer d'abord le robot sur la carte.")
            return
        self.basculer(None)
        self.signaler('info', 'Redémarrage de la navigation...')
        if cycle_de_vie.redemarrer_navigation(self):
            self.signaler('info', 'Navigation prête.')
        else:
            self.signaler('erreur', 'Redémarrage impossible : relancer le robot.')


def main():
    # Ctrl+C doit lever une KeyboardInterrupt (et non arrêter ROS aussitôt) pour
    # qu'on puisse annuler le trajet avant de quitter.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        repartiteur = Repartiteur()
    except (OSError, KeyError, ValueError, yaml.YAMLError) as erreur:
        print(f'Fichier de points invalide : {erreur}')
        rclpy.shutdown()
        sys.exit(1)

    try:
        repartiteur.boucle()
    except KeyboardInterrupt:
        repartiteur.get_logger().warn('Ctrl+C : annulation et arrêt.')
        repartiteur.annuler()

    repartiteur.destroyNode()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
