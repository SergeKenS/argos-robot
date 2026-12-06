"""Tests du répartiteur : le vrai code de repartiteur.py, avec un faux ROS.

ROS et Nav2 sont remplacés par de faux modules qui notent ce qu'on leur demande.
On vérifie ainsi l'aiguillage des commandes et les états publiés, sans
simulation. Ce que ces tests ne voient pas : le vrai comportement de Nav2 et
de SLAM Toolbox (à vérifier en simulation, liste dans ETAPES.md).
Lancer : python3 -m pytest src/argos_mission/test/test_repartiteur.py
"""
import enum
import importlib
import json
import os
import sys
import time
import types

import pytest

POINTS = """\
points:
  base: {x: 0.0, y: 0.0, theta: 0.0}
  alpha: {x: 1.0, y: 2.0, theta: 0.0}
  beta: {x: 3.0, y: 4.0, theta: 0.0}
patrouille: [alpha, beta]
"""


class Objet(types.SimpleNamespace):
    """Objet vide dont tout attribut inconnu est un autre objet vide (faux message ROS)."""

    def __getattr__(self, nom):
        valeur = Objet()
        setattr(self, nom, valeur)
        return valeur

    def __call__(self, *_, **__):
        return Objet()


class Resultat(enum.Enum):
    """Faux TaskResult de nav2_simple_commander."""

    SUCCEEDED = 1
    CANCELED = 2
    FAILED = 3


class Editeur:
    """Faux éditeur ROS : garde les messages publiés."""

    def __init__(self):
        """Aucun message au départ, personne d'abonné."""
        self.messages = []
        self.abonnes = 0

    def publish(self, message):
        self.messages.append(message.data)

    def get_subscription_count(self):
        return self.abonnes


class FauxNavigateur:
    """Faux BasicNavigator : note les appels, répond ce que le test a prévu."""

    fichier_points = ''

    def __init__(self, node_name=''):
        """Prépare le journal des appels."""
        self.appels = []
        self.editeurs = {}
        self.nav2_accepte = True
        self.resultat = Resultat.SUCCEEDED
        # Serveur d'action navigate_to_pose (utilisé par goToPose)
        self.navigation_presente = True
        self.nav_to_pose_client = types.SimpleNamespace(
            wait_for_server=lambda timeout_sec: self.navigation_presente,
            server_is_ready=lambda: self.navigation_presente)
        self.editeurs_scan = 1          # pilote du LiDAR présent
        self.termine = False            # réponse de isTaskComplete
        # Service map_server/load_map (utilisé par changeMap)
        self.map_server_present = True
        self.change_maps_srv = types.SimpleNamespace(
            service_is_ready=lambda: self.map_server_present)
        self.minuteries = []
        self.etat_bt_navigator = None    # réponse de bt_navigator/get_state (None = absent)

    def create_publisher(self, _type, nom, _qos):
        self.editeurs[nom] = Editeur()
        return self.editeurs[nom]

    def create_subscription(self, *_, **__):
        pass

    def create_timer(self, periode, fonction):
        self.minuteries.append(fonction)

    def create_client(self, _type, nom):
        navigateur = self

        class Futur:
            def __init__(self):
                self.reponse = Objet(current_state=Objet(id=navigateur.etat_bt_navigator))

            def add_done_callback(self, fonction):
                fonction(types.SimpleNamespace(result=lambda: self.reponse))
        return types.SimpleNamespace(
            service_is_ready=lambda: navigateur.etat_bt_navigator is not None,
            call_async=lambda requete: Futur())

    def count_publishers(self, nom):
        return self.editeurs_scan if nom == '/scan' else 0

    def isTaskComplete(self):
        return self.termine

    def declare_parameter(self, _nom, _defaut):
        return types.SimpleNamespace(value=FauxNavigateur.fichier_points)

    def get_logger(self):
        muet = types.SimpleNamespace()
        muet.info = muet.warn = muet.error = lambda texte: None
        return muet

    def get_clock(self):
        return Objet()

    def goToPose(self, pose, behavior_tree=''):
        self.appels.append(('goToPose', pose.pose.position.x, pose.pose.position.y))
        return self.nav2_accepte

    def cancelTask(self):
        self.appels.append(('cancelTask',))

    def getResult(self):
        return self.resultat

    def changeMap(self, chemin):
        self.appels.append(('changeMap', os.path.basename(chemin)))

    def clearAllCostmaps(self):
        self.appels.append(('clearAllCostmaps',))

    def setInitialPose(self, pose):
        self.appels.append(('setInitialPose', pose.pose.position.x, pose.pose.position.y))


def faux_module(nom, **contenu):
    module = types.ModuleType(nom)
    module.__dict__.update(contenu)
    return module


@pytest.fixture
def robot(tmp_path, monkeypatch):
    """Un répartiteur réel, branché sur un faux ROS et une carte « test »."""
    (tmp_path / 'test.yaml').write_text('image: test.pgm\n')
    (tmp_path / 'autre.yaml').write_text('image: autre.pgm\n')
    (tmp_path / 'test_points.yaml').write_text(POINTS)
    FauxNavigateur.fichier_points = str(tmp_path / 'test_points.yaml')

    cycle = faux_module('argos_mission.cycle_de_vie')
    cycle.appels = []
    cycle.reussite = True
    cycle.preparer = lambda noeud: None
    for nom in ('demarrer', 'arreter', 'sauvegarder', 'redemarrer_navigation',
                'endormir', 'reveiller', 'cartes_de_couts_actives',
                'ecrire_memoire', 'relire_memoire'):
        def fonction(*_, nom=nom):
            cycle.appels.append(nom)
            return cycle.reussite
        setattr(cycle, nom, fonction)

    faux = {
        'rclpy': faux_module('rclpy', spin_once=lambda noeud, timeout_sec=0: None,
                             ok=lambda: True),
        'rclpy.qos': faux_module('rclpy.qos', DurabilityPolicy=Objet(), ReliabilityPolicy=Objet(),
                                 QoSProfile=lambda **_: None),
        'rclpy.signals': faux_module('rclpy.signals', SignalHandlerOptions=Objet()),
        'rclpy.serialization': faux_module('rclpy.serialization',
                                           deserialize_message=lambda brut, _type: brut),
        'ament_index_python': faux_module('ament_index_python'),
        'ament_index_python.packages': faux_module(
            'ament_index_python.packages', get_package_share_directory=lambda _: '/faux'),
        'geometry_msgs': faux_module('geometry_msgs'),
        'geometry_msgs.msg': faux_module('geometry_msgs.msg', PoseStamped=Objet,
                                         PoseWithCovarianceStamped=Objet,
                                         Twist=Objet, Vector3=Objet),
        'lifecycle_msgs': faux_module('lifecycle_msgs'),
        'lifecycle_msgs.msg': faux_module('lifecycle_msgs.msg',
                                          State=Objet(PRIMARY_STATE_ACTIVE=3)),
        'lifecycle_msgs.srv': faux_module('lifecycle_msgs.srv', GetState=Objet()),
        'nav2_msgs': faux_module('nav2_msgs'),
        'nav2_msgs.msg': faux_module('nav2_msgs.msg',
                                     CollisionMonitorState=Objet(DO_NOTHING=0)),
        'sensor_msgs': faux_module('sensor_msgs'),
        'sensor_msgs.msg': faux_module('sensor_msgs.msg', LaserScan=Objet),
        'nav_msgs': faux_module('nav_msgs'),
        'nav_msgs.msg': faux_module('nav_msgs.msg', Odometry=Objet, OccupancyGrid=Objet),
        'nav2_simple_commander': faux_module('nav2_simple_commander'),
        'nav2_simple_commander.robot_navigator': faux_module(
            'nav2_simple_commander.robot_navigator', BasicNavigator=FauxNavigateur,
            TaskResult=Resultat),
        'std_msgs': faux_module('std_msgs'),
        'std_msgs.msg': faux_module('std_msgs.msg', String=Objet),
        'argos_mission.cycle_de_vie': cycle,
    }
    for nom, module in faux.items():
        monkeypatch.setitem(sys.modules, nom, module)
    monkeypatch.delitem(sys.modules, 'argos_mission.repartiteur', raising=False)
    module = importlib.import_module('argos_mission.repartiteur')
    # Le paquet argos_mission garde ses sous-modules en attributs : on les remet aussi.
    import argos_mission
    monkeypatch.setattr(argos_mission, 'cycle_de_vie', cycle, raising=False)
    module.cycle_de_vie = cycle
    # Attentes d'un nœud absent : courtes, pour que les tests restent rapides.
    for nom in ('DELAI_NAVIGATION', 'DELAI_CARTE', 'DELAI_COSTMAPS'):
        monkeypatch.setattr(module, nom, 0.05)

    repartiteur = module.Repartiteur()
    repartiteur.cycle = cycle
    yield repartiteur
    sys.modules.pop('argos_mission.repartiteur', None)


def etats(robot):
    return robot.editeurs['/argos/etat'].messages


def journal(robot):
    return [json.loads(m)['niveau'] for m in robot.editeurs['/argos/journal'].messages]


def points_publies(robot):
    return json.loads(robot.editeurs['/argos/points'].messages[-1])


def arriver(robot, resultat=Resultat.SUCCEEDED):
    """Nav2 annonce la fin du trajet en cours."""
    assert robot.trajet_en_cours
    robot.resultat = resultat
    robot.fin_de_trajet()


# --- Liste de non-régression (essais/architecture/README.md) -------------------

def test_demarrage_au_repos(robot):
    assert etats(robot) == ['REPOS']
    assert points_publies(robot) == {
        'points': robot.cartes.points, 'patrouille': ['alpha', 'beta'],
        'carte': 'test', 'cartes': ['autre', 'test']}


def test_appel_arrivee_retour_au_repos(robot):
    robot.traiter_commande('appel alpha')
    arriver(robot)
    assert etats(robot) == ['REPOS', 'APPEL alpha', 'REPOS']
    assert robot.appels == [('goToPose', 1.0, 2.0)]
    assert not robot.trajet_en_cours


def test_retour_a_la_base(robot):
    robot.traiter_commande('base')
    assert etats(robot)[-1] == 'APPEL base'


def test_repos_annule_le_trajet(robot):
    robot.traiter_commande('  Appel   ALPHA ')     # majuscules et espaces tolérés
    robot.traiter_commande('repos')
    assert etats(robot) == ['REPOS', 'APPEL alpha', 'REPOS']
    assert robot.appels[-1] == ('cancelTask',)
    assert not robot.trajet_en_cours


def test_nouvel_appel_remplace_le_precedent(robot):
    robot.traiter_commande('appel alpha')
    robot.traiter_commande('appel beta')
    assert etats(robot)[-1] == 'APPEL beta'
    assert robot.appels == [('goToPose', 1.0, 2.0), ('cancelTask',), ('goToPose', 3.0, 4.0)]


def test_patrouille_boucle_saute_et_echoue(robot):
    robot.traiter_commande('patrouille')
    arriver(robot)
    arriver(robot, Resultat.FAILED)                # beta inaccessible : sauté
    assert etats(robot)[-3:] == ['PATROUILLE alpha', 'PATROUILLE beta', 'PATROUILLE alpha']
    arriver(robot, Resultat.FAILED)                # puis alpha aussi : tous inaccessibles
    assert etats(robot)[-1] == 'ECHEC alpha'
    assert not robot.trajet_en_cours
    robot.traiter_commande('repos')
    assert etats(robot)[-1] == 'REPOS'


def test_supprimer_un_point_de_la_patrouille_en_cours(robot):
    robot.traiter_commande('patrouille')
    robot.traiter_commande('supprimer alpha')
    assert etats(robot)[-1] == 'PATROUILLE alpha'  # le trajet en cours continue
    assert points_publies(robot)['patrouille'] == ['beta']
    robot.traiter_commande('supprimer beta')       # patrouille vide : arrêt propre
    assert etats(robot)[-1] == 'REPOS'
    assert robot.appels[-1] == ('cancelTask',)


def test_destination_refusee(robot):
    robot.nav2_accepte = False
    robot.traiter_commande('appel alpha')
    assert etats(robot)[-1] == 'ECHEC alpha'
    assert journal(robot) == ['erreur']
    assert not robot.trajet_en_cours


def test_nav2_absent_le_robot_ne_reste_pas_bloque(robot):
    robot.navigation_presente = False
    robot.traiter_commande('appel alpha')
    assert etats(robot)[-1] == 'ECHEC alpha'
    assert journal(robot) == ['erreur']
    assert not any(appel[0] == 'goToPose' for appel in robot.appels)
    assert not robot.trajet_en_cours


def test_trajet_annule_depuis_rviz(robot):
    robot.traiter_commande('appel alpha')
    arriver(robot, Resultat.CANCELED)
    assert etats(robot)[-1] == 'REPOS'


def test_changer_de_carte(robot):
    robot.traiter_commande('appel alpha')
    robot.traiter_commande('carte autre')
    assert etats(robot)[-1] == 'REPOS'
    assert robot.appels[-3:] == [('cancelTask',), ('changeMap', 'autre.yaml'),
                                 ('clearAllCostmaps',)]
    assert points_publies(robot)['carte'] == 'autre'
    assert points_publies(robot)['points'] == {}
    robot.traiter_commande('carte inexistante')
    assert journal(robot)[-1] == 'avertissement'
    assert robot.cartes.actuelle == 'autre'


def test_cartographie_enregistrer(robot):
    robot.traiter_commande('appel alpha')
    robot.traiter_commande('cartographier')
    assert etats(robot)[-1] == 'CARTOGRAPHIE'
    assert ('cancelTask',) in robot.appels
    # Tant qu'elle dure, tout le reste est refusé, même « repos ».
    for commande in ('repos', 'appel alpha', 'carte autre', 'ajouter ici'):
        robot.traiter_commande(commande)
    assert etats(robot)[-1] == 'CARTOGRAPHIE'
    assert journal(robot) == ['avertissement'] * 4

    robot.traiter_commande('enregistrer etage_2')
    assert etats(robot)[-1] == 'REPOS'
    assert robot.cycle.appels == ['demarrer', 'sauvegarder', 'ecrire_memoire', 'arreter']
    assert robot.appels[-3:] == [('changeMap', 'etage_2.yaml'), ('clearAllCostmaps',),
                                 ('setInitialPose', 0.0, 0.0)]
    assert points_publies(robot)['carte'] == 'etage_2'
    assert list(points_publies(robot)['points']) == ['base']


def test_map_server_absent_le_robot_ne_reste_pas_bloque(robot):
    robot.map_server_present = False
    robot.traiter_commande('carte autre')
    assert journal(robot) == ['erreur']
    assert robot.cartes.actuelle == 'test'          # rien n'a changé
    assert not any(appel[0] == 'changeMap' for appel in robot.appels)
    robot.traiter_commande('cartographier')
    robot.traiter_commande('enregistrer etage_2')
    assert etats(robot)[-1] == 'REPOS'
    assert journal(robot)[-1] == 'erreur'


def test_cartographie_abandonner(robot):
    robot.traiter_commande('cartographier')
    robot.traiter_commande('abandonner')
    assert etats(robot) == ['REPOS', 'CARTOGRAPHIE', 'REPOS']
    assert robot.cycle.appels == ['demarrer', 'arreter']
    assert robot.appels[-2:] == [('changeMap', 'test.yaml'), ('clearAllCostmaps',)]


def test_completer_la_carte_actuelle(robot, tmp_path):
    for extension in ('.pgm', '.posegraph', '.data'):
        (tmp_path / ('test' + extension)).write_text('x')
    robot.traiter_commande('completer')            # pas placé : refusé
    assert robot.cycle.appels == []
    robot.recevoir_pose(pose_amcl(1, 2))
    robot.traiter_commande('completer')
    assert etats(robot)[-1] == 'CARTOGRAPHIE test'
    assert robot.cycle.appels == ['demarrer', 'relire_memoire']
    robot.traiter_commande('enregistrer')
    assert etats(robot)[-1] == 'REPOS'
    assert robot.cycle.appels[2:] == ['sauvegarder', 'ecrire_memoire', 'arreter']
    assert (tmp_path / 'test_avant.yaml').read_text() == 'image: test_avant.pgm\n'
    assert points_publies(robot)['carte'] == 'test'


def test_cartographie_impossible_a_demarrer(robot):
    robot.cycle.reussite = False
    robot.traiter_commande('cartographier')
    assert etats(robot) == ['REPOS']
    assert journal(robot) == ['erreur']


def test_terminer_une_cartographie_qui_n_a_pas_commence(robot):
    robot.traiter_commande('enregistrer etage_2')
    robot.traiter_commande('abandonner')
    assert etats(robot) == ['REPOS']
    assert journal(robot) == ['avertissement'] * 2
    assert robot.cycle.appels == []                # SLAM n'a pas été touché


def test_redemarrer_la_navigation(robot):
    robot.traiter_commande('redemarrer_navigation')    # robot pas encore placé
    assert journal(robot) == ['avertissement']
    assert robot.cycle.appels == []
    robot.pose_robot = Objet()
    robot.traiter_commande('appel alpha')
    robot.traiter_commande('redemarrer_navigation')
    assert etats(robot)[-1] == 'REPOS'
    assert robot.cycle.appels == ['redemarrer_navigation']
    assert journal(robot)[-2:] == ['info', 'info']


def test_points_ajouter_et_refus(robot):
    robot.traiter_commande('ajouter chambre_101 2.5 -1')
    assert points_publies(robot)['points']['chambre_101'] == {'x': 2.5, 'y': -1.0, 'theta': 0.0}
    # Direction choisie sur la carte (glissé) : le robot regardera par là en arrivant.
    robot.traiter_commande('ajouter lit 1 2 1.5708')
    assert points_publies(robot)['points']['lit'] == {'x': 1.0, 'y': 2.0, 'theta': 1.57}
    for commande in ('ajouter ici', 'ajouter chambre x y', 'ajouter', 'ajouter a 1',
                     'supprimer', 'supprimer inconnu', 'definir_patrouille alpha nulle_part',
                     'danser'):
        robot.traiter_commande(commande)
    assert journal(robot) == ['info'] * 2 + ['avertissement'] * 8
    assert points_publies(robot)['patrouille'] == ['alpha', 'beta']
    robot.traiter_commande('definir_patrouille')
    assert points_publies(robot)['patrouille'] == []
    assert etats(robot) == ['REPOS']              # rien de tout cela ne fait bouger le robot


def test_manuel_conduite_relayee_seulement_en_manuel(robot):
    """La conduite de la page n'atteint les roues qu'en mode Manuel."""
    ordre = Objet(linear=Objet(x=0.3), angular=Objet(z=0.0))
    robot.recevoir_conduite(ordre)                    # au REPOS : ignorée
    assert robot.editeurs['cmd_vel'].messages == []
    robot.traiter_commande('manuel')
    assert etats(robot)[-1] == 'MANUEL'
    freinage = len(robot.editeurs['cmd_vel'].messages)  # entrée : un ordre 0 (frein)
    robot.recevoir_conduite(ordre)
    assert len(robot.editeurs['cmd_vel'].messages) == freinage + 1
    robot.traiter_commande('appel alpha')             # un autre rôle reprend les roues
    robot.recevoir_conduite(ordre)
    assert len(robot.editeurs['cmd_vel'].messages) == freinage + 2   # seulement le frein de sortie
    assert etats(robot)[-1] == 'APPEL alpha'


def test_manuel_avec_lidar_passe_par_collision_monitor(robot):
    """« manuel lidar » : conduite sur cmd_vel_smoothed (collision_monitor) ; libre : cmd_vel."""
    ordre = Objet(linear=Objet(x=0.3), angular=Objet(z=0.0))
    robot.traiter_commande('manuel lidar')
    assert etats(robot)[-1] == 'MANUEL lidar'
    direct = len(robot.editeurs['cmd_vel'].messages)
    robot.recevoir_conduite(ordre)
    assert len(robot.editeurs['cmd_vel_smoothed'].messages) == 1
    assert len(robot.editeurs['cmd_vel'].messages) == direct
    robot.traiter_commande('manuel libre')
    robot.recevoir_conduite(ordre)
    assert len(robot.editeurs['cmd_vel'].messages) == direct + 1
    assert etats(robot)[-1] == 'MANUEL'


def test_obstacle_signale_par_collision_monitor(robot):
    robot.recevoir_obstacle(Objet(action_type=3))      # APPROACH : il ralentit
    assert robot.obstacle
    robot.recevoir_obstacle(Objet(action_type=0))      # DO_NOTHING
    assert not robot.obstacle


def test_actualiser_republie_etat_et_points(robot):
    """Une page qui se connecte demande « actualiser » : état et points republiés."""
    avant_etats, avant_points = len(etats(robot)), len(robot.editeurs['/argos/points'].messages)
    robot.traiter_commande('actualiser')
    assert etats(robot)[avant_etats:] == ['REPOS']
    assert len(robot.editeurs['/argos/points'].messages) == avant_points + 1


# --- File d'attente et réponses aux commandes (protocole.py) ---------------------

def commande(texte, identifiant=None):
    """Message reçu sur /argos/commande (avec identifiant : forme JSON)."""
    if identifiant is None:
        return Objet(data=texte)
    return Objet(data=json.dumps({'id': identifiant, 'texte': texte}))


def reponses(robot):
    return [json.loads(m) for m in robot.editeurs['/argos/reponse'].messages]


def test_commandes_rapprochees_toutes_traitees(robot):
    """Défaut 1 de l'audit : deux commandes avant un tour de boucle, aucune perdue."""
    robot.recevoir_commande(commande('definir_patrouille alpha'))
    robot.recevoir_commande(commande('ajouter gamma 5 6'))
    robot.recevoir_commande(commande('appel gamma'))
    robot.tour()
    assert points_publies(robot)['patrouille'] == ['alpha']
    assert 'gamma' in points_publies(robot)['points']
    assert etats(robot)[-1] == 'APPEL gamma'
    assert not robot.file


def test_reponse_recu_puis_ok_avec_etat(robot):
    robot.recevoir_commande(commande('appel alpha', 'c1'))
    assert reponses(robot) == [{'id': 'c1', 'statut': 'recu', 'texte': ''}]
    robot.tour()
    assert reponses(robot)[-1] == {'id': 'c1', 'statut': 'ok', 'texte': '',
                                   'etat': 'APPEL alpha'}


def test_reponse_refus_et_erreur(robot):
    robot.recevoir_commande(commande('danser', 'c1'))
    robot.recevoir_commande(commande('appel inconnu', 'c2'))
    robot.nav2_accepte = False
    robot.recevoir_commande(commande('appel alpha', 'c3'))
    robot.tour()
    finales = [r for r in reponses(robot) if r['statut'] != 'recu']
    assert [(r['id'], r['statut']) for r in finales] == [
        ('c1', 'refus'), ('c2', 'refus'), ('c3', 'erreur')]
    assert 'danser' in finales[0]['texte']
    assert finales[2]['etat'] == 'ECHEC alpha'


def test_reponse_ok_avec_message(robot):
    robot.recevoir_commande(commande('ajouter gamma 1 2', 'c1'))
    robot.tour()
    assert reponses(robot)[-1]['statut'] == 'ok'
    assert reponses(robot)[-1]['texte'] == 'Point gamma enregistré : x=1.0 y=2.0'


def test_commande_a_l_ancienne_sans_reponse(robot):
    robot.recevoir_commande(commande('appel alpha'))
    robot.tour()
    assert etats(robot)[-1] == 'APPEL alpha'
    assert robot.editeurs['/argos/reponse'].messages == []


def test_commande_illisible_ignoree(robot):
    for texte in ('{pas du json', '{"texte": "appel alpha"}', '{"id": "c1"}'):
        robot.recevoir_commande(Objet(data=texte))
    assert not robot.file
    assert robot.editeurs['/argos/reponse'].messages == []


def test_commande_perimee_refusee(robot, monkeypatch):
    """Robot occupé longtemps : un vieil appel ne fait pas partir le robot."""
    robot.recevoir_commande(commande('appel alpha', 'c1'))
    robot.recevoir_commande(commande('actualiser', 'c2'))
    plus_tard = robot.file[0][2] + 60
    monkeypatch.setattr(sys.modules['argos_mission.repartiteur'].time, 'monotonic',
                        lambda: plus_tard)
    robot.tour()
    assert etats(robot)[-1] == 'REPOS'
    assert not any(appel[0] == 'goToPose' for appel in robot.appels)
    finales = [r for r in reponses(robot) if r['statut'] != 'recu']
    assert [(r['id'], r['statut']) for r in finales] == [('c1', 'refus'), ('c2', 'ok')]
    assert 'il y a 60 s' in finales[0]['texte']


def test_file_pleine(robot):
    for numero in range(60):
        robot.recevoir_commande(commande('actualiser', f'c{numero}'))
    assert len(robot.file) == 50
    assert reponses(robot)[-1]['statut'] == 'refus'


def pose_amcl(x, y):
    """Faux message amcl_pose."""
    return Objet(pose=Objet(pose=Objet(position=Objet(x=x, y=y),
                                       orientation=Objet(z=0.0, w=1.0))))


def test_placer_confirme_par_amcl(robot):
    robot.recevoir_commande(commande('placer 1.5 -2 0.5', 'c1'))
    robot.recevoir_commande(commande('placer 1 x 0', 'c2'))
    robot.recevoir_commande(commande('placer 1 2', 'c3'))
    robot.recevoir_commande(commande('placer nan 0 0', 'c4'))
    robot.tour()
    placement = robot.editeurs['initialpose'].messages
    assert len(placement) == 1                    # les trois autres sont refusés
    finales = [r for r in reponses(robot) if r['statut'] != 'recu']
    assert [(r['id'], r['statut']) for r in finales] == [
        ('c2', 'refus'), ('c3', 'refus'), ('c4', 'refus')]
    robot.recevoir_pose(pose_amcl(9.0, 9.0))      # ancienne position : pas une confirmation
    robot.recevoir_pose(pose_amcl(1.6, -2.1))     # AMCL a repris la position donnée
    assert reponses(robot)[-1]['id'] == 'c1'
    assert reponses(robot)[-1]['statut'] == 'ok'
    assert robot.place


def test_deux_placements_le_premier_recoit_une_reponse(robot):
    robot.recevoir_commande(commande('placer 1 1 0', 'c1'))
    robot.recevoir_commande(commande('placer 2 2 0', 'c2'))
    robot.tour()
    finales = [(r['id'], r['statut']) for r in reponses(robot) if r['statut'] != 'recu']
    assert finales == [('c1', 'refus')]
    robot.recevoir_pose(pose_amcl(2.0, 2.0))
    assert (reponses(robot)[-1]['id'], reponses(robot)[-1]['statut']) == ('c2', 'ok')


def test_actualiser_permis_pendant_la_cartographie(robot):
    robot.recevoir_commande(commande('cartographier', 'c1'))
    robot.tour()
    robot.recevoir_commande(commande('actualiser', 'c2'))
    robot.tour()
    derniere = reponses(robot)[-1]
    assert (derniere['id'], derniere['statut']) == ('c2', 'ok')
    assert derniere['etat'].startswith('CARTOGRAPHIE')


def test_placer_sans_reponse_d_amcl(robot, monkeypatch):
    robot.recevoir_commande(commande('placer 1 1 0', 'c1'))
    robot.tour()
    assert [r['statut'] for r in reponses(robot)] == ['recu']
    plus_tard = time.monotonic() + 10
    monkeypatch.setattr(sys.modules['argos_mission.repartiteur'].time, 'monotonic',
                        lambda: plus_tard)
    robot.surveiller()
    assert reponses(robot)[-1]['statut'] == 'erreur'


def test_placer_refuse_en_cartographie(robot):
    robot.traiter_commande('cartographier')
    robot.traiter_commande('placer 0 0 0')         # pas d'AMCL pendant la cartographie
    assert robot.editeurs['initialpose'].messages == []


def test_repos_passe_devant(robot):
    """« repos » arrive après deux appels en attente : ils sont annulés, pas exécutés."""
    robot.recevoir_commande(commande('appel alpha', 'c1'))
    robot.recevoir_commande(commande('ajouter gamma 1 1', 'c2'))
    robot.recevoir_commande(commande('patrouille', 'c3'))
    robot.recevoir_commande(commande('repos', 'c4'))
    robot.tour()
    assert not any(appel[0] == 'goToPose' for appel in robot.appels)
    assert 'gamma' in points_publies(robot)['points']
    finales = {r['id']: r['statut'] for r in reponses(robot) if r['statut'] != 'recu'}
    assert finales == {'c1': 'refus', 'c2': 'ok', 'c3': 'refus', 'c4': 'ok'}


def test_erreur_interne_signalee_et_robot_vivant(robot):
    robot.roles[0].commande = lambda mots: 1 / 0     # bogue dans le rôle Service
    robot.recevoir_commande(commande('appel alpha', 'c1'))
    robot.recevoir_commande(commande('ajouter gamma 1 1', 'c2'))
    robot.tour()
    finales = {r['id']: r['statut'] for r in reponses(robot) if r['statut'] != 'recu'}
    assert finales == {'c1': 'erreur', 'c2': 'ok'}


def test_carte_chargee_avec_reserve_est_un_succes(robot, tmp_path):
    (tmp_path / 'autre_points.yaml').write_text('points: {}\npatrouille: [fantome]\n')
    robot.recevoir_commande(commande('carte autre', 'c1'))
    robot.tour()
    assert reponses(robot)[-1]['statut'] == 'ok'
    assert 'ignorés' in reponses(robot)[-1]['texte']


def sante(robot):
    return json.loads(robot.editeurs['/argos/sante'].messages[-1])


def test_sante_seulement_si_quelqu_un_ecoute(robot):
    robot.surveiller()
    assert robot.editeurs['/argos/sante'].messages == []
    robot.editeurs['/argos/sante'].abonnes = 1
    robot.surveiller()
    recue = sante(robot)
    # Processeur et température : valeurs selon la machine (testées dans test_processeur.py).
    assert 'processeur' in recue and 'temperature' in recue
    del recue['processeur'], recue['temperature']
    assert recue == {'role': 'REPOS', 'occupe': None, 'navigation': 'absente',
                     'place': False, 'roues': False, 'lidar': False, 'obstacle': False,
                     'tete': 'absente', 'veille': False, 'file': 0,
                     'localisation': None}
    assert robot.minuteries == [robot.surveiller]     # elle tourne aussi pendant les attentes


def test_sante_tete_navigation_lidar_placement(robot):
    robot.editeurs['/argos/sante'].abonnes = 1
    robot.etat_bt_navigator = 2                    # configuré mais inactif
    robot.recevoir_etat_tete(Objet(data='muette'))
    robot.recevoir_scan(None)
    robot.recevoir_pose(pose_amcl(0, 0))
    robot.surveiller()
    assert sante(robot)['navigation'] == 'inactive'
    assert sante(robot)['tete'] == 'muette'
    assert sante(robot)['lidar'] is True
    assert sante(robot)['place'] is True
    robot.traiter_commande('carte autre')          # nouvelle carte : à replacer
    robot.surveiller()
    assert sante(robot)['place'] is False


def test_sante_dit_ce_qui_occupe_le_robot(robot):
    robot.editeurs['/argos/sante'].abonnes = 1
    vu = []

    def redemarrage_long(noeud):
        noeud.surveiller()                         # la minuterie tourne pendant l'attente
        vu.append(sante(noeud)['occupe'])
        return True
    robot.cycle.redemarrer_navigation = redemarrage_long
    robot.recevoir_pose(pose_amcl(0, 0))
    robot.recevoir_commande(commande('redemarrer_navigation', 'c1'))
    robot.tour()
    assert vu[0]['texte'] == 'redemarrer_navigation'
    assert reponses(robot)[-1]['statut'] == 'ok'


# --- Veille (économie de batterie) ------------------------------------------------

@pytest.fixture
def horloge(robot, monkeypatch):
    """Heure du répartiteur avancée à la main : horloge['t'] += secondes."""
    temps = {'t': time.monotonic()}
    monkeypatch.setattr(sys.modules['argos_mission.repartiteur'].time, 'monotonic',
                        lambda: temps['t'])
    robot.heure_activite = temps['t']
    return temps


def test_veille_apres_deux_minutes_sans_commande(robot, horloge):
    robot.recevoir_pose(pose_amcl(0, 0))
    horloge['t'] += 119
    robot.tour()
    assert 'endormir' not in robot.cycle.appels
    horloge['t'] += 2
    robot.tour()
    assert robot.cycle.appels == ['endormir']
    assert etats(robot)[-1] == 'VEILLE'
    robot.editeurs['/argos/sante'].abonnes = 1
    robot.surveiller()
    assert sante(robot)['veille'] is True


def test_actualiser_ne_reveille_pas_une_commande_si(robot, horloge):
    robot.recevoir_pose(pose_amcl(0, 0))
    robot.traiter_commande('veille')
    assert etats(robot)[-1] == 'VEILLE'
    robot.recevoir_commande(commande('actualiser', 'c1'))
    robot.tour()
    assert robot.cycle.appels == ['endormir']      # une page ouverte ne réveille pas
    robot.recevoir_commande(commande('appel alpha', 'c2'))
    robot.tour()
    assert robot.cycle.appels == ['endormir', 'reveiller']
    assert etats(robot)[-1] == 'APPEL alpha'
    assert any(appel[0] == 'goToPose' for appel in robot.appels)


def test_pas_de_veille_pendant_une_tache_ni_sans_placement(robot, horloge):
    horloge['t'] += 300
    robot.tour()                                   # pas placé : la navigation n'a pas démarré
    assert robot.cycle.appels == []
    robot.recevoir_pose(pose_amcl(0, 0))
    robot.traiter_commande('appel alpha')
    horloge['t'] += 300
    robot.tour()                                   # trajet en cours
    assert robot.cycle.appels == []


def test_veille_impossible_reessayee_plus_tard(robot, horloge):
    robot.recevoir_pose(pose_amcl(0, 0))
    robot.cycle.reussite = False
    horloge['t'] += 121
    robot.tour()
    robot.tour()
    assert robot.cycle.appels == ['endormir']      # pas d'essai à chaque tour
    assert etats(robot)[-1] == 'REPOS'
    assert journal(robot)[-1] == 'avertissement'
    horloge['t'] += 121
    robot.tour()
    assert robot.cycle.appels == ['endormir', 'endormir']


# --- Placement : obstacles mémorisés effacés ------------------------------------------

def test_placement_efface_les_obstacles_une_fois_amcl_d_accord(robot):
    robot.traiter_commande('placer 1 2 0')
    robot.tour()
    assert ('clearAllCostmaps',) not in robot.appels      # AMCL n'a pas encore répondu
    robot.recevoir_pose(pose_amcl(1, 2))
    robot.tour()
    assert robot.appels.count(('clearAllCostmaps',)) == 1
    robot.tour()
    assert robot.appels.count(('clearAllCostmaps',)) == 1   # une seule fois


def test_placement_nav2_pas_active_rien_a_effacer(robot):
    robot.cycle.reussite = False                   # serveurs pas encore actifs
    robot.traiter_commande('placer 1 2 0')
    robot.recevoir_pose(pose_amcl(1, 2))
    robot.tour()
    assert ('clearAllCostmaps',) not in robot.appels


# --- Menu ⏻ : réveiller, redémarrer, éteindre ---------------------------------------

def test_eteindre_sans_reveil_et_role_arrete(robot, monkeypatch):
    module = sys.modules['argos_mission.repartiteur']
    vu = []
    monkeypatch.setattr(module.systeme, 'programmer', lambda action: vu.append(action))
    robot.recevoir_pose(pose_amcl(0, 0))
    robot.traiter_commande('veille')
    robot.recevoir_commande(commande('eteindre', 'c1'))
    robot.tour()
    assert vu == ['eteindre']
    assert robot.cycle.appels == ['endormir']        # pas réveillé pour rien
    assert reponses(robot)[-1]['statut'] == 'ok'


def test_redemarrer_refuse_hors_service(robot, monkeypatch):
    module = sys.modules['argos_mission.repartiteur']
    monkeypatch.setattr(module.systeme, 'disponible', lambda: False)
    robot.recevoir_commande(commande('redemarrer', 'c1'))
    robot.tour()
    assert reponses(robot)[-1]['statut'] == 'erreur'


def test_reveiller(robot):
    robot.recevoir_pose(pose_amcl(0, 0))
    robot.traiter_commande('veille')
    robot.recevoir_commande(commande('reveiller', 'c1'))
    robot.tour()
    assert robot.cycle.appels == ['endormir', 'reveiller']
    assert etats(robot)[-1] == 'REPOS'
    assert reponses(robot)[-1]['statut'] == 'ok'
