"""Cycle de vie des nœuds de Nav2 et de SLAM Toolbox.

Sert à basculer entre navigation (carte enregistrée) et cartographie (nouvelle
carte, ou carte reprise grâce à la mémoire de SLAM), et à redémarrer la
navigation. Ce sont des outils : le répartiteur les appelle, le rôle Cartographie
(roles/cartographie.py) décide de l'enchaînement.

Les deux ne peuvent pas tourner en même temps : chacun publierait sa propre idée
de la position du robot sur la carte (transformation map → odom).
  Navigation   : map_server + amcl, gérés par lifecycle_manager_localization (Nav2)
  Cartographie : slam_toolbox, démarré « à l'arrêt » par autonomie.launch.py
On passe de l'un à l'autre avec les services standards de cycle de vie de ROS 2,
sans rien relancer.

Le même mécanisme sert à redémarrer la navigation si son lancement a avorté
(voir redemarrer_navigation), et à la mettre en pause pendant la veille
(endormir, reveiller).

Ces fonctions font tourner ROS en attendant les réponses : comme pour BasicNavigator,
on les appelle depuis la boucle principale du répartiteur, jamais depuis une réception
de message. Elles ne dorment jamais sans faire tourner ROS (Repartiteur.attendre) :
les commandes reçues pendant l'attente obtiennent leur « reçu ».
"""
import subprocess
import tempfile

import rclpy
from geometry_msgs.msg import Pose2D
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.srv import ManageLifecycleNodes
from slam_toolbox.srv import DeserializePoseGraph, SerializePoseGraph
from std_srvs.srv import Empty

# Serveurs de navigation, dans l'ordre de démarrage (mêmes noms que autonomie.launch.py) :
# la conduite (sans carte), puis les trajets.
SERVEURS_NAVIGATION = ['controller_server', 'velocity_smoother', 'collision_monitor',
                       'smoother_server', 'planner_server', 'behavior_server', 'bt_navigator']

# Activer un serveur qui a une carte de coûts attend que le robot soit placé
# (initial_transform_timeout = 300 s dans nav2_params.yaml) : on laisse un peu plus.
DELAI_ACTIVATION = 330.0

# Veille : les deux gestionnaires des serveurs de navigation, et services du pilote du
# LiDAR (sllidar_ros2). Reprise de la navigation : quelques secondes sur le Pi.
CONDUITE = 'lifecycle_manager_conduite/manage_nodes'
TRAJETS = 'lifecycle_manager_navigation/manage_nodes'
ARRET_LIDAR, DEPART_LIDAR = '/stop_motor', '/start_motor'
DELAI_REPRISE = 30.0
DELAI_LIDAR = 10.0          # premières mesures après la relance
DELAI_SERVICE_LIDAR = 3.0   # simulation : pas de pilote, on n'attend pas plus

# Mémoire de SLAM Toolbox (compléter une carte). Ses services n'existent que
# lorsqu'il est actif (créés à l'activation).
ECRIRE_MEMOIRE = 'slam_toolbox/serialize_map'
RELIRE_MEMOIRE = 'slam_toolbox/deserialize_map'
DELAI_MEMOIRE = 30.0        # écrire ou relire tous les scans : quelques secondes


def client(noeud, type_service, nom):
    """Client du service « nom », créé une seule fois puis réutilisé.

    Un client tout juste créé peut perdre sa première demande : ROS 2 le dit prêt
    (wait_for_service) avant que les deux côtés se soient tout à fait trouvés.
    Observé le 2026-11-13 : la demande STARTUP de la localisation s'est perdue,
    le robot restait sans carte. Les clients sont donc créés au démarrage du
    répartiteur (preparer) et gardés.
    """
    clients = noeud.__dict__.setdefault('_clients_cycle_de_vie', {})
    if nom not in clients:
        clients[nom] = noeud.create_client(type_service, nom)
    return clients[nom]


def preparer(noeud):
    """Crée d'avance tous les clients utilisés ici (à appeler au démarrage)."""
    client(noeud, ManageLifecycleNodes, 'lifecycle_manager_localization/manage_nodes')
    client(noeud, ManageLifecycleNodes, CONDUITE)
    client(noeud, ManageLifecycleNodes, TRAJETS)
    client(noeud, Empty, ARRET_LIDAR)
    client(noeud, Empty, DEPART_LIDAR)
    client(noeud, ChangeState, 'slam_toolbox/change_state')
    client(noeud, SerializePoseGraph, ECRIRE_MEMOIRE)
    client(noeud, DeserializePoseGraph, RELIRE_MEMOIRE)
    for nom in SERVEURS_NAVIGATION:
        client(noeud, GetState, f'{nom}/get_state')
        client(noeud, ChangeState, f'{nom}/change_state')


def appeler_service(noeud, type_service, nom, requete, delai=10.0):
    """Appelle un service et attend la réponse (None si absent ou trop lent)."""
    service = client(noeud, type_service, nom)
    if not noeud.attendre(service.service_is_ready, delai):
        noeud.get_logger().error(f'Service indisponible : {nom}')
        return None
    futur = service.call_async(requete)
    rclpy.spin_until_future_complete(noeud, futur, timeout_sec=delai)
    if futur.result() is None:
        noeud.get_logger().error(f'Pas de réponse de {nom} après {delai:.0f} s')
    return futur.result()


def localisation(noeud, commande):
    """Arrête (RESET) ou redémarre (STARTUP) map_server + amcl.

    RESET plutôt qu'une simple pause (PAUSE) : en pause, map_server garderait sa
    dernière carte prête à être renvoyée à tout nouvel abonné, et map_saver_cli
    risquerait d'enregistrer l'ancienne carte au lieu de la nouvelle.
    """
    reponse = appeler_service(noeud, ManageLifecycleNodes,
                              'lifecycle_manager_localization/manage_nodes',
                              ManageLifecycleNodes.Request(command=commande))
    return reponse is not None and reponse.success


def changer_etat(noeud, nom, *transitions, delai=10.0):
    """Applique des transitions de cycle de vie au nœud « nom », dans l'ordre."""
    for transition in transitions:
        requete = ChangeState.Request()
        requete.transition.id = transition
        reponse = appeler_service(noeud, ChangeState, f'{nom}/change_state', requete, delai)
        if reponse is None or not reponse.success:
            noeud.get_logger().error(f'{nom} : transition {transition} refusée')
            return False
    return True


def slam(noeud, *transitions):
    """Applique des transitions de cycle de vie à slam_toolbox, dans l'ordre."""
    return changer_etat(noeud, 'slam_toolbox', *transitions)


def redemarrer_navigation(noeud):
    """Remet en marche les serveurs de navigation restés arrêtés.

    Cas typique : le robot n'a pas été placé dans les 5 min après le lancement.
    Nav2 a alors abandonné son démarrage à mi-chemin : certains serveurs sont
    actifs, d'autres seulement configurés. On reprend serveur par serveur :
    configurer ce qui ne l'est pas, activer ce qui ne l'est pas.
    (Un RESET du gestionnaire de Nav2 risquerait d'échouer : il s'arrête dès qu'il
    ne peut pas désactiver un serveur, ce qui arrive si ce serveur n'est pas actif.)
    """
    for nom in SERVEURS_NAVIGATION:
        reponse = appeler_service(noeud, GetState, f'{nom}/get_state', GetState.Request())
        if reponse is None:
            return False
        etat = reponse.current_state.id
        if etat == State.PRIMARY_STATE_UNCONFIGURED:
            if not changer_etat(noeud, nom, Transition.TRANSITION_CONFIGURE):
                return False
            etat = State.PRIMARY_STATE_INACTIVE
        if etat == State.PRIMARY_STATE_INACTIVE:
            if not changer_etat(noeud, nom, Transition.TRANSITION_ACTIVATE,
                                delai=DELAI_ACTIVATION):
                return False
        elif etat != State.PRIMARY_STATE_ACTIVE:
            noeud.get_logger().error(f'{nom} : état {reponse.current_state.label}, '
                                     'relancer le robot')
            return False
    return True


def navigation(noeud, commande, *gestionnaires, delai=10.0):
    """Commande (PAUSE, RESUME) aux gestionnaires, dans l'ordre ; s'arrête au premier échec."""
    for nom in gestionnaires:
        reponse = appeler_service(noeud, ManageLifecycleNodes, nom,
                                  ManageLifecycleNodes.Request(command=commande), delai)
        if reponse is None or not reponse.success:
            return False
    return True


def cartes_de_couts_actives(noeud):
    """Vrai si les serveurs qui portent les cartes de coûts sont actifs.

    À vérifier avant clearAllCostmaps (BasicNavigator) : il attend la réponse sans
    limite, et un serveur en cours d'activation ne répond pas (jusqu'à 5 min).
    """
    for nom in ('controller_server', 'planner_server'):
        reponse = appeler_service(noeud, GetState, f'{nom}/get_state', GetState.Request(), 2.0)
        if reponse is None or reponse.current_state.id != State.PRIMARY_STATE_ACTIVE:
            return False
    return True


def endormir(noeud):
    """Veille : serveurs de navigation en pause, puis LiDAR arrêté.

    PAUSE désactive les serveurs (cartes de coûts, planificateur, contrôleur...)
    sans les détruire : la reprise prend quelques secondes au lieu d'un lancement
    complet. AMCL (localisation) reste actif : la position est gardée. Le LiDAR
    n'est arrêté qu'après la pause (sinon les cartes de coûts réclameraient ses
    mesures). Renvoie False si la navigation n'a pas pu être mise en pause.
    """
    # Les trajets d'abord : ils se servent de la conduite.
    if not navigation(noeud, ManageLifecycleNodes.Request.PAUSE, TRAJETS, CONDUITE):
        return False
    if appeler_service(noeud, Empty, ARRET_LIDAR, Empty.Request(),
                       DELAI_SERVICE_LIDAR) is None:
        noeud.get_logger().warn('LiDAR : arrêt impossible, il continue de tourner')
    return True


def reveiller(noeud, lidar_repond):
    """Fin de la veille : LiDAR relancé, attente de ses mesures, puis navigation reprise.

    lidar_repond() : vrai quand un scan est arrivé depuis la relance. Renvoie False
    si la navigation n'a pas repris (le LiDAR muet est signalé, mais on reprend quand
    même : la page montrera le témoin LiDAR en panne).
    """
    # Service absent (simulation) : le LiDAR n'a pas été arrêté, ses mesures arrivent.
    appeler_service(noeud, Empty, DEPART_LIDAR, Empty.Request(), DELAI_SERVICE_LIDAR)
    if not noeud.attendre(lidar_repond, DELAI_LIDAR):
        noeud.get_logger().error('LiDAR : pas de mesure après la relance')
    return navigation(noeud, ManageLifecycleNodes.Request.RESUME, CONDUITE, TRAJETS,
                      delai=DELAI_REPRISE)


def demarrer(noeud):
    """Navigation → cartographie. En cas d'échec, on revient à la navigation."""
    if not localisation(noeud, ManageLifecycleNodes.Request.RESET):
        return False
    # CONFIGURE crée une carte vierge, ACTIVATE lance la cartographie.
    if slam(noeud, Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
        return True
    localisation(noeud, ManageLifecycleNodes.Request.STARTUP)
    return False


def arreter(noeud):
    """Cartographie → navigation. CLEANUP efface la carte gardée en mémoire par SLAM.

    Au redémarrage, map_server recharge la carte du lancement : l'appelant doit
    ensuite charger la bonne carte (changeMap) et redonner la position du robot.
    """
    slam_arrete = slam(noeud, Transition.TRANSITION_DEACTIVATE, Transition.TRANSITION_CLEANUP)
    return localisation(noeud, ManageLifecycleNodes.Request.STARTUP) and slam_arrete


def ecrire_memoire(noeud, chemin_sans_extension):
    """Enregistre la mémoire de SLAM : crée <chemin>.posegraph et <chemin>.data.

    C'est elle, et non l'image de la carte, qui permet de compléter la carte plus
    tard. Chemin absolu : un chemin relatif partirait du dossier de SLAM Toolbox.
    """
    reponse = appeler_service(noeud, SerializePoseGraph, ECRIRE_MEMOIRE,
                              SerializePoseGraph.Request(filename=chemin_sans_extension),
                              DELAI_MEMOIRE)
    return reponse is not None and reponse.result == SerializePoseGraph.Response.RESULT_SUCCESS


def relire_memoire(noeud, chemin_sans_extension, x, y, theta):
    """Recharge une mémoire de SLAM (SLAM déjà actif) pour continuer la carte.

    START_AT_GIVEN_POSE : SLAM part de la position donnée (celle d'AMCL), la vérifie
    sur les murs déjà connus autour, puis ajoute les nouveaux scans à la carte. Les
    murs connus restent dans le même repère : les points nommés restent valables.
    SLAM ne signale pas un fichier illisible (il l'écrit seulement dans son journal) :
    l'appelant vérifie avant que le fichier existe.
    """
    requete = DeserializePoseGraph.Request(
        filename=chemin_sans_extension,
        match_type=DeserializePoseGraph.Request.START_AT_GIVEN_POSE,
        initial_pose=Pose2D(x=float(x), y=float(y), theta=float(theta)))
    return appeler_service(noeud, DeserializePoseGraph, RELIRE_MEMOIRE, requete,
                           DELAI_MEMOIRE) is not None


def sauvegarder(noeud, chemin_sans_extension):
    """Enregistre la carte publiée sur /map : crée <chemin>.pgm et <chemin>.yaml.

    Même outil qu'à l'étape 2 (map_saver_cli de Nav2), lancé comme une commande.
    Son délai d'attente de la carte est de 2 s par défaut : trop court quand tout
    le robot tourne (le nouveau programme met du temps à « trouver » les autres).
    On le porte à 10 s.
    """
    commande = ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', chemin_sans_extension,
                '--ros-args', '-p', 'save_map_timeout:=10.0']
    # Lancé à part (Popen) : pendant l'enregistrement, ROS continue de tourner.
    # Sa sortie va dans un fichier temporaire (un tuyau plein bloquerait le programme).
    with tempfile.TemporaryFile(mode='w+') as sortie:
        programme = subprocess.Popen(commande, stdout=sortie, stderr=subprocess.STDOUT, text=True)
        fini = noeud.attendre(lambda: programme.poll() is not None, 60.0)
        if not fini:
            programme.kill()
            programme.wait()
            noeud.get_logger().error('map_saver_cli : pas de réponse après 60 s')
            return False
        if programme.returncode != 0:
            # Dernières lignes affichées par map_saver_cli, pour comprendre l'échec.
            sortie.seek(0)
            lignes = sortie.read().strip().splitlines()[-5:]
            noeud.get_logger().error('map_saver_cli : ' + ' | '.join(lignes))
            return False
    return True
