"""Partie commune au vrai robot et à la simulation : tout ce qui ne parle pas au matériel.

Inclus par robot.launch.py (vrai robot) et argos.launch.py (simulation), qui
n'ajoutent que leurs pilotes (ou Gazebo). Un seul endroit, donc un seul
comportement :
  1. Localisation : map_server + AMCL dans le processus de Nav2
     + SLAM Toolbox à l'arrêt, démarré par le répartiteur pour créer une carte
  2. Navigation : seulement les serveurs utiles, tous dans un seul processus.
     Retirés par rapport à Nav2 : docking_server, route_server, waypoint_follower.
     En deux groupes : la conduite (sans carte ni placement, active tout de suite) et
     les trajets (ils attendent le placement). Plus le planificateur du suivi d'une
     personne, sans carte, à l'arrêt tant qu'on ne suit personne.
  3. Garde LiDAR du rôle Manuel : collision_monitor seul (config/garde_manuel.yaml),
     démarré tout de suite, sans carte ni placement
  4. Répartiteur (argos_mission) + page web (argos_web)

Arguments : carte, dossier_cartes, simulation (true : horloge de Gazebo et
réglages de la simulation seuls ; false : plus nav2_robot.yaml et slam_robot.yaml),
reglages_argos (true : nav2_robot.yaml et slam_robot.yaml même en simulation, pour le
jumeau d'Argos), lidar_x, lidar_cap (place du LiDAR sur le robot, pour le répartiteur).
Pas d'inclusion de nav2_bringup : ce paquet tire Gazebo et RViz (722 paquets) sur le Pi.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode, ParameterFile
from nav2_common.launch import RewrittenYaml

# Conduire sans rien heurter : repère des roues et LiDAR, ni carte ni placement. Actifs dès
# le lancement ; servent aux trajets et au suivi d'une personne. Dans l'ordre de démarrage.
SERVEURS_CONDUITE = [
    ('nav2_controller', 'nav2_controller::ControllerServer', 'controller_server'),
    ('nav2_velocity_smoother', 'nav2_velocity_smoother::VelocitySmoother',
     'velocity_smoother'),
    ('nav2_collision_monitor', 'nav2_collision_monitor::CollisionMonitor',
     'collision_monitor'),
]
# Aller d'un point à un autre : ont besoin de la carte. Le planificateur attend le placement
# et bloque ceux qui le suivent : c'est pourquoi la conduite est dans un groupe à part.
SERVEURS_TRAJETS = [
    ('nav2_smoother', 'nav2_smoother::SmootherServer', 'smoother_server'),
    ('nav2_planner', 'nav2_planner::PlannerServer', 'planner_server'),
    ('nav2_behaviors', 'behavior_server::BehaviorServer', 'behavior_server'),
    ('nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator', 'bt_navigator'),
]
SUIVI = 'suivi'         # espace de noms du planificateur du suivi : /suivi/planner_server


def gestionnaire(nom, noeuds):
    """Gestionnaire de cycle de vie qui démarre « noeuds » tout seul (autostart)."""
    return ComposableNode(package='nav2_lifecycle_manager',
                          plugin='nav2_lifecycle_manager::LifecycleManager',
                          name=nom, parameters=[{'autostart': True, 'node_names': noeuds}])


def dans_nav2(noeuds):
    """Charge « noeuds » dans le processus de Nav2 (nav2_container)."""
    return LoadComposableNodes(target_container='/nav2_container',
                               composable_node_descriptions=noeuds)


def lancer(context):
    """Construit les nœuds une fois les arguments connus (valeurs Python simples)."""
    def valeur(nom):
        return LaunchConfiguration(nom).perform(context)

    simulation = valeur('simulation') == 'true'
    # Réglages du vrai robot : sur le robot, et pour son jumeau en simulation.
    argos = not simulation or valeur('reglages_argos') == 'true'
    dossier_argos = get_package_share_directory('argos_mission')
    config = os.path.join(dossier_argos, 'config')
    fichier_carte = os.path.join(valeur('dossier_cartes'), valeur('carte') + '.yaml')
    fichier_points = os.path.join(valeur('dossier_cartes'), valeur('carte') + '_points.yaml')
    # Réglages de la simulation, puis ceux du vrai robot par-dessus. Sans
    # substitution « $(...) » : nav2_params.yaml en cite une dans un commentaire
    # (paquet nav2_route, absent du Pi), qui ferait échouer le lancement.
    noms = ['nav2_params.yaml', 'nav2_robot.yaml'] if argos else ['nav2_params.yaml']
    params = [ParameterFile(os.path.join(config, nom), allow_substs=False) for nom in noms]
    horloge = {'use_sim_time': simulation}           # horloge de Gazebo en simulation
    params.append(horloge)
    # Planificateur du suivi : les mêmes fichiers, rangés sous « suivi », puis les siens.
    params_suivi = [ParameterFile(RewrittenYaml(source_file=os.path.join(config, nom),
                                                root_key=SUIVI, param_rewrites={}),
                                  allow_substs=False) for nom in noms + ['nav2_suivi.yaml']]
    params_suivi.append(horloge)

    # --- Nav2 dans un seul processus (« composition ») --------------------------
    conteneur = Node(
        package='rclcpp_components', executable='component_container_isolated',
        # Les cartes de coûts lisent leurs réglages ici, pas dans leur propre nœud.
        name='nav2_container', parameters=params + params_suivi + [{'autostart': True}],
        output='screen')

    # --- 1. Localisation --------------------------------------------------------
    localisation = dans_nav2([
        ComposableNode(package='nav2_map_server', plugin='nav2_map_server::MapServer',
                       name='map_server', parameters=params + [{'yaml_filename': fichier_carte}]),
        ComposableNode(package='nav2_amcl', plugin='nav2_amcl::AmclNode',
                       name='amcl', parameters=params),
        # Même nom que dans nav2_bringup : le répartiteur s'en sert (cycle_de_vie.py).
        gestionnaire('lifecycle_manager_localization', ['map_server', 'amcl']),
    ])
    # SLAM Toolbox (cartographie) : lancé « à l'arrêt » (autostart false). Le
    # répartiteur le démarre seulement quand on crée une carte (cycle_de_vie.py).
    arguments_slam = {'autostart': 'false', 'use_sim_time': str(simulation).lower()}
    if argos:
        arguments_slam['slam_params_file'] = os.path.join(config, 'slam_robot.yaml')
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
        launch_arguments=arguments_slam.items())

    # --- 2. Navigation ----------------------------------------------------------
    # Les serveurs qui publient des vitesses passent par le lisseur de vitesse.
    vers_lisseur = [('cmd_vel', 'cmd_vel_nav')]
    navigation = dans_nav2([
        ComposableNode(
            package=paquet, plugin=plugin, name=nom, parameters=params,
            remappings=vers_lisseur if nom in (
                'controller_server', 'behavior_server', 'velocity_smoother') else [])
        for paquet, plugin, nom in SERVEURS_CONDUITE + SERVEURS_TRAJETS
    ] + [
        # Mêmes noms dans cycle_de_vie.py (veille).
        gestionnaire('lifecycle_manager_conduite', [nom for _, _, nom in SERVEURS_CONDUITE]),
        gestionnaire('lifecycle_manager_navigation', [nom for _, _, nom in SERVEURS_TRAJETS]),
        # Sans gestionnaire : à l'arrêt, comme SLAM Toolbox.
        ComposableNode(package='nav2_planner', plugin='nav2_planner::PlannerServer',
                       name='planner_server', namespace=SUIVI,
                       parameters=params_suivi + [{'bond_heartbeat_period': 0.0}]),
    ])

    # --- 3. Garde LiDAR du rôle Manuel ------------------------------------------
    # Une instance de collision_monitor à part, avec son propre gestionnaire :
    # active dès le lancement, même si la navigation n'a pas démarré (robot pas
    # placé). Même montage que collision_monitor_node.launch.py de Nav2.
    garde_manuel = dans_nav2([
        ComposableNode(package='nav2_collision_monitor',
                       plugin='nav2_collision_monitor::CollisionMonitor', name='garde_manuel',
                       parameters=[os.path.join(config, 'garde_manuel.yaml'),
                                   {'use_sim_time': simulation}]),
        gestionnaire('lifecycle_manager_garde', ['garde_manuel']),
    ])

    # --- 4. Répartiteur et page web ---------------------------------------------
    repartiteur = Node(
        package='argos_mission', executable='repartiteur', output='screen',
        parameters=[{'fichier_points': fichier_points, 'use_sim_time': simulation,
                     # Place du LiDAR, pour le témoin de localisation.
                     'lidar_x': float(valeur('lidar_x')),
                     'lidar_cap': float(valeur('lidar_cap'))}])
    page_web = IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
        get_package_share_directory('argos_web'), 'launch', 'argos_web.launch.py')))

    return [conteneur, localisation, slam, navigation, garde_manuel, repartiteur, page_web]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('carte', description='Nom de la carte (fichier <carte>.yaml)'),
        DeclareLaunchArgument('dossier_cartes',
                              description='Dossier des cartes et des fichiers de points'),
        DeclareLaunchArgument('simulation', default_value='false',
                              description='true : Gazebo (horloge simulée, sans nav2_robot.yaml)'),
        DeclareLaunchArgument('reglages_argos', default_value='false',
                              description='true : réglages du vrai robot en simulation'),
        DeclareLaunchArgument('lidar_x', default_value='0.0',
                              description='Place du LiDAR devant l\'axe des roues (m)'),
        DeclareLaunchArgument('lidar_cap', default_value='0.0',
                              description='Orientation du LiDAR sur le robot (rad)'),
        OpaqueFunction(function=lancer),
    ])
