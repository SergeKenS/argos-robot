"""Démarre le VRAI robot ARGOS en une commande (sur le Pi).

  ros2 launch argos_mission robot.launch.py carte:=maison

Contenu (comme argos.launch.py, sans la simulation) :
  1. Pilotes : roues (pont_moteurs), tête (tourelle), LiDAR (sllidar_ros2, compilé
     dans ~/pilotes_ws), position du LiDAR sur le robot, caméra (fermée tant que
     personne ne regarde)
  2. Localisation : map_server + AMCL dans le processus de Nav2. Pas d'inclusion de
     nav2_bringup : ce paquet tire Gazebo et RViz (722 paquets) sur le Pi.
     + SLAM Toolbox à l'arrêt, démarré par le répartiteur pour créer une carte
  3. Navigation : mêmes serveurs que la simulation, mêmes réglages, plus
     config/nav2_robot.yaml (vitesses, rampe, taille du robot réel)
  4. Garde LiDAR du rôle Manuel : collision_monitor seul (config/garde_manuel.yaml),
     démarré tout de suite, sans carte ni placement
  5. Répartiteur (argos_mission) + page web (argos_web)

Prérequis : source ~/pilotes_ws/install/setup.bash (pilote du LiDAR).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode, ParameterFile

# Serveurs de navigation : même liste que argos.launch.py (doublon connu, voir
# ARCHITECTURE.md, « Points faibles »).
SERVEURS_NAVIGATION = [
    ('nav2_controller', 'nav2_controller::ControllerServer', 'controller_server'),
    ('nav2_smoother', 'nav2_smoother::SmootherServer', 'smoother_server'),
    ('nav2_planner', 'nav2_planner::PlannerServer', 'planner_server'),
    ('nav2_behaviors', 'behavior_server::BehaviorServer', 'behavior_server'),
    ('nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator', 'bt_navigator'),
    ('nav2_velocity_smoother', 'nav2_velocity_smoother::VelocitySmoother',
     'velocity_smoother'),
    ('nav2_collision_monitor', 'nav2_collision_monitor::CollisionMonitor',
     'collision_monitor'),
]

# LiDAR : nom fixe donné par sa puce USB (numéro de série), voir essais/lidar/README.md.
PORT_LIDAR = ('/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_'
              '2426acec1c5ef01189c75c401045c30f-if00-port0')
# Place du LiDAR sur le robot (essais/lidar/README.md) : 2,3 cm derrière l'axe des
# roues, tourné d'un demi-tour. Utilisée par position_lidar et par le répartiteur.
LIDAR_X = -0.023      # m
LIDAR_CAP = 3.14159   # rad


def generate_launch_description():
    dossier_argos = get_package_share_directory('argos_mission')
    dossier_base = get_package_share_directory('argos_base')

    # --- Arguments de lancement -------------------------------------------------
    carte = LaunchConfiguration('carte')
    dossier_cartes = LaunchConfiguration('dossier_cartes')
    arguments = [
        DeclareLaunchArgument('carte', default_value='maison',
                              description='Nom de la carte (fichier <carte>.yaml)'),
        # Hors du dépôt : cartes et points du robot sont des données, pas du code
        # (deployer.py les copie sur le PC avant chaque déploiement).
        DeclareLaunchArgument('dossier_cartes',
                              default_value=os.path.expanduser('~/argos_cartes'),
                              description='Dossier des cartes et des fichiers de points'),
    ]
    fichier_carte = PathJoinSubstitution([dossier_cartes, [carte, '.yaml']])
    fichier_points = PathJoinSubstitution([dossier_cartes, [carte, '_points.yaml']])
    # Réglages de la simulation, puis ceux du vrai robot par-dessus. Sans
    # substitution « $(...) » : nav2_params.yaml en cite une dans un commentaire
    # (paquet nav2_route, absent du Pi), qui ferait échouer le lancement.
    params = [
        ParameterFile(os.path.join(dossier_argos, 'config', nom), allow_substs=False)
        for nom in ('nav2_params.yaml', 'nav2_robot.yaml')
    ]

    # --- 1. Pilotes -------------------------------------------------------------
    roues = Node(
        package='argos_base', executable='pont_moteurs', output='screen',
        parameters=[os.path.join(dossier_base, 'config', 'base.yaml')])
    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('sllidar_ros2'), 'launch', 'sllidar_c1_launch.py')),
        launch_arguments={'serial_port': PORT_LIDAR}.items())
    # Position du LiDAR, mesurée le 2026-12-01 et vérifiée par un tour sur place
    # (essais/lidar/README.md) : 2,3 cm derrière l'axe des roues, 16 cm de haut,
    # tourné d'un demi-tour (sa flèche, vers l'avant du robot, est à 180° dans ROS).
    position_lidar = Node(
        package='tf2_ros', executable='static_transform_publisher', output='screen',
        arguments=['--x', str(LIDAR_X), '--y', '0', '--z', '0.16', '--yaw', str(LIDAR_CAP),
                   '--frame-id', 'base_link', '--child-frame-id', 'laser'])
    camera = Node(package='argos_base', executable='camera', output='screen')
    tete = Node(
        package='argos_base', executable='tourelle', output='screen',
        parameters=[os.path.join(dossier_base, 'config', 'tourelle.yaml')],
        respawn=True, respawn_delay=3.0)   # ESP32 débranché puis rebranché : il repart

    # --- 2 et 3. Nav2 dans un seul processus (« composition ») ------------------
    conteneur = Node(
        package='rclcpp_components', executable='component_container_isolated',
        name='nav2_container', parameters=params + [{'autostart': True}],
        output='screen')
    noeuds_localisation = [
        ComposableNode(package='nav2_map_server', plugin='nav2_map_server::MapServer',
                       name='map_server', parameters=params + [{'yaml_filename': fichier_carte}]),
        ComposableNode(package='nav2_amcl', plugin='nav2_amcl::AmclNode',
                       name='amcl', parameters=params),
        # Même nom que dans nav2_bringup : le répartiteur s'en sert (cycle_de_vie.py).
        ComposableNode(package='nav2_lifecycle_manager',
                       plugin='nav2_lifecycle_manager::LifecycleManager',
                       name='lifecycle_manager_localization',
                       parameters=[{'autostart': True, 'node_names': ['map_server', 'amcl']}]),
    ]
    localisation = LoadComposableNodes(target_container='/nav2_container',
                                       composable_node_descriptions=noeuds_localisation)
    # SLAM Toolbox (cartographie) : lancé « à l'arrêt » (autostart false). Le
    # répartiteur le démarre seulement quand on crée une carte (cycle_de_vie.py).
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
        launch_arguments={
            'autostart': 'false',
            'use_sim_time': 'false',
            'slam_params_file': os.path.join(dossier_argos, 'config', 'slam_robot.yaml'),
        }.items())

    # Les serveurs qui publient des vitesses passent par le lisseur de vitesse.
    vers_lisseur = [('cmd_vel', 'cmd_vel_nav')]
    noeuds_navigation = [
        ComposableNode(
            package=paquet, plugin=plugin, name=nom, parameters=params,
            remappings=vers_lisseur if nom in (
                'controller_server', 'behavior_server', 'velocity_smoother') else [])
        for paquet, plugin, nom in SERVEURS_NAVIGATION
    ] + [
        ComposableNode(
            package='nav2_lifecycle_manager',
            plugin='nav2_lifecycle_manager::LifecycleManager',
            name='lifecycle_manager_navigation',
            parameters=[{'autostart': True,
                         'node_names': [nom for _, _, nom in SERVEURS_NAVIGATION]}]),
    ]
    navigation = LoadComposableNodes(target_container='/nav2_container',
                                     composable_node_descriptions=noeuds_navigation)

    # --- 4. Garde LiDAR du rôle Manuel ------------------------------------------
    # Une instance de collision_monitor à part, avec son propre gestionnaire
    # (autostart) : active dès le lancement, même si la navigation n'a pas démarré
    # (robot pas placé). Même montage que collision_monitor_node.launch.py de Nav2.
    params_garde = os.path.join(dossier_argos, 'config', 'garde_manuel.yaml')
    noeuds_garde = [
        ComposableNode(package='nav2_collision_monitor',
                       plugin='nav2_collision_monitor::CollisionMonitor',
                       name='garde_manuel', parameters=[params_garde]),
        ComposableNode(package='nav2_lifecycle_manager',
                       plugin='nav2_lifecycle_manager::LifecycleManager',
                       name='lifecycle_manager_garde',
                       parameters=[{'autostart': True, 'node_names': ['garde_manuel']}]),
    ]
    garde_manuel = LoadComposableNodes(target_container='/nav2_container',
                                       composable_node_descriptions=noeuds_garde)

    # --- 5. Répartiteur et page web ---------------------------------------------
    repartiteur = Node(
        package='argos_mission', executable='repartiteur', output='screen',
        parameters=[{'fichier_points': fichier_points,
                     # Place du LiDAR, pour le témoin de localisation.
                     'lidar_x': LIDAR_X, 'lidar_cap': LIDAR_CAP}])
    page_web = IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
        get_package_share_directory('argos_web'), 'launch', 'argos_web.launch.py')))

    return LaunchDescription(arguments + [
        roues, tete, lidar, position_lidar, camera,
        conteneur, localisation, slam, navigation, garde_manuel,
        repartiteur, page_web,
    ])
