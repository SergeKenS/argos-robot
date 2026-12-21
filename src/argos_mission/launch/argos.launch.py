"""Démarre le robot ARGOS simulé (Gazebo) en une commande.

  ros2 launch argos_mission argos.launch.py
  ros2 launch argos_mission argos.launch.py carte:=arene rviz:=false gazebo_gui:=false
  ros2 launch argos_mission argos.launch.py robot:=argos monde:=maison carte:=maison_sim

Contenu :
  1. Simulation : Gazebo + un robot (sur le vrai robot : les pilotes, voir robot.launch.py)
       robot:=turtlebot (défaut) : TurtleBot3 (repris de tb3_simulation_launch.py)
       robot:=argos : jumeau d'Argos (paquet argos_simulation), mêmes mesures et mêmes
                      réglages de Nav2 que le vrai robot (nav2_robot.yaml)
       monde:=entrepot (défaut) ou maison (petite maison AWS)
  2. autonomie.launch.py, commun avec le vrai robot : localisation, SLAM, Nav2,
     garde LiDAR du Manuel, répartiteur, page web (horloge de Gazebo)
  3. RViz (facultatif)

La simulation a son propre domaine ROS (DOMAINE), séparé du vrai robot (domaine 0) :
sur le même réseau, ses ordres l'atteindraient. Pour lui parler depuis un autre
terminal : export ROS_DOMAIN_ID=42. La page web marche sans rien changer.

Une carte « X » = maps/X.yaml (+ X.pgm) et ses points maps/X_points.yaml.
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DOMAINE = '42'    # domaine ROS de la simulation ; le vrai robot est sur 0
# Jumeau d'Argos : place du LiDAR comme robot.launch.py ; apparaît en (x, y, cap) du monde.
LIDAR_X, LIDAR_CAP = '-0.023', '3.14159'
DEPART_MAISON = ('3.5', '0.0', '3.14159')   # = point « base » de maps/maison_sim_points.yaml


def generate_launch_description():
    # --- Arguments de lancement -------------------------------------------------
    arguments = [
        DeclareLaunchArgument('carte', default_value='arene',
                              description='Nom de la carte (fichier maps/<carte>.yaml)'),
        # Cartes de la simulation : maps/ du dépôt (celles du robot : ~/argos_cartes).
        DeclareLaunchArgument('dossier_cartes',
                              default_value=os.path.expanduser('~/Documents/Projet/argos_ws/maps'),
                              description='Dossier des cartes et des fichiers de points'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Ouvrir RViz (outil de dev, la page web suffit)'),
        DeclareLaunchArgument('gazebo_gui', default_value='true',
                              description="Afficher la fenêtre 3D de Gazebo"),
        DeclareLaunchArgument('robot', default_value='turtlebot',
                              description='turtlebot ou argos (jumeau du vrai robot)'),
        DeclareLaunchArgument('monde', default_value='entrepot',
                              description='entrepot ou maison'),
    ]
    return LaunchDescription([SetEnvironmentVariable('ROS_DOMAIN_ID', DOMAINE)] + arguments + [
        OpaqueFunction(function=lancer)])


def lancer(context):
    """Construit la simulation une fois les arguments connus."""
    def valeur(nom):
        return LaunchConfiguration(nom).perform(context)

    dossier_bringup = get_package_share_directory('nav2_bringup')
    dossier_argos = get_package_share_directory('argos_mission')
    rviz = LaunchConfiguration('rviz')
    gazebo_gui = LaunchConfiguration('gazebo_gui')
    jumeau = valeur('robot') == 'argos'

    # --- 1. Simulation ------------------------------------------------------------
    actions = []
    if valeur('monde') == 'maison':
        # Petite maison d'AWS (paquet easynav_playground_kobuki_worlds), environ 19 x 11 m.
        dossier_maison = get_package_share_directory('easynav_playground_kobuki_worlds')
        monde = os.path.join(dossier_maison, 'worlds', 'small_house.world')
        actions.append(AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                                                 os.path.join(dossier_maison, 'models')))
        depart = DEPART_MAISON
    else:
        # Entrepôt d'environ 27 x 45 m (worlds/warehouse.sdf de ce paquet).
        monde = os.path.join(dossier_argos, 'worlds', 'warehouse.sdf')
        depart = ('0.0', '0.0', '0.0')
    actions.append(ExecuteProcess(cmd=['gz', 'sim', '-r', '-s', monde], output='screen'))
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        condition=IfCondition(gazebo_gui),
        launch_arguments={'gz_args': '-v4 -g '}.items()))
    actions += jumeau_argos(depart) if jumeau else turtlebot(depart)

    # --- 2. Tout le reste : commun avec le vrai robot (autonomie.launch.py) -----
    # Jumeau : réglages du vrai robot (nav2_robot.yaml) et place de son LiDAR.
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(dossier_argos, 'launch',
                                                   'autonomie.launch.py')),
        launch_arguments={'carte': valeur('carte'), 'dossier_cartes': valeur('dossier_cartes'),
                          'simulation': 'true',
                          'reglages_argos': 'true' if jumeau else 'false',
                          'lidar_x': LIDAR_X if jumeau else '0.0',
                          'lidar_cap': LIDAR_CAP if jumeau else '0.0'}.items()))

    # --- 3. RViz (facultatif) ---------------------------------------------------
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(dossier_bringup, 'launch',
                                                   'rviz_launch.py')),
        condition=IfCondition(rviz),
        launch_arguments={'use_sim_time': 'true'}.items()))
    return actions


def turtlebot(depart):
    """TurtleBot3 (repris de tb3_simulation_launch.py de nav2_bringup)."""
    dossier_sim = get_package_share_directory('nav2_minimal_tb3_sim')
    x, y, cap = depart
    robot_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(dossier_sim, 'launch', 'spawn_tb3.launch.py')),
        launch_arguments={
            'use_sim_time': 'true', 'robot_name': 'turtlebot3_waffle',
            'robot_sdf': os.path.join(dossier_sim, 'urdf', 'gz_waffle.sdf.xacro'),
            'x_pose': x, 'y_pose': y, 'z_pose': '0.01',
            'roll': '0.00', 'pitch': '0.00', 'yaw': cap,
        }.items())
    with open(os.path.join(dossier_sim, 'urdf', 'turtlebot3_waffle.urdf')) as fichier:
        description_robot = fichier.read()
    etat_robot = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'use_sim_time': True, 'robot_description': description_robot}],
        output='screen')
    return [robot_sim, etat_robot]


def jumeau_argos(depart):
    """Jumeau d'Argos (argos_simulation) : comme les pilotes de robot.launch.py, plus la
    personne simulée du banc de suivi."""
    dossier = get_package_share_directory('argos_simulation')
    x, y, cap = depart
    # Le robot apparaît posé au sol : roues de 3,35 cm de rayon, base_link sur leur axe.
    apparition = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-name', 'argos', '-file',
                   os.path.join(dossier, 'modeles', 'argos', 'model.sdf'),
                   '-x', x, '-y', y, '-z', '0.04', '-Y', cap])
    # Roues, LiDAR, horloge ; plus le service qui déplace la personne simulée.
    pont = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=['/world/default/set_pose@ros_gz_interfaces/srv/SetEntityPose'],
        parameters=[{'config_file': os.path.join(dossier, 'config', 'pont_gazebo.yaml'),
                     'use_sim_time': True}])
    # Personne simulée (banc de suivi : argos_simulation/essai.py), 1,5 m devant le robot.
    personne = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-name', 'mannequin', '-file',
                   os.path.join(dossier, 'modeles', 'mannequin', 'model.sdf'),
                   '-x', str(float(x) + 1.5 * math.cos(float(cap))),
                   '-y', str(float(y) + 1.5 * math.sin(float(cap))), '-z', '0.0',
                   '-Y', cap])
    # Place du LiDAR : la même transformation que robot.launch.py.
    position_lidar = Node(
        package='tf2_ros', executable='static_transform_publisher', output='screen',
        arguments=['--x', LIDAR_X, '--y', '0', '--z', '0.16', '--yaw', LIDAR_CAP,
                   '--frame-id', 'base_link', '--child-frame-id', 'laser'],
        parameters=[{'use_sim_time': True}])
    return [apparition, personne, pont, position_lidar]
