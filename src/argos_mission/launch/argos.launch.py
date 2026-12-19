"""Démarre le robot ARGOS simulé (Gazebo) en une commande.

  ros2 launch argos_mission argos.launch.py
  ros2 launch argos_mission argos.launch.py carte:=arene rviz:=false gazebo_gui:=false

Contenu :
  1. Simulation : Gazebo (monde entrepôt) + TurtleBot3 (repris de
     tb3_simulation_launch.py de nav2_bringup ; sur le vrai robot : les pilotes,
     voir robot.launch.py)
  2. autonomie.launch.py, commun avec le vrai robot : localisation, SLAM, Nav2,
     garde LiDAR du Manuel, répartiteur, page web (horloge de Gazebo)
  3. RViz (facultatif)

La simulation a son propre domaine ROS (DOMAINE), séparé du vrai robot (domaine 0) :
sur le même réseau, ses ordres l'atteindraient. Pour lui parler depuis un autre
terminal : export ROS_DOMAIN_ID=42. La page web marche sans rien changer.

Une carte « X » = maps/X.yaml (+ X.pgm) et ses points maps/X_points.yaml.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DOMAINE = '42'    # domaine ROS de la simulation ; le vrai robot est sur 0


def generate_launch_description():
    dossier_bringup = get_package_share_directory('nav2_bringup')
    dossier_sim = get_package_share_directory('nav2_minimal_tb3_sim')
    dossier_argos = get_package_share_directory('argos_mission')

    # --- Arguments de lancement -------------------------------------------------
    carte = LaunchConfiguration('carte')
    dossier_cartes = LaunchConfiguration('dossier_cartes')
    rviz = LaunchConfiguration('rviz')
    gazebo_gui = LaunchConfiguration('gazebo_gui')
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
    ]

    # --- 1. Simulation (repris de tb3_simulation_launch.py) ---------------------
    # Monde : entrepôt d'environ 27 x 45 m (worlds/warehouse.sdf de ce paquet).
    monde = os.path.join(dossier_argos, 'worlds', 'warehouse.sdf')
    gazebo = ExecuteProcess(cmd=['gz', 'sim', '-r', '-s', monde], output='screen')
    fenetre_gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        condition=IfCondition(gazebo_gui),
        launch_arguments={'gz_args': '-v4 -g '}.items())
    # Le robot apparaît au point (0, 0) de l'entrepôt (zone libre), qui devient
    # l'origine des cartes créées dans ce monde.
    robot_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(dossier_sim, 'launch', 'spawn_tb3.launch.py')),
        launch_arguments={
            'use_sim_time': 'true', 'robot_name': 'turtlebot3_waffle',
            'robot_sdf': os.path.join(dossier_sim, 'urdf', 'gz_waffle.sdf.xacro'),
            'x_pose': '0.00', 'y_pose': '0.00', 'z_pose': '0.01',
            'roll': '0.00', 'pitch': '0.00', 'yaw': '0.00',
        }.items())
    with open(os.path.join(dossier_sim, 'urdf', 'turtlebot3_waffle.urdf')) as fichier:
        description_robot = fichier.read()
    etat_robot = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'use_sim_time': True, 'robot_description': description_robot}],
        output='screen')

    # --- 2. Tout le reste : commun avec le vrai robot (autonomie.launch.py) -----
    autonomie = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(dossier_argos, 'launch',
                                                   'autonomie.launch.py')),
        launch_arguments={'carte': carte, 'dossier_cartes': dossier_cartes,
                          'simulation': 'true'}.items())

    # --- 3. RViz (facultatif) ---------------------------------------------------
    outil_rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(dossier_bringup, 'launch',
                                                   'rviz_launch.py')),
        condition=IfCondition(rviz),
        launch_arguments={'use_sim_time': 'true'}.items())

    # En premier : tout ce qui est lancé ensuite en hérite.
    isolement = SetEnvironmentVariable('ROS_DOMAIN_ID', DOMAINE)
    return LaunchDescription([isolement] + arguments + [
        robot_sim, gazebo, fenetre_gazebo, etat_robot, autonomie, outil_rviz,
    ])
