"""Démarre le VRAI robot ARGOS en une commande (sur le Pi).

  ros2 launch argos_mission robot.launch.py carte:=maison

Contenu :
  1. Pilotes : roues (pont_moteurs), tête (tourelle), LiDAR (sllidar_ros2, compilé
     dans ~/pilotes_ws), position du LiDAR sur le robot, caméra (fermée tant que
     personne ne regarde)
  2. Vision : nœud « regard » (argos_vision), qui ne calcule que pendant un suivi
  3. autonomie.launch.py, commun avec la simulation : localisation, SLAM, Nav2,
     garde LiDAR du Manuel, répartiteur, page web ; ici avec config/nav2_robot.yaml
     et slam_robot.yaml (vitesses, rampe, taille du robot réel)

Prérequis : source ~/pilotes_ws/install/setup.bash (pilote du LiDAR).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# LiDAR : nom fixe donné par sa puce USB (numéro de série), voir essais/lidar/README.md.
PORT_LIDAR = ('/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_'
              '2426acec1c5ef01189c75c401045c30f-if00-port0')
# Place du LiDAR sur le robot (essais/lidar/README.md) : 2,3 cm derrière l'axe des
# roues, tourné d'un demi-tour. Utilisée par position_lidar et par le répartiteur.
LIDAR_X = -0.023      # m
LIDAR_CAP = 3.14159   # rad
# Python qui a ncnn (installé par pip hors de ROS, essais/raspberry/README.md). Il voit
# aussi les paquets du système et de ROS. Absent : le Python du système ; le nœud
# « regard » tourne quand même et signale la panne au premier suivi.
PYTHON_VISION = os.path.expanduser('~/argos_ia/venv/bin/python')


def generate_launch_description():
    dossier_argos = get_package_share_directory('argos_mission')
    dossier_base = get_package_share_directory('argos_base')
    dossier_vision = get_package_share_directory('argos_vision')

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

    # --- 2. Vision ---------------------------------------------------------------
    regard = Node(
        package='argos_vision', executable='regard', output='screen',
        prefix=PYTHON_VISION if os.path.exists(PYTHON_VISION) else None,
        parameters=[os.path.join(dossier_vision, 'config', 'regard.yaml')])

    # --- 3. Tout le reste : commun avec la simulation (autonomie.launch.py) ------
    autonomie = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(dossier_argos, 'launch',
                                                   'autonomie.launch.py')),
        launch_arguments={'carte': carte, 'dossier_cartes': dossier_cartes,
                          'simulation': 'false',
                          'lidar_x': str(LIDAR_X), 'lidar_cap': str(LIDAR_CAP)}.items())

    return LaunchDescription(arguments + [
        roues, tete, lidar, position_lidar, camera, regard, autonomie,
    ])
