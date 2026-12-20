"""Gazebo + Nav2 sans carte ni placement, pour banc.py --gazebo (PC Ubuntu).

ros2 launch gazebo.launch.py cas:=cartons
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ICI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ICI)
NAV2 = [('nav2_controller', 'controller_server'), ('nav2_planner', 'planner_server'),
        ('nav2_velocity_smoother', 'velocity_smoother'),
        ('nav2_collision_monitor', 'collision_monitor')]


def lancer(context):
    from monde_gazebo import ecrire_monde
    tb3 = get_package_share_directory('nav2_minimal_tb3_sim')
    reglages = [os.path.join(ICI, '../../../src/argos_mission/config/nav2_params.yaml'),
                os.path.join(ICI, 'suivi.yaml'), {'use_sim_time': True}]
    with open(os.path.join(tb3, 'urdf', 'turtlebot3_waffle.urdf')) as f:
        description = f.read()
    return [
        ExecuteProcess(cmd=['gz', 'sim', '-r', '-s',
                            ecrire_monde(LaunchConfiguration('cas').perform(context))]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(tb3, 'launch', 'spawn_tb3.launch.py')),
            launch_arguments={'use_sim_time': 'true', 'x_pose': '0.0', 'y_pose': '0.0'}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'use_sim_time': True, 'robot_description': description}]),
    ] + [Node(package=paquet, executable=nom, parameters=reglages,
              remappings=[] if nom == 'collision_monitor' else [('cmd_vel', 'cmd_vel_nav')])
         for paquet, nom in NAV2] + [
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='gestion',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': [nom for _, nom in NAV2]}])]


def generate_launch_description():
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', '42'),      # jamais le domaine du vrai robot
        DeclareLaunchArgument('cas', default_value='cartons'), OpaqueFunction(function=lancer)])
