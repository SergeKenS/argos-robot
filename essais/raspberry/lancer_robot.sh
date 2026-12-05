#!/bin/bash
# Lance tout le robot ; appelé par systemd (argos.service) à l'allumage du Pi.
# systemd ne lit pas ~/.bashrc : on charge ici ROS, les pilotes et l'espace de travail.
source /opt/ros/jazzy/setup.bash
source ~/pilotes_ws/install/setup.bash
source ~/Documents/Projet/argos_ws/install/setup.bash
# exec : ros2 launch remplace ce script et reçoit lui-même le signal d'arrêt.
exec ros2 launch argos_mission robot.launch.py carte:="${CARTE:-maison}" < /dev/null
