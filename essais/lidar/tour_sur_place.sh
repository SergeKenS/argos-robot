#!/bin/bash
# Vérifie la position déclarée du LiDAR : tours sur place lents, SLAM relève la position
# du robot. Position juste : le robot reste sur place ; fausse : il décrit un cercle
# dont le rayon est à peu près l'erreur. Il faut 1 m libre autour du robot.
# Usage (sur le Pi) : essais/lidar/tour_sur_place.sh <x> [<x> ...]   (x en m, + = avant)
#   TOURS=3 essais/lidar/tour_sur_place.sh -0.023   : 3 tours (compare aussi les angles)
# Arrêt des nœuds par motif « [x] » : le motif ne se reconnaît pas lui-même.
ICI=$(cd "$(dirname "$0")" && pwd)
cd ~/Documents/Projet/argos_ws
source /opt/ros/jazzy/setup.bash; source ~/pilotes_ws/install/setup.bash; source install/setup.bash
J=~/argos_journaux/tour; mkdir -p $J      # journaux (hors dépôt)
arreter() { # arrête les nœuds donnés par motif, proprement puis de force
  for m in "$@"; do pids=$(pgrep -f "$m"); [ -n "$pids" ] && kill $pids; done
  sleep 3
  for m in "$@"; do pids=$(pgrep -f "$m"); [ -n "$pids" ] && kill -9 $pids; done
  sleep 1
}
nohup ros2 run argos_base pont_moteurs --ros-args --params-file install/argos_base/share/argos_base/config/base.yaml > $J/pont.log 2>&1 &
nohup ros2 launch sllidar_ros2 sllidar_c1_launch.py serial_port:=/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_2426acec1c5ef01189c75c401045c30f-if00-port0 > $J/lidar.log 2>&1 &
sleep 5
for X in "$@"; do
  echo "LiDAR déclaré à x = $X m"
  nohup ros2 run tf2_ros static_transform_publisher --x $X --y 0 --z 0.16 --yaw 3.14159 --frame-id base_link --child-frame-id laser > $J/tf.log 2>&1 &
  # SLAM neuf à chaque essai (l'ancien doit être arrêté, sinon deux SLAM se gênent)
  nohup ros2 launch slam_toolbox online_async_launch.py slam_params_file:=$PWD/src/argos_mission/config/slam_robot.yaml autostart:=true > $J/slam.log 2>&1 &
  sleep 6
  python3 $ICI/tour_sur_place.py ${TOURS:-1}
  arreter "slam_toolbo[x]" "static_transform_publishe[r]"
done
arreter "sllidar_nod[e]" "lib/argos_base/pont_moteur[s]" "ros2 launc[h]"
pgrep -f "slam_toolbo[x]|sllidar_nod[e]|pont_moteur[s]" || echo "tout arrêté"
