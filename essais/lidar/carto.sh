#!/bin/bash
# Essai de cartographie sur le Pi (provisoire, en attendant le vrai rôle Cartographie) :
# page + moteurs + LiDAR + tête/caméra (banc Manuel) + SLAM Toolbox.
# Usage : essais/lidar/carto.sh start | stop | sauver <nom> | (rien : état)
# Conduite : onglet Manuel de la page ; carte : onglet Service, sur un 2e appareil.
cd ~/Documents/Projet/argos_ws
source /opt/ros/jazzy/setup.bash; source ~/pilotes_ws/install/setup.bash; source install/setup.bash
J=~/argos_claude/carto    # journaux et cartes enregistrées (hors dépôt)
case "$1" in
start)
  mkdir -p $J
  nohup ros2 launch argos_web argos_web.launch.py > $J/web.log 2>&1 &
  nohup ros2 run argos_base pont_moteurs --ros-args --params-file install/argos_base/share/argos_base/config/base.yaml > $J/pont.log 2>&1 &
  nohup ros2 launch sllidar_ros2 sllidar_c1_launch.py serial_port:=/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_2426acec1c5ef01189c75c401045c30f-if00-port0 > $J/lidar.log 2>&1 &
  nohup ros2 run argos_base camera > $J/camera.log 2>&1 &   # rien tant que personne ne regarde
  # LiDAR : flèche vers l'avant = 180° dans ROS, d'où le demi-tour.
  # Position mesurée le 2026-12-01 : centre du LiDAR 2,3 cm derrière l'axe des roues
  # motrices, centré, bas de la partie tournante à 15 cm du sol (faisceau vers 16 cm,
  # sans effet sur une carte 2D).
  nohup ros2 run tf2_ros static_transform_publisher --x -0.023 --y 0 --z 0.16 --yaw 3.14159 --frame-id base_link --child-frame-id laser > $J/tf.log 2>&1 &
  # Rotation limitée à 0,5 rad/s : plus vite, la carte se dédouble (voir README)
  ROTATION_MAX=0.5 nohup python3 essais/appli/banc_manuel.py > $J/banc.log 2>&1 &
  sleep 5
  nohup ros2 launch slam_toolbox online_async_launch.py slam_params_file:=$PWD/essais/lidar/slam_essai.yaml autostart:=true > $J/slam.log 2>&1 &
  ;;
sauver)
  # Carte en cours → $J/<nom>.pgm et .yaml (à copier ensuite dans maps/)
  ros2 run nav2_map_server map_saver_cli -f $J/$2 --ros-args -p save_map_timeout:=10.0 > $J/sauver.log 2>&1
  ls $J/$2.*
  ;;
stop)
  # Arrêt par motif « [x] » : le motif ne se reconnaît pas lui-même
  for m in "slam_toolbo[x]" "banc_manue[l]" "static_transform_publishe[r]" "sllidar_nod[e]" "lib/argos_base/pont_moteur[s]" "lib/argos_base/camer[a]" "rosbridge_websocke[t]" "http.server 808[0]" "ros2 launc[h]"; do
    pids=$(pgrep -f "$m"); [ -n "$pids" ] && kill $pids
  done
  sleep 3
  for m in "slam_toolbo[x]" "banc_manue[l]" "sllidar_nod[e]" "lib/argos_base/pont_moteur[s]" "lib/argos_base/camer[a]" "rosbridge_websocke[t]" "http.server 808[0]"; do
    pids=$(pgrep -f "$m"); [ -n "$pids" ] && kill -9 $pids
  done
  ;;
esac
# État : numéro du processus, vide s'il ne tourne pas
for m in slam_toolbo banc_manue static_transform_publishe sllidar_nod pont_moteur lib/argos_base/camer rosbridge_websocke "http.server 808"; do
  printf '%-28s %s\n' "$m" "$(pgrep -f "${m}[^ ]*" | grep -v $$ | head -1)"
done
