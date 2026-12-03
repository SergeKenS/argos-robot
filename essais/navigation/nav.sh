#!/bin/bash
# Lance ou arrête robot.launch.py (start | stop | etat).
cd ~/Documents/Projet/argos_ws; source /opt/ros/jazzy/setup.bash; source ~/pilotes_ws/install/setup.bash
J=~/argos_claude/nav; mkdir -p $J   # journaux (hors dépôt)
case "$1" in
start)
  colcon build --symlink-install --packages-select argos_base argos_mission argos_web > $J/build.log 2>&1; tail -1 $J/build.log
  source install/setup.bash
  nohup ros2 launch argos_mission robot.launch.py carte:=${2:-maison} > $J/robot.log 2>&1 < /dev/null &
  ;;
stop)
  for m in "ros2 launch argos_mission robot.launc[h]"; do pids=$(pgrep -f "$m"); [ -n "$pids" ] && kill -INT $pids; done
  sleep 6
  for m in "component_container_isolate[d]" "argos_mission/repartiteu[r]" "lib/argos_base/pont_moteur[s]" "lib/argos_base/camer[a]" "lib/argos_base/tourell[e]" "slam_toolbo[x]" "sllidar_nod[e]" "static_transform_publishe[r]" "rosbridge_websocke[t]" "http.server 808[0]" "serveur_page.py 808[0]" "ros2 launc[h]"; do
    pids=$(pgrep -f "$m"); [ -n "$pids" ] && kill -9 $pids
  done
  sleep 1; pgrep -af "component_container|repartiteu[r]|pont_moteur[s]|sllidar_nod[e]|rosbridg[e]" | cut -c1-80 || echo "tout arrêté"
  ;;
esac
