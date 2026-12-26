#!/bin/bash
# Lance tout le robot ; appelé par systemd (argos.service) à l'allumage du Pi.

# Attendre une adresse sur le réseau (Wi-Fi) : systemd déclare le réseau prêt
# avant (mesuré : 10,8 s contre 15,4 s pour l'adresse Wi-Fi). Lancé trop tôt, ROS 2
# démarre sans le Wi-Fi et ses programmes se perdent de vue (répartiteur muet).
# Au plus 60 s : sans Wi-Fi, le robot démarre quand même (tout reste sur le Pi).
for i in $(seq 1 60); do
  ip -4 -o addr show scope global | grep -q inet && break
  sleep 1
done
echo "Adresse réseau : $(ip -4 -o addr show scope global | awk '{print $2, $4}') (attendu ${i} s)"

# systemd ne lit pas ~/.bashrc : on charge ici ROS, les pilotes et l'espace de travail.
source /opt/ros/jazzy/setup.bash
source ~/pilotes_ws/install/setup.bash
source ~/Documents/Projet/argos_ws/install/setup.bash
# exec : ros2 launch remplace ce script et reçoit lui-même le signal d'arrêt.
exec ros2 launch argos_mission robot.launch.py carte:="${CARTE:-maison}" < /dev/null
