#!/bin/bash
# Installe le démarrage automatique du robot (une fois, sur le Pi) :
#   bash essais/raspberry/installer_demarrage.sh
# Ensuite : allumer le robot, attendre ~1 min, ouvrir http://argos-pi.local:8080.
# Pour désinstaller : sudo systemctl disable --now argos
set -e
D=$(cd "$(dirname "$0")" && pwd)
chmod +x "$D/lancer_robot.sh"
mkdir -p ~/argos_claude/nav                  # journal du robot
sudo cp "$D/argos.service" /etc/systemd/system/argos.service
# Sans « linger », quand la dernière session SSH de serge se ferme, Ubuntu efface
# sa mémoire partagée (RemoveIPC) : les programmes ROS 2 du robot, qui se parlent
# par là, ne s'entendent plus (répartiteur muet). Mesuré le 2026-12-05.
sudo loginctl enable-linger serge
sudo systemctl daemon-reload
sudo systemctl enable argos.service
echo "Installé : le robot démarre seul à l'allumage. État : systemctl status argos"
