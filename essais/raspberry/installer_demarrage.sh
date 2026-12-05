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
sudo systemctl daemon-reload
sudo systemctl enable argos.service
echo "Installé : le robot démarre seul à l'allumage. État : systemctl status argos"
