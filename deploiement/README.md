# Déploiement sur le robot

Ce qui installe et démarre Argos sur le Raspberry Pi 5. Détails et problèmes
résolus : [essais/raspberry/README.md](../essais/raspberry/README.md).

| Fichier | Rôle |
|---|---|
| `installer_ros.sh` | Installe ROS 2 Jazzy (ros-base) sur le Pi, une fois |
| `sllidar_arret.patch` | Correctif du pilote du LiDAR C1 : `/stop_motor` arrête vraiment le moteur (veille) ; voir [essais/lidar/README.md](../essais/lidar/README.md) |
| `installer_demarrage.sh` | Installe le service `argos` (démarrage à l'allumage), une fois : `bash deploiement/installer_demarrage.sh` |
| `argos.service` | Service systemd : lance `lancer_robot.sh`, carte de démarrage `CARTE` |
| `lancer_robot.sh` | Attend le Wi-Fi, charge ROS et les pilotes, lance `robot.launch.py` |
| `nav.sh` | Recompile et relance le robot (`start [carte]`, `stop`), utilisé par `outils/deployer.py` |

Journaux sur le Pi : `~/argos_journaux/nav/` (`robot.log`, `build.log`).
