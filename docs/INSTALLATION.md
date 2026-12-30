# Installer le poste de développement

Mettre la simulation en marche sur un PC Ubuntu neuf. L'installation du robot
(Raspberry Pi 5) est décrite dans `essais/raspberry/README.md` (résumé en section 8 ci-dessous).

Ce qui n'est pas sur GitHub est perdu avec le PC, dont les cartes créées depuis la page
web. Les envoyer régulièrement : `git add maps && git commit && git push`. (Cartes du
vrai robot : hors du dépôt, `~/argos_cartes` sur le Pi, copiées par `outils/deployer.py`.)

## 1. Ubuntu 24.04 LTS

Télécharger « Ubuntu 24.04 LTS Desktop » : https://ubuntu.com/download/desktop
Créer une clé USB d'installation (sous Windows : Rufus, https://rufus.ie), démarrer
dessus, installer.

## 1b. Pilote NVIDIA (si le PC a une carte NVIDIA)

Sans lui, Gazebo calcule l'image sur le processeur. Mesuré sur un portable : simulation
à 30-40 % du temps réel (RTF), le robot roule 2 à 3 fois trop lentement. Avec : RTF
99-100 %.

```
sudo apt install nvidia-driver-580
sudo reboot
```
(580 : version de l'installation de référence ; `ubuntu-drivers devices` indique celle
recommandée pour la carte.)

Secure Boot activé : l'installation demande un mot de passe (chiffres et minuscules,
le clavier peut être en QWERTY au redémarrage). Au redémarrage, écran bleu « MOK » :
Enroll MOK, Continue, Yes, mot de passe, Reboot. En double amorçage avec Windows, ne
pas désactiver le Secure Boot dans le BIOS (BitLocker pourrait demander sa clé).

PC portable à deux cartes graphiques : tout faire passer par la carte NVIDIA (sinon
Gazebo reste sur la carte Intel) :
```
sudo prime-select nvidia
sudo reboot
```
Vérifier : `nvidia-smi` liste la carte, et les processus `gz` / `ruby` pendant la
simulation.

## 2. ROS 2 Jazzy

```
sudo apt install software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install curl -y
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F'"' '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update && sudo apt upgrade -y
sudo apt install ros-jazzy-desktop ros-dev-tools
```

## 3. Gazebo Harmonic, Nav2, maison simulée, clavier

```
sudo apt install ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-key-teleop
```

Le jumeau d'Argos roule dans une petite maison simulée (section 6) : la maison vient
du paquet `easynav_playground_kobuki_worlds` (dépôt
EasyNavigation/easynav_playgrounds), publié en binaire pour Jazzy :
```
sudo apt install ros-jazzy-easynav-playground-kobuki-worlds
```
(`rosdep install`, section 5, l'installe aussi : il figure dans
`src/argos_simulation/package.xml`.)

## 4. Le projet

```
sudo apt install git
git clone https://github.com/SergeKenS/argos-robot.git ~/Documents/Projet/argos_ws
```

## 5. Dépendances et compilation

```
source /opt/ros/jazzy/setup.bash
sudo rosdep init
rosdep update
cd ~/Documents/Projet/argos_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

## 6. Vérifier

```
ros2 launch argos_mission argos.launch.py rviz:=true
```
Gazebo et RViz s'ouvrent sur le jumeau d'Argos (mêmes mesures et mêmes réglages de
Nav2 que le vrai robot) dans la maison simulée, carte `maison_sim` ; la page web
répond sur http://localhost:8080.

La simulation a son propre domaine ROS (42) : pour lui parler depuis un autre
terminal, `export ROS_DOMAIN_ID=42`. La page web marche sans rien changer.

## 7. Vérifier sans ROS

Tests et style de tous les paquets, sur n'importe quel PC (Windows compris), sans ROS
ni Gazebo. Depuis la racine du dépôt :
```
pip install pytest flake8 playwright websockets pyyaml pillow numpy pyserial opencv-python
python outils/verifier.py
```
Les tests de la page web ouvrent Chrome ou Edge ; sans l'un des deux :
`python -m playwright install chromium`. Sous Ubuntu 24.04, `pip install` hors d'un
environnement virtuel est refusé : créer d'abord `python3 -m venv ~/venv_argos` puis
`source ~/venv_argos/bin/activate`.

## 8. Le robot réel

Installation du Pi (une fois) :
- ROS 2, paquets Nav2 sans interface graphique, démarrage automatique, vision (ncnn
  dans `~/argos_ia`) : `essais/raspberry/README.md` ;
- pilote du LiDAR compilé dans `~/pilotes_ws`, avec le correctif
  `deploiement/sllidar_arret.patch` (sans lui, la veille n'arrête pas le LiDAR) :
  `essais/lidar/README.md`.

Ensuite, le robot démarre seul à l'allumage (service `argos`) : attendre environ
1 min, ouvrir http://argos-pi.local:8080 (ou http://<adresse_du_pi>:8080 :
`argos-pi.local` met 11 s à répondre sous Windows), placer
le robot (onglet Service). Redémarrer ou éteindre : menu ⏻ de la page.

Lancement à la main (sans le service, ou pour un essai), sur le Pi :
```
cd ~/Documents/Projet/argos_ws
source /opt/ros/jazzy/setup.bash && source ~/pilotes_ws/install/setup.bash && source install/setup.bash
ros2 launch argos_mission robot.launch.py carte:=maison
```
Placer le robot dans les 5 min, sinon « Redémarrer la navigation ». Les essais de
`essais/` qui ouvrent la caméra ou la tête ne tournent pas en même temps. Arrêter ou
relancer, sur le Pi : `bash deploiement/nav.sh stop` ou `start` (passe par le
service `argos` s'il est installé).

Depuis le PC, robot allumé et joint à `argos-pi.local` (les trois derniers outils
acceptent `--hote <adresse_du_pi>`) :
```
python outils/deployer.py                      # vérifie, envoie la branche, recompile, relance (carte maison)
python outils/recette_robot.py --tete          # puis --tete --roues, robot dégagé
python outils/essai_navigation.py --tours 2 --note "réglage essayé"        # robot placé, il ROULE
python outils/mesure_processeur.py repos navigation manuel --note "changement essayé"
```
Rapports : `essais/recettes/` (recettes, trajets) et `essais/processeur/MESURES.md`.

## Sources

- [ROS 2 Jazzy, installation Ubuntu](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
- [Nav2, démarrage rapide](https://docs.nav2.org/jazzy/getting_started/quickstart/quickstart/)
- [Gazebo avec ROS 2](https://gazebosim.org/docs/latest/ros_installation/)
- [easynav_playground_kobuki_worlds (index ROS)](https://index.ros.org/p/easynav_playground_kobuki_worlds/)
