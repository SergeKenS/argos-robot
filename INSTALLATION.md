# Réinstaller le PC de développement

Remettre la simulation en marche sur un PC neuf.

Ce qui n'est pas sur GitHub est perdu avec le PC, dont les cartes créées depuis la page
web. Les envoyer régulièrement : `git add maps && git commit && git push`. (Cartes du
vrai robot : hors du dépôt, `~/argos_cartes` sur le Pi, copiées par `outils/deployer.py`.)

## 1. Ubuntu 24.04 LTS

Télécharger « Ubuntu 24.04 LTS Desktop » : https://ubuntu.com/download/desktop
Créer une clé USB d'installation (sous Windows : Rufus, https://rufus.ie), démarrer
dessus, installer.

## 1b. Pilote NVIDIA (PC portable HP, GTX 1650)

Sans lui, Gazebo calcule l'image sur le processeur : simulation à 30-40 % du temps
réel (RTF), le robot roule 2 à 3 fois trop lentement. Avec : RTF 99-100 %.

```
sudo apt install nvidia-driver-580
sudo reboot
```
Secure Boot activé : l'installation demande un mot de passe (chiffres et minuscules,
le clavier peut être en QWERTY au redémarrage). Au redémarrage, écran bleu « MOK » :
Enroll MOK, Continue, Yes, mot de passe, Reboot. Ne pas désactiver le Secure Boot
dans le BIOS (BitLocker de Windows pourrait demander sa clé).

Puis faire tout passer par la carte NVIDIA (sinon Gazebo reste sur la carte Intel) :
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

## 3. Gazebo Harmonic, Nav2, simulation TurtleBot3, clavier

```
sudo apt install ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-minimal-tb3-sim ros-jazzy-key-teleop
```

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
Gazebo et RViz s'ouvrent, la page web répond sur http://localhost:8080.

## 7. Lancer le suivi de l'objet vert sur le robot

Depuis le PC Windows (PowerShell), se connecter au Pi puis lancer l'essai :
```
ssh -i $HOME\.ssh\id_ed25519_argos serge@argos-pi.local
cd ~/Documents/Projet/argos_ws/essais/suivi_corps
python3 tete_corps.py --essai rejoindre --duree 60 --flux --discret
```
Image en direct : http://argos-pi.local:8081

## 8. Lancer le robot complet

Depuis le 2026-12-05, le robot démarre seul à l'allumage (service `argos`, installé
une fois par `bash essais/raspberry/installer_demarrage.sh`) : attendre environ
1 min, ouvrir la page, placer le robot. Redémarrer ou éteindre : menu ⏻ de la page.
Pilote du LiDAR : appliquer `essais/lidar/sllidar_arret.patch` (voir
`essais/lidar/README.md`), sinon la veille ne l'arrête pas.

Lancement à la main (sans le service, ou pour un essai), sur le Pi :
```
cd ~/Documents/Projet/argos_ws
source /opt/ros/jazzy/setup.bash && source ~/pilotes_ws/install/setup.bash && source install/setup.bash
ros2 launch argos_mission robot.launch.py carte:=maison
```
Page : http://192.168.2.78:8080 (l'adresse IP : `argos-pi.local` met 11 s à répondre
sous Windows). Placer le robot (onglet Service) dans les 5 min, sinon « Redémarrer la
navigation ». Les essais de `essais/` qui ouvrent la caméra ou la tête (ex. section 7)
ne tournent pas en même temps.

## Sources

- [ROS 2 Jazzy, installation Ubuntu](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
- [Nav2, démarrage rapide](https://docs.nav2.org/jazzy/getting_started/quickstart/quickstart/)
- [Gazebo avec ROS 2](https://gazebosim.org/docs/latest/ros_installation/)
