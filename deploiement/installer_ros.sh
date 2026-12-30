#!/bin/bash
# Étapes 3 et 4 de l'essai Raspberry Pi : mises à jour, puis ROS 2 Jazzy (sans interface graphique).
# Même méthode que docs/INSTALLATION.md (PC Ubuntu), avec ros-base au lieu de desktop.
set -e
export DEBIAN_FRONTEND=noninteractive
APT="sudo -E apt-get -y -o Dpkg::Options::=--force-confold -o DPkg::Lock::Timeout=600"
echo "### $(date +%T) mises à jour du système"
$APT update
$APT upgrade
echo "### $(date +%T) dépôt ROS 2"
$APT install software-properties-common curl
sudo add-apt-repository -y universe
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F'"' '{print $4}')
echo "ros-apt-source $ROS_APT_SOURCE_VERSION"
curl -sL -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
$APT update
$APT upgrade
echo "### $(date +%T) ROS 2 Jazzy (ros-base + outils)"
$APT install ros-jazzy-ros-base ros-dev-tools
echo "### $(date +%T) rosdep"
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update
grep -q "/opt/ros/jazzy/setup.bash" ~/.bashrc || echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
echo "### $(date +%T) TERMINÉ ; redémarrage nécessaire : $([ -f /var/run/reboot-required ] && echo oui || echo non)"
