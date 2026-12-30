# Essais : Raspberry Pi 5

Essai hors du projet ROS : installer et comprendre le Raspberry Pi 5 8 Go seul,
avant de le mettre sur le robot.

## Matériel

- Raspberry Pi 5 8 Go, boîtier HighPi Pro 5S, Active Cooler (PiShop.ca)
- Active Cooler : piloté par le système selon la température, arrêté sous 50 °C.
  Sans système (pas de microSD), il ne tourne pas : normal.
- microSD Raspberry Pi 128 Go A2
- Pas d'écran ni de câble micro-HDMI : tout se fait depuis le PC (SSH)
- Alimentation de bureau : chargeur USB-C 5 V 3 A du téléphone

## Plan

1. ✔ Installer Ubuntu Server 24.04 sans lecteur microSD (voir « Installation d'Ubuntu »)
2. ✔ Premier démarrage et connexion SSH depuis le PC
3. ✔ Mises à jour du système
4. ✔ Installer ROS 2 Jazzy (`ros-jazzy-ros-base` + `ros-dev-tools`, rosdep)
5. ✔ Échange ROS 2 entre le PC et le Pi
6. ✔ Brancher le LiDAR C1 sur le Pi, voir /scan dans RViz sur le PC
   (2026-11-28, après l'essai d'alimentation ; voir `essais/lidar/README.md`)

## Installation d'Ubuntu (2026-11-13)

Aucun PC n'avait de lecteur microSD (le PC Ubuntu a une fente SD pleine taille,
mais pas d'adaptateur). Contournement, sans rien acheter :

1. Sur le PC Windows, Ubuntu Server 24.04.5 pour Raspberry Pi
   (`ubuntu-24.04.5-preinstalled-server-arm64+raspi.img.xz`, somme de contrôle
   vérifiée) écrit sur une clé USB SanDisk 32 Go, puis relu pour vérification.
2. Premier démarrage préparé sur la partition `system-boot` de la clé
   (fichiers lus par cloud-init) :
   - `user-data` : nom `argos-pi`, utilisateur `serge`, connexion par clé SSH
     seulement (pas de mot de passe, donc `sudo` sans mot de passe), `avahi-daemon`
     pour joindre le Pi par `argos-pi.local`
   - `network-config` : Wi-Fi de la maison, pays `CA`
3. Le Pi démarre sur la clé (sans microSD), rejoint le Wi-Fi en 70 s.
4. Depuis le Pi, la même image est écrite sur la microSD insérée à chaud, avec les
   mêmes `user-data` et `network-config`.
5. Le Pi éteint, la clé retirée : il démarre sur la microSD. ✔
   La clé USB garde un Ubuntu de secours prêt à démarrer.

Connexion depuis le PC Windows : `ssh -i ~/.ssh/id_ed25519_argos serge@argos-pi.local`

## Mesures

- Premier démarrage : Ubuntu 24.04.5 LTS, noyau 6.8.0-1064-raspi, 7,8 Go de mémoire
  (7,4 Go libres), 54 °C au repos.
- Sur la microSD : partition agrandie seule à 115 Go (108 Go libres), démarrage et
  connexion Wi-Fi en moins de 2 min, 55,6 °C au repos, `usb_max_current_enable=0`.
- Adresse donnée par la box (`<adresse_du_pi>`) : différente pour la clé et pour la
  microSD. Elle peut changer : utiliser `argos-pi.local`.

## ROS 2 sur le Pi (2026-11-13)

Même méthode que `docs/INSTALLATION.md`, mais `ros-jazzy-ros-base` au lieu de `desktop` :
pas d'écran, donc ni RViz ni outils graphiques (RViz tourne sur le PC). Script
`deploiement/installer_ros.sh`, copié et lancé sur le Pi : 6 minutes, puis un redémarrage.
201 paquets ROS, `colcon` et `rosdep` présents, `source /opt/ros/jazzy/setup.bash`
ajouté au `~/.bashrc`.

Vérification : `ros2 topic pub /essai_pi ...` sur le Pi, reçu par
`ros2 topic echo /essai_pi` sur le Pi **et sur le PC Ubuntu** par le Wi-Fi, sans
réglage (ROS_DOMAIN_ID 0 des deux côtés).
Note : `ros2 run demo_nodes_cpp talker` n'existe pas en `ros-base` (paquet de `desktop`).

Même réseau, même ROS_DOMAIN_ID : le Pi et la simulation voient les topics l'un de l'autre.
La simulation tourne donc dans le domaine 42 (`essais/suivi_personne/README.md`, problème 5).

## Paquets pour l'application (2026-11-20)

But : faire tourner sur le Pi le répartiteur et la page web, pour le rôle Manuel,
sans attendre le LiDAR.

Choix : **pas** le paquet complet `ros-jazzy-navigation2`. Il dépend de
`nav2_rviz_plugins`, donc de RViz et de Qt, inutiles sur un Pi sans écran.
`ros-jazzy-nav2-bringup` est pire (722 paquets, Gazebo compris). On installe
seulement ce que le code importe :
```
sudo apt install ros-jazzy-nav2-simple-commander ros-jazzy-rosbridge-server ros-jazzy-nav2-bt-navigator
```
(3 + 9 + 31 paquets, aucun graphique). `nav2_bt_navigator` fournit l'arbre de
comportement lu par `repartiteur.py` et le serveur de navigation de `robot.launch.py`.
Reste de Nav2 pour `robot.launch.py` (23 paquets, aucun graphique) :
```
sudo apt install ros-jazzy-nav2-amcl ros-jazzy-nav2-controller ros-jazzy-nav2-mppi-controller ros-jazzy-nav2-planner ros-jazzy-nav2-navfn-planner ros-jazzy-nav2-smoother ros-jazzy-nav2-behaviors ros-jazzy-nav2-velocity-smoother ros-jazzy-nav2-collision-monitor ros-jazzy-nav2-lifecycle-manager
```
Pour la cartographie (`essais/lidar/`) :
`ros-jazzy-slam-toolbox` (230 paquets, dont Qt pour son module RViz, inutilisé) et
`ros-jazzy-nav2-map-server` (enregistrer la carte). Avant : `sudo apt update`, sinon
certains paquets répondent « 404 Not Found ».

Compilation : `colcon build --symlink-install --packages-select argos_base argos_vision argos_mission argos_web`.
Vérifié : le répartiteur démarre sans Nav2 (état REPOS, points lus) ; la page répond
(ports 8080 et 9090).
Mesure au repos : rosbridge 80 Mo de mémoire, 14 % d'un cœur au démarrage ;
serveur HTTP 18 Mo.

rosbridge (Python) est lent avec de gros messages : la vidéo ne passe **pas** par lui (flux
MJPEG direct du nœud caméra), il ne porte que commandes, état et journal. Remplaçant
compatible avec roslibjs si besoin : RWS (C++, https://github.com/v-kiniv/rws) ;
foxglove_bridge est plus rapide mais ne parle pas le protocole de roslibjs.

Piège : `pkill -f "ros2 launch argos_web"` lancé dans une commande SSH qui contient
ce même texte tue aussi la session SSH. Arrêter par numéro de processus (`kill <pid>`).

## Installation de ncnn (2026-12-20)

Le nœud « regard » (`argos_vision`) a besoin de `ncnn`, absent des paquets Ubuntu. Tout est
hors du dépôt, dans `~/argos_ia` sur les deux machines :
- PC (Python 3.12, environnement `venv`) : `pip install ultralytics ncnn==1.0.20261020
  pnnx==20260526`, puis `yolo export model=yolo26n.pt format=ncnn imgsz=384,640` et
  `imgsz=256,448` (taille utilisée par le robot) ; renommer le dossier produit avant
  l'export suivant, qui l'écraserait (dossiers attendus : `yolo26n_384x640`,
  `yolo26n_256x448`, voir `src/argos_vision/config/regard.yaml`). Garder cette version de
  `pnnx` : la suivante produit des modèles qui plantent (https://github.com/pnnx/pnnx/issues/293).
- Pi : `python3 -m venv --without-pip --system-site-packages ~/argos_ia/venv`, puis le
  paquet `ncnn` (aarch64, Python 3.12) téléchargé par le PC et décompressé dedans. Pas de
  `python3-venv` : il mettrait à jour le Python du système (`essais/suivi_personne/README.md`,
  problème 3). OpenCV, NumPy et rclpy restent ceux du système.
- Modèles (YOLO26n, OSNet) : `~/argos_ia/modeles`, un dossier par modèle. Conversion
  d'OSNet (PyTorch, ONNX, puis `pnnx`) : `essais/suivi_personne/README.md`, étape 5.

`robot.launch.py` lance le nœud avec `~/argos_ia/venv/bin/python` (ce Python voit aussi ROS
et les paquets du système). Si l'un manque, le robot démarre quand même : le regard publie
« panne » et en écrit la cause dans le journal de la page au premier suivi.

## Démarrage automatique (2026-12-05) : installé, validé

But : allumer le robot, attendre environ 1 min, ouvrir http://argos-pi.local:8080.
Plus de ligne de commande. Service systemd `argos.service` ; il lance
`lancer_robot.sh` (ROS, pilotes, puis `robot.launch.py`). Les deux sont dans
`deploiement/`. Installation, une fois :
```
bash deploiement/installer_demarrage.sh
```
Ensuite `nav.sh` et `outils/deployer.py` passent par `systemctl` (sinon systemd
relancerait le robot après leur arrêt). Journal : `~/argos_journaux/nav/robot.log`.
Carte au démarrage : `CARTE` dans `argos.service`. Reste à faire à chaque
allumage : placer le robot depuis la page. Redémarrer ou éteindre : menu ⏻ de la
page (`argos_mission/systeme.py`, `sudo systemd-run` ; sudo sans mot de passe requis).

Problème résolu au premier essai : répartiteur muet après le redémarrage. systemd
déclarait le réseau prêt à 10,8 s, le Wi-Fi n'avait son adresse qu'à 15,4 s ; ROS 2
lancé sans Wi-Fi, ses programmes se perdaient de vue. `lancer_robot.sh` attend
l'adresse (60 s au plus).
Deuxième cause, la vraie : à la fermeture de la dernière session SSH de `serge`,
Ubuntu efface sa mémoire partagée (`RemoveIPC`, /dev/shm vide), par où les nœuds
ROS 2 se parlent. Lancé à la main, une session restait ouverte. Remède :
`loginctl enable-linger serge` (fait par `installer_demarrage.sh`).

## Téléverser le programme de l'ESP32 depuis le Pi (2026-12-05)

L'ESP32 de la tête est branché sur le Pi. Compiler sur le PC (Arduino IDE ;
`essais/tourelle/banc_mesure/flasher.ps1` téléverse sur un ESP32 branché au PC, COM3),
copier `<croquis>.ino.merged.bin` sur le Pi, arrêter le robot (le nœud tourelle tient le
port), puis :
```
sudo apt install esptool      # une fois
esptool --chip esp32 --no-stub --port /dev/ttyUSB1 --baud 115200 write_flash 0x0 suivi_fluide.ino.merged.bin
```
Piège : le paquet Ubuntu d'esptool n'a pas ses « stubs » (FileNotFoundError
`stub_flasher_32.json`) : d'où `--no-stub` (plus lent, environ 1 min). Le port :
puce CH340 1a86:7523 (`ls /dev/serial/by-id/`), il peut changer d'un démarrage à
l'autre.

## État

Étapes 1 à 6 faites ; le Pi est sur le robot, sur batterie. Mise à jour depuis le PC :
`python outils/deployer.py`.

## Problèmes rencontrés

1. **Le Pi ne démarrait pas sur la clé USB.**
   - Symptôme : après 10 minutes, aucun appareil Raspberry Pi sur le réseau.
   - Diagnostic : tous les appareils du réseau essayés en SSH, aucun n'est le Pi ;
     puis lecture du livre blanc Raspberry Pi sur l'alimentation du Pi 5.
   - Cause : sans alimentation 5 A, le Pi 5 désactive le démarrage sur USB.
     Le chargeur du téléphone donne 3 A.
   - Solution : `usb_max_current_enable=1` (section `[pi5]` de `config.txt` sur la
     clé). Pas remis sur la microSD : sans cette ligne, les ports USB restent limités
     à 600 mA, ce qui protège le Pi tant qu'il est alimenté en 3 A.
   - Source : livre blanc « USB Power delivery on Raspberry Pi 5 » (RP-009856).
2. **Le programme du robot redémarrait tout seul** (2026-12-20, pendant un enregistrement).
   - Symptôme : plus d'image, LiDAR muet une trentaine de secondes.
   - Diagnostic : `journalctl -b | grep argos.service` : plusieurs arrêts et démarrages.
   - Cause : les mises à jour automatiques d'Ubuntu (`unattended-upgrades`) relancent les
     services dont une bibliothèque a changé (`needrestart`). Dangereux si le robot roule.
   - Solution : `/etc/needrestart/conf.d/argos.conf`, avec la ligne
     `$nrconf{override_rc}->{qr(^argos)} = 0;`. Les mises à jour de sécurité continuent ;
     le robot les prend au démarrage suivant. À remettre si le Pi est réinstallé.

## À retenir pour le robot

- Alimentation sur le convertisseur du robot : `PSU_MAX_CURRENT=5000`
  (`essais/alimentation/README.md`, problème 1).
- Le même premier démarrage (cloud-init) permet de réinstaller le Pi en 10 minutes,
  sans écran.
