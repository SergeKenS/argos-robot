# Argos : robot de service autonome

[![Vérification](https://github.com/SergeKenS/argos-robot/actions/workflows/verifier.yml/badge.svg)](https://github.com/SergeKenS/argos-robot/actions/workflows/verifier.yml)

Argos se déplace seul dans un bâtiment de type hôpital. On l'appelle depuis une
page web : il se rend au point demandé, en évitant les obstacles. Il sait aussi
patrouiller, cartographier un lieu, se laisser piloter à distance et suivre une
personne.

Construit avec ROS 2 Jazzy, Nav2 et SLAM Toolbox, sur un Raspberry Pi 5, avec un
LiDAR 2D et une caméra sur une tête mobile. Validé sur le vrai robot, sur le campus
de l'UQAM (décembre 2026).

![Argos, vue de trois quarts : LiDAR, Raspberry Pi 5, ESP32 et tête caméra](docs/medias/argos.jpg)

## Fonctions

Un seul rôle est actif à la fois. Tout se commande depuis la page web, sur PC ou
téléphone.

| Fonction | Ce que fait le robot | Preuve |
|---|---|---|
| **Service** | Va au point appelé (ex. `chambre_101`) et y attend ; un bouton le renvoie à la base. | 21 trajets réussis sur 21 sur le vrai robot (essais [1](essais/recettes/navigation_2026-12-03_1829.md) et [2](essais/recettes/navigation_2026-12-03_1833.md)) |
| **Patrouille** | Fait la boucle entre des points choisis, jusqu'à un ordre contraire. | Validée sur le vrai robot ([essais/navigation](essais/navigation/README.md)) |
| **Cartographie** | Dresse la carte d'un lieu inconnu pendant qu'on le conduit, puis l'enregistre. | Cartes réelles faites par le robot ([essais/lidar](essais/lidar/README.md)) |
| **Pilotage à distance** | Conduite depuis la page, avec l'image de la caméra. Deux façons : libre, ou avec arrêt automatique devant les obstacles vus par le LiDAR. | Validé sur le vrai robot ([essais/appli](essais/appli/README.md), arrêt LiDAR : [JOURNAL.md](docs/JOURNAL.md), section 6.5) |
| **Suivi d'une personne** | On choisit la personne sur l'image ; le robot la suit à 1,5 m, sans carte, et ne suit personne d'autre s'il la perd de vue. | Validé sur le campus le 2026-12-22 ([essais/suivi_personne](essais/suivi_personne/README.md)) |

Au repos, après 2 min sans commande, le robot passe en **veille** : navigation en
pause, LiDAR arrêté, environ 3 % du processeur.

## Architecture

Trois niveaux. Chacun fonctionne sans celui du dessus : sans page ouverte, le robot
finit sa mission et reste au repos.

```
3. Supervision : page web (PC ou téléphone)
      donne des objectifs, conduit en Manuel, regarde la carte, le journal et la caméra
            |  commandes, tête                ^  état, journal, position, image
            v                                 |
2. Raspberry Pi 5 : autonomie (ROS 2)
      répartiteur -> rôle actif -> Nav2, SLAM Toolbox, vision
      pilotes : roues, tête, LiDAR, caméra
            |  vitesses des roues, cibles de la tête   ^  odométrie, angle de la tête
            v                                          |
1. Microcontrôleurs : temps réel
      carte moteurs STM32 (roues, encodeurs), ESP32 (servos de la tête)
```

Le répartiteur aiguille les commandes vers des **rôles** (Service, Cartographie,
Manuel, Suivi). Les rôles ne dépendent pas de ROS : ils sont testés seuls, sans
robot. Ajouter une fonction, c'est ajouter un rôle et ses tests. Détails :
[ARCHITECTURE.md](docs/ARCHITECTURE.md).

| Paquet | Contenu |
|---|---|
| [`argos_mission`](src/argos_mission/) | Répartiteur, rôles, lancements, réglages Nav2 |
| [`argos_web`](src/argos_web/) | Page web (rosbridge et serveur HTTP) |
| [`argos_base`](src/argos_base/) | Pilotes du vrai robot : moteurs, tête, caméra |
| [`argos_vision`](src/argos_vision/) | Détection (YOLO26n) et reconnaissance (OSNet) de la personne suivie, avec ncnn |
| [`argos_simulation`](src/argos_simulation/) | Jumeau du robot dans Gazebo, parcours d'essai du suivi |

## Matériel

| Élément | Choix |
|---|---|
| Calcul | Raspberry Pi 5, 8 Go (Ubuntu Server 24.04) |
| Capteur de distance | LiDAR 2D Slamtec RPLIDAR C1 (pilote `sllidar_ros2`) |
| Base roulante | Châssis Yahboom, 2 roues motrices à encodeur et 2 roulettes ; carte moteurs YB-ESF01 (STM32, USB) |
| Tête | Tourelle 2 servos et caméra USB 2 MP, pilotée par un ESP32 |
| Énergie | Batterie 12 V 4 400 mAh, convertisseur 5 V 5 A pour le Pi |

Coût réel : environ 705 $ CA, ESP32 déjà possédé ([Spec_Materiel/Cout.md](Spec_Materiel/Cout.md)).
Estimation de départ : [MATERIEL.md](docs/MATERIEL.md).

## Résultats mesurés

| Mesure | Résultat |
|---|---|
| Trajets vers des points nommés (vrai robot) | 21 réussis sur 21, arrivée entre 2 et 20 cm du but |
| Suivi d'une personne (campus, des gens autour) | Aucune autre personne suivie ; retrouvée après l'avoir perdue de vue |
| Suivi, jumeau en simulation (4 parcours) | 77 à 100 % du temps entre 1 et 2,5 m de la personne, aucun contact |
| Processeur du Pi (4 cœurs) | Repos 16 à 19 %, navigation 29 %, veille 3 % ([mesures](essais/processeur/MESURES.md)) |
| Image de la caméra sur la page | 1280 x 720 à 15 images/s, 0,6 % d'un cœur ; caméra éteinte si personne ne regarde |
| Tests automatiques sans robot | 276 tests, dont 35 sur la page web dans un vrai navigateur, plus le style du code ; tous verts |

## Démarrage rapide

**Voir la page sans ROS ni robot** (Windows, macOS ou Linux, Python 3) : la page
tourne contre le vrai code du robot, avec un corps et une carte simulés.

```
pip install websockets pyyaml pillow numpy pyserial
python src/argos_web/test/robot_factice.py
```
Puis ouvrir http://localhost:8080.

**Simulation complète** (Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, Nav2 ; voir
[INSTALLATION.md](docs/INSTALLATION.md)). Le dépôt est l'espace de travail ROS 2. Le
lancement cherche les cartes dans `~/Documents/Projet/argos_ws/maps` ; ailleurs,
ajouter `dossier_cartes:=$PWD/maps`.

```
git clone https://github.com/SergeKenS/argos-robot.git ~/Documents/Projet/argos_ws
cd ~/Documents/Projet/argos_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
ros2 launch argos_mission argos.launch.py
```
Gazebo s'ouvre sur le jumeau d'Argos dans une petite maison (carte `maison_sim`). La
page répond sur http://localhost:8080 : placer le robot, puis l'appeler.

**Vérifier le code** (tests, style, page web) :

```
pip install pytest flake8 playwright websockets pyyaml pillow numpy pyserial opencv-python
python outils/verifier.py
```
Les tests de la page demandent Chrome ou Edge (sinon `python -m playwright install chromium`).

## Organisation du dépôt

```
src/        paquets ROS 2 (voir plus haut)
maps/       cartes de la simulation et leurs points nommés
essais/     chaque composant essayé seul : mesures, problèmes et solutions
outils/     vérification, déploiement sur le robot, recettes, mesures
deploiement/  démarrage du robot sur le Pi (service systemd)
firmware/   programme de l'ESP32 de la tête
Spec_Materiel/  coûts réels du matériel
```

Documents : [ARCHITECTURE.md](docs/ARCHITECTURE.md) (organisation du code),
[ETAPES.md](docs/ETAPES.md) (feuille de route),
[JOURNAL.md](docs/JOURNAL.md) (journal technique : problèmes, causes, mesures, leçons),
[INSTALLATION.md](docs/INSTALLATION.md) (installer le poste de développement),
[PISTES.md](docs/PISTES.md) (idées pour la suite).

## Limites connues

- La page web n'a pas encore d'authentification : réseau local de confiance seulement.
- Arrêt d'urgence matériel et mesure de l'autonomie de la batterie : à faire.
- Obstacles plus bas que le LiDAR (environ 15 cm du sol) : non vus.

## Licence

Code du dépôt : [MIT](LICENSE). Le détecteur de personnes YOLO, utilisé par
`argos_vision`, est sous licence AGPL-3.0.
