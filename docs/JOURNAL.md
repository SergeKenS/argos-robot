# Journal technique

Ce journal garde, pour chaque étape réalisée, ce qui a été fait, les problèmes
rencontrés, leurs causes, les solutions, les mesures et les leçons. La feuille de
route (phases, reste à faire, commandes courantes) est dans [ETAPES.md](ETAPES.md),
l'organisation du code dans [ARCHITECTURE.md](ARCHITECTURE.md). Chaque composant
essayé seul a son propre dossier dans `essais/`, avec ses mesures détaillées.

Rangement : par thème, et dans chaque thème par date. Conventions : ✔ = vérifié
(en simulation ou sur le robot, comme précisé) ; « non vérifié » = écrit et testé
sans robot, mais jamais constaté sur le vrai robot ; « recette » = essai de réception
du vrai robot, chaque maillon vérifié séparément (`outils/recette_robot.py`).

## Table des matières

1. [Repères chronologiques](#1-repères-chronologiques)
2. [Simulation (phase 0)](#2-simulation-phase-0)
3. [Base logicielle (phase 1)](#3-base-logicielle-phase-1)
4. [Essais par composant (phase 2)](#4-essais-par-composant-phase-2)
5. [Robot réel : navigation et exploitation (phase 3)](#5-robot-réel--navigation-et-exploitation-phase-3)
6. [Page web : fonctions](#6-page-web--fonctions)
7. [Processeur, repos et veille](#7-processeur-repos-et-veille)
8. [Tête et suivi d'une personne (phase 4)](#8-tête-et-suivi-dune-personne-phase-4)
9. [Leçons](#9-leçons)

## 1. Repères chronologiques

| Date | Étape |
|---|---|
| 2026-10 | Étapes 1 à 6 en simulation (TurtleBot3) ; page web validée le 2026-10-26 |
| 2026-11-06 | Monde de simulation plus grand (entrepôt) |
| 2026-11-13 | Répartiteur réorganisé en rôles ; choix de la carte moteurs Yahboom YB-ESF01 |
| 2026-11-14 | Tourelle fixée sur le châssis, suivi d'un objet vert |
| 2026-11-20 | Application web découpée par rôle ; rampe et roue libre des moteurs ; répartiteur et page sur le Pi |
| 2026-11-28 | LiDAR RPLIDAR C1 seul sur table |
| 2026-12-01 | Robot monté : première carte réelle, Nav2 sur le vrai robot, tout sur batterie |
| 2026-12-02 | Intégration complète (tête, cartographie), rôle Manuel |
| 2026-12-03 | Commandes avec réponse, santé du robot, contour réel (21 trajets sur 21), mesures du processeur |
| 2026-12-05 | Démarrage automatique, robot coincé, témoin Localisation, repos et veille, menu ⏻ |
| 2026-12-06 | Porte ouverte, lancement commun robot et simulation, cartes hors dépôt, Manuel avec LiDAR |
| 2026-12-19 | Simulation isolée (domaine ROS 42) ; détection de personnes sur le Pi |
| 2026-12-20 | Suivi d'une personne en simulation ; recette du robot VERTE |
| 2026-12-22 | Suivi d'une personne validé sur le campus |
| 2026-12-26 | Simulation : le jumeau d'Argos seul ; TurtleBot3, entrepôt, carte `arene` et banc 2D du suivi retirés ; non-régression 16 sur 16 sur `maison_sim` |

## 2. Simulation (phase 0)

Chaque terminal commence par `source /opt/ros/jazzy/setup.bash`. Installation du
poste : [INSTALLATION.md](INSTALLATION.md).

Les étapes 1 à 6 ont été faites avec le TurtleBot3 et la carte `arene`, retirés du dépôt
le 2026-12-26 (dernière version : commit 19d3b40) : leurs commandes sont gardées comme
trace. La simulation actuelle : `argos.launch.py` (2.7).

Attention : les commandes des étapes 1 à 5 (sans `argos.launch.py`) ne sont pas
isolées du vrai robot (voir 5.9). Taper d'abord `export ROS_DOMAIN_ID=42` dans chaque
terminal, ou éteindre le robot.

### 2.1 Étape 1 : piloter le robot au clavier ✔

Terminal 1, simulation (Gazebo et RViz) :
```
ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False
```
Terminal 2, clavier (flèches, `q` pour quitter) :
```
ros2 run key_teleop key_teleop --ros-args -r key_vel:=cmd_vel -p twist_stamped_enabled:=false
```

### 2.2 Étape 2 : cartographier (SLAM) ✔

```
ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False slam:=True
```
Promener le robot au clavier (étape 1), puis sauvegarder la carte :
```
mkdir -p ~/Documents/Projet/argos_ws/maps
ros2 run nav2_map_server map_saver_cli -f ~/Documents/Projet/argos_ws/maps/arene
```
Résultat : `arene.pgm` (image) et `arene.yaml` (description), dans `maps/`.

### 2.3 Étape 3 : naviguer sur la carte ✔

```
ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False map:=$HOME/Documents/Projet/argos_ws/maps/arene.yaml
```
Dans RViz : **2D Pose Estimate** pour placer le robot, **dans les 60 s** (sinon la
navigation abandonne son démarrage), puis **Nav2 Goal**.
Calcul du trajet : NavFn (Dijkstra) pour le chemin le plus court sur la carte, MPPI
pour la conduite (marche arrière, orientation finale).

### 2.4 Étape 4 : aller à un point nommé ✔ (historique)

Un fichier YAML de points (nom → x, y, theta, relevés avec **Publish Point** de RViz et
`ros2 topic echo /clicked_point`) et un nœud `aller_a` qui envoyait le but à Nav2 par
`BasicNavigator` (nav2_simple_commander). Remplacés par le répartiteur à l'étape 5 ;
code dans l'historique git (dernière version : commit a521872).

Compiler (après chaque `git pull`) :
```
cd ~/Documents/Projet/argos_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```
Première fois seulement, sinon rosdep n'installe rien, en silence :
`sudo rosdep init` puis `rosdep update`.

### 2.5 Étape 5 : répartiteur à 3 modes ✔

- `maps/arene_points.yaml` (retiré le 2026-12-26) : points et ordre de patrouille (un
  fichier par carte).
- `argos_mission/repartiteur.py` : états REPOS (appelé VEILLE jusqu'au 2026-12-05),
  APPEL, PATROUILLE (plus ECHEC). Action Nav2 NavigateToPose (`goToPose`), point par point pour la patrouille.
  Depuis le 2026-11-13, la logique est rangée par rôle (`roles/service.py`).
- Chemin recalculé seulement s'il devenait bloqué ; depuis le 2026-12-06, chaque
  seconde (arbre de comportement par défaut de Nav2, voir 5.6).
- `config/nav2_params.yaml` : copie des paramètres Nav2 ; marge d'obstacle
  `inflation_radius` 0.70 → **0.25** (jamais sous 0.22, rayon du TurtleBot3).

Lancer à la main (trois terminaux) :
```
ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False map:=$HOME/Documents/Projet/argos_ws/maps/arene.yaml params_file:=$HOME/Documents/Projet/argos_ws/src/argos_mission/config/nav2_params.yaml
ros2 run argos_mission repartiteur --ros-args -p fichier_points:=$HOME/Documents/Projet/argos_ws/maps/arene_points.yaml
ros2 topic pub --once /argos/commande std_msgs/String "data: 'appel beta'"
```
Commandes : `appel <point>`, `base`, `patrouille`, `repos`.
Régler la marge en direct :
```
ros2 param set /global_costmap/global_costmap inflation_layer.inflation_radius 0.25
ros2 param set /local_costmap/local_costmap inflation_layer.inflation_radius 0.25
```
Robot qui tourne sur place = manœuvre de secours de Nav2 (compteur « Recoveries »
dans RViz) : le contrôleur n'a pas trouvé comment avancer.

### 2.6 Étape 6 : page web ✔ (2026-10-26)

Paquet `argos_web` : `launch/argos_web.launch.py` démarre rosbridge (port 9090) et le
serveur de la page (port 8080) ; `web/roslib.min.js` est une copie locale de roslib.js
1.4.1 (la page marche sans Internet). La page a été refaite le 2026-12-03 (voir 3.4).

Le répartiteur publie `/argos/points` et accepte aussi : `ajouter <nom>`,
`ajouter <nom> <x> <y> [<theta>]`, `supprimer <nom>`, `definir_patrouille <nom>...`.
Le point **`base`** est le point de retour (bouton « Retour à la base »).
Lancer seule : `ros2 launch argos_web argos_web.launch.py`, puis http://localhost:8080
(téléphone sur le même réseau : `http://<adresse IP du PC>:8080`).

Aucune protection : toute personne sur le réseau peut piloter le robot (reste à
faire, ETAPES.md, phase 1).

### 2.7 Lancement en une commande ✔ (2026-10-26)

`src/argos_mission/launch/argos.launch.py` démarre tout : Gazebo et le robot, Nav2
réduit (sans docking, routes, suivi de points, dans un seul processus), répartiteur,
page web, RViz en option.
```
ros2 launch argos_mission argos.launch.py
```
Arguments : `carte:=maison_sim` (défaut ; fichiers `maps/<carte>.yaml` et
`maps/<carte>_points.yaml`), `rviz:=true`, `gazebo_gui:=false`,
`dossier_cartes:=<dossier>` (défaut : `~/Documents/Projet/argos_ws/maps`).
Depuis le 2026-12-26, toujours le jumeau d'Argos (voir 8.2) dans la petite maison
d'AWS. Avant, les arguments `robot:=turtlebot` (défaut) ou `argos` et `monde:=entrepot`
(défaut) ou `maison` choisissaient le robot et le monde, avec la carte `arene` par défaut.
Depuis le 2026-12-06, la partie commune avec le vrai robot est dans
`autonomie.launch.py` (voir 3.6).

### 2.8 Monde plus grand : entrepôt (2026-11-06)

`tb3_sandbox` était trop petit (une carte ne peut pas dépasser le monde simulé).
Monde ajouté : `src/argos_mission/worlds/warehouse.sdf`, entrepôt d'environ 27 x 45 m
copié de turtlebot4_simulator (Jazzy), plugins LiDAR et IMU ajoutés. Internet requis
au premier lancement (modèles Gazebo Fuel). Le monde se voyait seul avec
`gz sim src/argos_mission/worlds/warehouse.sdf`.
Essayé le 2026-11-06 avec le TurtleBot3 : RTF 99 à 100 % une fois le pilote NVIDIA
installé (INSTALLATION.md), pilotage manuel à 0,5 m/s.
L'entrepôt est resté le monde par défaut jusqu'au 2026-12-26, sans carte versionnée qui
lui corresponde (`arene` venait de l'ancien monde). Retiré ce jour-là avec le TurtleBot3
(dernière version : commit 19d3b40) : la simulation utilise le jumeau d'Argos dans la
petite maison, carte `maison_sim` (versionnée).

### 2.9 Optimisation pour le Raspberry Pi 5

Allègements dans `config/nav2_params.yaml` (lignes marquées « ARGOS ») :
- MPPI : 1000 trajectoires (au lieu de 2000), `model_dt` 0.1 et `time_steps` 28
  (`model_dt` doit être au moins 1/fréquence, sinon le contrôleur refuse de démarrer),
  10 Hz (au lieu de 20 ; ne pas descendre plus bas), visualisation désactivée (la doc
  MPPI la déconseille hors débogage).
- Carte locale : `obstacle_layer` 2D au lieu de `voxel_layer` 3D (LiDAR 2D).
- AMCL : 200 à 1000 particules (au lieu de 500 à 2000).
- Lancement réduit : sans docking_server, route_server, waypoint_follower, tous les
  serveurs dans un seul processus (fait dans `autonomie.launch.py`).

Mesurer sur le Pi : `ros2 topic hz /cmd_vel_nav` (10 Hz tenus), `htop`,
`vcgencmd measure_temp`, `vcgencmd get_throttled` (différent de 0x0 : le Pi ralentit
à cause de la chaleur). Mesures suivies : section 7.

### 2.10 Pistes Nav2 notées (non appliquées)

- **Contrôleur Regulated Pure Pursuit au lieu de MPPI.** Observé : « Optimizer fail
  to compute path » dans les passages étroits, puis manœuvres de secours et nouveau
  chemin. RPP suit le chemin tracé et calcule beaucoup moins (bon pour le Pi), mais
  contourne moins bien un obstacle imprévu. Changement : un bloc de
  `config/nav2_params.yaml`. Seulement si le besoin se confirme.
- **Exploration automatique** (paquets du type `m-explore`, compatibilité Jazzy non
  vérifiée) : reportée, pour garder le débogage simple avant le robot réel.
- **Démarrage automatique de la navigation** au premier placement (navigation lancée
  avec `autostart: false`, puis STARTUP par le répartiteur) : plus de délai de 5 min ni
  de bouton « Redémarrer la navigation » à presser dans ce cas.

## 3. Base logicielle (phase 1)

### 3.1 Réorganisation en rôles (2026-11-13) ✔

Répartiteur découpé en aiguillage et rôles (`roles/`), un seul actif, sans import
ROS dans les rôles (39 tests sans ROS à l'époque). Validé en simulation : 25
vérifications sur 25 par le scénario automatique `essais/architecture/non_regression.py`.
Reste à faire à la main : Ctrl+C pendant un trajet. Détails : ARCHITECTURE.md.

Couvert par le scénario : appel, retour à la base, patrouille (point inaccessible
sauté, tous inaccessibles = échec), suppression d'un point de la patrouille en cours,
destination refusée si le robot n'est pas placé, changement de carte, cartographie
(enregistrer puis abandonner, 6 fois de suite), redémarrage de la navigation
(seulement le cas « tout est déjà actif »).

Deux pannes sorties par cette validation répétée (elles existaient déjà avant) :
1. **Robot sans carte après une cartographie.** Après « enregistrer », plus de réponse ;
   le journal répétait « change map service not available ». SLAM bien arrêté, mais
   le redémarrage de la localisation jamais reçu (il marchait à la main). Cause
   probable : `cycle_de_vie.py` créait un client de service neuf à chaque appel, et
   ROS 2 peut perdre la première demande d'un client tout juste créé (1 fois sur 3).
   Solution : clients créés au démarrage et gardés ; map_server vérifié avant de
   charger une carte, avec un message d'erreur au lieu d'une attente sans fin.
2. **Appel trop tôt qui figeait le répartiteur.** « 'NavigateToPose' action server not
   available, waiting... » en boucle : `goToPose` (BasicNavigator) attend le serveur
   sans limite. Solution : présence vérifiée (5 s au plus), refus sinon. Révélé par une
   simulation précédente mal arrêtée, qui privait la nouvelle de Nav2. Leçon :
   vérifier que tout est arrêté avant de relancer.

Leçon commune : aucune attente sans limite dans le répartiteur ; toute attente d'un
autre nœud a un délai et un message d'erreur.

### 3.2 Lancement sans simulation (2026-12-01) et intégration (2026-12-02) ✔

`robot.launch.py` : pilotes, Nav2 sans nav2_bringup, répartiteur, page.
`config/nav2_robot.yaml` : réglages du vrai robot par-dessus ceux de la simulation
(repères, portée du LiDAR, rotation 0,5 rad/s, taille du robot). Paquets Nav2 sur le
Pi : 23, sans RViz ni Gazebo (`essais/raspberry/README.md`).

Validé sur le vrai robot (2026-12-01), par le répartiteur comme en simulation : aller
à un point (2,9 m en 9 s, 0,5 m/s), retour à la base (avec demi-tour), patrouille de
55 s arrêtée par une commande d'arrêt. Nav2 : environ 50 % d'un cœur. Destinations
choisies avec la carte, le LiDAR superposé à la carte (77 % des points sur les murs :
position juste) et la caméra.

Leçon : réutiliser les réglages calibrés en simulation et ne changer que ce que le
matériel impose. Une première version qui modifiait le contrôleur MPPI (accélérations,
contour) le bridait à 0,08 m/s (`essais/navigation/README.md`, problème 1).

Intégration complète (2026-12-02) : `robot.launch.py` lance aussi la tête (nœud
`tourelle`, relancé si l'ESP32 est débranché) et SLAM Toolbox à l'arrêt
(`config/slam_robot.yaml`). Cartographie depuis le répartiteur vérifiée (tour sur
place, carte enregistrée et chargée, robot placé dessus, carte d'essai supprimée).

Problème : page rechargée sans état. Cause : rosbridge ne transmet pas le dernier
message gardé quand il s'est abonné avant l'éditeur. Solution : la commande
« actualiser » republie état, points, position et carte.

Limite connue : placer le robot dans les 5 min, sinon « Redémarrer la navigation »
(voir 6.4). Essais : `essais/navigation/README.md`.

### 3.3 Rôle Manuel (2026-11-20 à 2026-12-02) ✔

Conduire le corps et la tête depuis la page.
- Application (2026-11-20) : `src/argos_web/web/` découpée (thème, onglets par rôle,
  menu, panneau Manuel pour PC, téléphone couché et debout). Validée sur téléphone
  avec un banc d'essai provisoire (`essais/appli/`, résultats et problèmes résolus
  dans son README), retiré depuis.
- `pont_moteurs` : vitesse maximale 0,70 m/s, rampe d'accélération 0,4 m/s², roue
  libre quand les ordres cessent, freinage sur ordre 0 ou sens opposé.
- `roles/manuel.py` et ses tests (un test par bouton : prendre les commandes, conduite
  et STOP, aligner, STOP pendant aligner, odométrie muette, rendre la main). Nœud
  `tourelle` : la tête est un organe commandable dans tous les modes
  (`/argos/tete/vitesse`, `/argos/tete/viser`), 0,3 % d'un cœur au repos (banc : 5 %).
- Mesuré sur le robot : roue libre en 0,72 s, STOP en 0,40 s, aligner 30° en 1 s, tête
  tournée pendant que Nav2 conduit. Revue de code ciblée : sécurité d'aligner,
  minuteries, ESP32 débranché.
- Page (2026-12-02) : bloc Caméra dans Service (image et tête, jamais les roues, fermé
  par défaut), image de Manuel seulement en mode MANUEL. Arbitre des organes (qui
  tient la tête) : prévu dans ARCHITECTURE.md, non écrit à ce jour.
- Caméra mesurée (2026-12-01, `essais/tourelle/README.md`, « Diffusion de l'image ») :
  un banc de diffusion prenait 11 % d'un cœur même sans spectateur ; le JPEG de la
  caméra transmis tel quel en 1280 x 720 à 15 images/s n'en prend que 0,6 % (Wi-Fi :
  1,2 Mo/s).
- Nœud `camera` (`argos_base`, 2026-12-01) : JPEG tel quel, 1280 x 720, 15 images/s,
  flux MJPEG sur le port 8081, caméra ouverte seulement quand quelqu'un regarde,
  anti-scintillement 60 Hz. Mesuré sur le Pi : 0 % au repos, 0,6 % avec un spectateur.
  Vérifié en revue : spectateur muet détecté en 5 s, caméra libérée avant la fin du
  fil, cadence tenue (tolérance 8 ms).
- Page en 16:9 sur PC, téléphone couché et debout ; onglet caché ou écran verrouillé :
  le robot s'arrête et le flux se coupe. Pour plus tard : se désabonner de `/odom` et
  `/map` onglet caché, image réduite pour le téléphone.
- À savoir : sous Windows, `argos-pi.local` met 11 s à répondre ; ouvrir la page par
  l'adresse IP (`http://<adresse_du_pi>:8080`).

### 3.4 Commandes avec réponse, santé, page refaite, tests (2026-12-03) ✔

Pourquoi : une commande pouvait se perdre sans un mot, et la page ne disait pas si le
robot l'avait reçue. Audit : `essais/refonte_interface/README.md`.
- Chaque commande peut porter un identifiant ; le répartiteur répond sur
  `/argos/reponse` (reçu, puis fait, refusé ou erreur) ; file d'attente ; une commande
  qui attend plus de 10 s n'est plus exécutée (`protocole.py`). La forme texte simple
  (`appel alpha`) reste acceptée, sans réponse liée.
- Santé du robot sur `/argos/sante` (1 fois/s, seulement si une page écoute) :
  répartiteur, navigation, placé, roues, LiDAR, tête. La tête signale son ESP32 sur
  `/argos/tete/etat`.
- Page refaite : chaque commande suit un toast ; barre de témoins dans l'en-tête ;
  dialogues dans la page ; un seul module parle à ROS (`web/noyau/liaison.js`).
- Déplacement refusé : le toast propose le geste qui répare (« Placer le robot » ou
  « Redémarrer la navigation »), d'après la santé du robot.
- Page servie par `serveur_page.py` (le navigateur revérifie chaque fichier : pas de
  mélange ancienne et nouvelle page après une mise à jour).

Vérification sans robot : `python outils/verifier.py` (tests de tous les paquets,
style flake8 de tous les paquets comme `colcon test` depuis le 2026-12-06, page web
dans un vrai navigateur contre `src/argos_web/test/robot_factice.py`).
`outils/deployer.py` la lance d'abord (environ 2 min) et n'envoie rien au robot si
elle est rouge. 277 tests au 2026-12-26, 276 au 2026-12-27.

Présentation du dépôt (2026-12-30, `outils/controle_depot.py`, lancé par `verifier.py`) :
refuse les chemins privés, les valeurs provisoires (courriel fictif), un élément annoncé
mais absent, les tirets longs, et un nombre de tests du README ou d'ARCHITECTURE
différent des tests réels. Même vérification sur GitHub à chaque envoi
(`.github/workflows/verifier.yml`, badge en tête du README).
Le même jour : documents de la racine rangés dans `docs/` (liens mis à jour) ; le
contrôle refuse aussi les liens morts des fichiers `.md`.

Recette du vrai robot : `python outils/recette_robot.py --tete` (puis `--roues`,
robot dégagé), rapport dans `essais/recettes/`. Faite le 2026-12-20 avec la tête :
VERTE (tous les maillons, image de la caméra comprise ; roues non demandées). Le
2026-12-21 : un maillon rouge, Nav2 absent au moment de la recette.

### 3.5 Santé sortie du répartiteur (2026-12-06)

`argos_mission/sante.py` (classe `Sante`, créée par le répartiteur comme les rôles) :
témoins de la page (`/argos/sante`), mesure de localisation, état de Nav2. Elle lit
l'état du répartiteur et n'écrit que le sien. Répartiteur : 978 → 870 lignes.
Règle depuis : le nouveau code va dans un module, un rôle ou une compétence
(`competences/`), plus dans `repartiteur.py`.

### 3.6 Lancement commun robot et simulation (2026-12-06) ✔

`launch/autonomie.launch.py` : localisation, SLAM, Nav2, garde_manuel, répartiteur,
page. `robot.launch.py` (pilotes) et `argos.launch.py` (Gazebo) l'incluent avec
`simulation:=false|true` : un seul endroit à changer, même comportement. Pas
d'inclusion de nav2_bringup (il tire Gazebo et RViz sur le Pi).
Sur le robot : mêmes nœuds et mêmes paramètres qu'avant (comparés), placement et appel
essayés. Simulation relancée le 2026-12-19 : placement et trajet ✔ ; elle n'utilise
plus `localization_launch.py` de nav2_bringup mais les mêmes nœuds que le robot.

## 4. Essais par composant (phase 2)

Un dossier par composant dans `essais/`, avec mesures, problèmes et solutions.

| Essai | Résultat | Critère de réussite |
|---|---|---|
| Tourelle (`essais/tourelle/`) | ✔ Suivi validé sur le Pi et sur batterie (essai 4) ; fixée sur le châssis, objet vert, image en direct le 2026-11-14 | Suivi validé à la main, mesures dans le README ✔ |
| Pi 5 (`essais/raspberry/`) | ✔ Ubuntu Server 24.04, SSH par clé, ROS 2 Jazzy, échange avec le PC ; répartiteur et page compilés et démarrés sur le Pi (2026-11-20, Nav2 partiel sans RViz) | `ros2 topic list` du Pi vu depuis le PC ✔ |
| LiDAR C1 (`essais/lidar/`) | ✔ Seul sur table (2026-11-28) : pilote officiel `sllidar_ros2` (celui d'apt ne gère pas le C1), 10 tours/s, 1 m vu à 2,6 cm près, flèche = 180°. ✔ Monté sur le robot (2026-12-01) : odométrie et LiDAR d'accord à 1 mm sur 38 cm, carte de la maison avec SLAM Toolbox, rotation limitée à 0,5 rad/s sinon la carte se dédouble (problème 3) ; position mesurée (2,3 cm derrière l'axe des roues, 15 cm du sol), confirmée par un tour sur place. Ouvert : SLAM surestime les rotations de 2,3 % | `/scan` affiché dans RViz sur le PC ✔ |
| Moteurs et encodeurs (`essais/moteurs/`) | ✔ Roues en l'air (protocole, vitesse à 3 %, nœud `pont_moteurs`, entraxe, rodage). Au sol : marche avant, rotation sur place (problème 7 : roues parties 0,25 à 0,9 s après l'ordre, essais trop courts ; régulateur de la carte réglé, départ en 0,1 s ; tour complet juste à 2 à 3 %) ; rampe, roue libre et freinage (2026-11-20) ; entraxe 122 mm confirmé (2026-12-01 : 3 tours d'après les encodeurs, robot pile sur un repère au sol) | `cmd_vel` obéi ✔, `/odom` juste à 5 % sur 1 m au sol ✔ |
| Tête et corps (`essais/suivi_corps/`) | ✔ Liaison roues, compensation (objet à 14 px du centre en médiane, corps à 60 °/s), suivi en rotation (objet à 50 à 100 °/s : 34 px, tourelle jamais en butée), rejoindre et suivre à 40 cm (0,50 m/s en avant et en arrière), recherche de l'objet perdu (premier essai : retrouvé en 11,5 s). La répétition prévue de la recherche n'a pas été faite : le travail est passé au suivi d'une personne (section 8) | Le robot cherche, suit et rejoint l'objet vert, de façon fluide |
| Alimentation (`essais/alimentation/`) | ✔ Pi sur batterie, tourelle, moteurs 20 min à fond (Pi jamais sous 5,016 V) ; tout ensemble, LiDAR compris (2026-12-01 : 5,04 V, aucun manque de courant). Reste : câblage définitif, arrêt d'urgence, autonomie (ETAPES.md) | Pi, LiDAR et moteurs sans redémarrage du Pi ✔ ; l'arrêt d'urgence coupe les moteurs (à faire) |

**Décision moteurs (2026-11-13).** La carte du châssis Yahboom, **YB-ESF01 V2.0**,
pilote les moteurs : STM32F103 avec son propre programme, quatre pilotes de moteur
AT8236, quatre entrées d'encodeur, liaison USB-C (CH340) vers le Pi, alimentation 5 à
12 V (13 V au maximum ; batterie 12,6 V chargée : OK). L'ESP32 reste dédié à la
tourelle ; la carte d'extension MSPM0 du kit ne sert pas. Raison : `cmd_vel` et
`/odom` avec le moins de code à écrire (pilotes et programme de la carte déjà faits et
réglés pour ces moteurs). Résultat : nœud `pont_moteurs` (`argos_base`), protocole,
odométrie et temps de réaction mesurés dans `essais/moteurs/README.md`. `MATERIEL.md`
(estimation de départ : ESP32 et linorobot2) reste inchangé, pour comparaison.

Leçon de l'essai tourelle : aucune fonction bloquante dans la boucle d'un
microcontrôleur, et ne pas inonder la carte d'ordres. L'ancienne limite de 25 ordres/s
venait de la bibliothèque ESP32Servo, pas de l'ESP32 ; le croquis
`firmware/tourelle/suivi_fluide/` accepte 500 ordres/s.

## 5. Robot réel : navigation et exploitation (phase 3)

Bilan de l'intégration : pas de description URDF ni d'IMU sur le robot (vérifié le
2026-12-05 : rien en USB, bus I2C du Pi vide ; la carte Yahboom n'en a pas, l'IMU
prévue dans `MATERIEL.md` était sur une carte non achetée). Le contour du robot est
dans `config/nav2_robot.yaml`, le LiDAR est piloté par `sllidar_ros2`, sa position par
une transformation statique de `robot.launch.py`. Problèmes numérotés : voir
`essais/navigation/README.md`.

### 5.1 Navigation : contour réel du robot (2026-12-03) ✔ 21 trajets sur 21

Constat en recette : échecs « au hasard », voie pourtant dégagée. Cause (journaux de
Nav2) : le robot était vu comme un cercle de 21 cm ; près d'un mur, son centre tombait
déjà « en collision », donc aucun trajet possible, et le recul refusé.
Correction (`config/nav2_robot.yaml`) : contour rectangulaire réel (19 cm devant, 8 cm
derrière, 14,5 cm de large, 1 cm de marge), contrôleur qui vérifie ce contour, carte
locale en cases de 2,5 cm. Objectif : passer dans un espace de 20 cm.
```
python outils/essai_navigation.py --tours 2 --note "contour réel"
```
Résultat (2026-12-03, carte maison, 3 tours) : 21 sur 21, écart à l'arrivée 2 à 20 cm
(Nav2 accepte 25 cm). Passage étroit franchi ensuite (constat en essai, largeur non
mesurée). Rapports : `essais/recettes/navigation_*.md`.

### 5.2 Robot coincé : roues bloquées ou qui patinent (2026-12-05)

Obstacle plus bas que le LiDAR : Nav2 ne le voit pas (problèmes 6 et 7).
`pont_moteurs` surveille (`argos_base/blocage.py`) : roues bloquées (ordre donné,
encodeurs immobiles 1,5 s) ou qui patinent (encodeurs qui avancent, LiDAR qui ne voit
rien bouger en 2 s). Alors : moteurs arrêtés, message dans le journal de la page, 3 s
sans avancer dans le sens bloqué (reculer permis). Seuil du patinage choisi d'après
une mesure en roulant (écart de scans d'au moins 24,5 cm, seuil 6 cm). Désactivable :
`surveiller_blocage: false` dans `config/base.yaml`.
Essayé ✔ : robot soulevé pendant un trajet, patinage détecté en 10 s, une seule alerte
par incident ; l'odométrie est ramenée là où le robot est resté. Non vérifié : roues
bloquées à la main.

### 5.3 Carte : obstacles vus par le LiDAR (2026-12-05) ✔

Pendant une session, Nav2 garde en mémoire les obstacles vus par le LiDAR (carte
globale) et les efface quand il revoit la place libre ; la carte enregistrée ne change
pas. La page Service les montre en corail par-dessus la carte (`web/outils/carte.js`),
et le robot en rectangle à sa vraie taille. Demandés seulement tant que la carte est à
l'écran, une fois toutes les 2 s. Coût au repos : 17,6 % du Pi sans, 18,0 % avec ; rien
quand personne ne regarde la carte.

### 5.4 Témoin Localisation (2026-12-05) ✔

Le robot peut se croire ailleurs sans le savoir (problème 8 : AMCL le croyait à 6 m de
sa vraie place). Robot à l'arrêt, toutes les 5 s, si une page regarde : part des
points du LiDAR qui tombent sur les murs de la carte (`localisation.py`). Mesuré : 91 %
bien placé, 33 % placé faux. Orange sous 70 % : replacer le robot.

### 5.5 Placement : obstacles mémorisés effacés (2026-12-05), non vérifié

Après chaque placement, une fois qu'AMCL a pris la position, les obstacles mémorisés
par Nav2 sont effacés : peints quand le robot se croyait ailleurs, ils étaient décalés
et pouvaient fermer des passages (problème 9). Seulement si Nav2 est actif. À vérifier
sur le robot : message « Obstacles mémorisés effacés » dans le journal de la page.

### 5.6 Porte ouverte et carte complétée (2026-12-06)

Porte fermée à la cartographie, ouverte ensuite (problème 11) :
- **Le LiDAR remplace la carte** (`combination_method: 0`, carte globale) et chemin
  recalculé chaque seconde : essayé ✔, le robot passe par la porte de la chambre.
  Limites : verre, objet bas ou marche peuvent effacer un vrai mur ; le robot peut de
  nouveau hésiter entre deux chemins presque égaux.
- Mais dans une pièce absente de la carte, AMCL se perd (robot dans la chambre, vu à
  la cuisine) : il compare le LiDAR aux murs de la carte, et il n'y en a pas.

D'où **Compléter la carte** (écrit, testé sans robot, non vérifié sur le robot) :
bouton de l'onglet Cartographie, commande `completer`. Robot placé ; SLAM Toolbox
repart de sa mémoire de la carte (`<nom>.posegraph` et `.data`, service
`deserialize_map`, depuis la position d'AMCL) ; on promène le robot dans les nouvelles
zones, puis `enregistrer` (sans nom) écrase la carte, l'ancienne étant gardée sous
`<nom>_avant` (choisissable dans Service). Repère inchangé : les points restent. Coût :
seulement pendant la séance (SLAM à la place d'AMCL).
- Toute carte enregistrée depuis le 2026-12-06 garde sa mémoire (`serialize_map`).
  « maison » n'en a pas : la refaire une fois, porte de la chambre ouverte.
- À vérifier : taille des fichiers de mémoire ; carte complétée droite (sinon, revenir
  à `<nom>_avant` et refaire la carte de zéro pour l'agrandir).

### 5.7 Démarrage automatique (2026-12-05) ✔

Allumer le robot suffit : la page répond après environ 1 min. Service systemd
`argos`, installé une fois : `bash deploiement/installer_demarrage.sh` (détails :
`essais/raspberry/README.md`). Validé : Pi redémarré 3 fois, page revenue en 39 à
68 s, commandes et santé reçues après fermeture des sessions SSH, trajets faits.
Deux pièges corrigés : attendre l'adresse Wi-Fi ; activer le « linger » (sinon Ubuntu
efface la mémoire partagée de ROS 2 à la fermeture de la dernière session SSH).

2026-12-26 : fichiers de démarrage rangés dans `deploiement/` (ils étaient dans
`essais/raspberry/`), journaux du Pi dans `~/argos_journaux`, firmware de la tête dans
`firmware/tourelle/`. Migration sur le Pi : service arrêté avant la fusion (l'ancien
chemin du service disparaît), dossier renommé avant tout appel à `nav.sh` (qui crée le
dossier des journaux), service réinstallé. Pi redémarré : service actif et page
servie en moins d'une minute ; recette VERTE (`essais/recettes/2026-12-26_1800.md`).
Lancée moins d'une minute après le démarrage, la recette voit Nav2 « inconnu »
(`essais/recettes/2026-12-26_1759.md`, et sans doute celle du 2026-12-21) : la santé
n'a pas encore reçu l'état de la navigation. Le message de la recette le dit désormais.

### 5.8 Cartes du robot hors du dépôt (2026-12-06) ✔

Le dépôt GitHub est public : la carte de la maison et ses points n'y sont plus
(retirés, l'historique les garde). Sur le Pi, cartes et points vivent dans
`~/argos_cartes` (`robot.launch.py`, argument `dossier_cartes`) ; la première carte
réelle (2026-12-01) y est sous `maison.yaml`. `maps/` du dépôt ne garde que les cartes
de simulation (`maison_sim` ; `arene` aussi jusqu'au 2026-12-26). `outils/deployer.py`
copie `~/argos_cartes` dans `sauvegardes/argos_cartes` du PC (ignoré par git) avant
chaque déploiement. Tests de la page : carte inventée, `src/argos_web/test/cartes/`.

### 5.9 Simulation et vrai robot sur le même réseau (2026-12-19)

Problème : des commandes de la simulation avaient atteint le robot. Solution :
`argos.launch.py` met la simulation dans son propre domaine ROS (42 ; le robot est sur
0). Dans chaque autre terminal qui parle à la simulation : `export ROS_DOMAIN_ID=42`.
La page web n'a besoin de rien.

## 6. Page web : fonctions

### 6.1 Placer le robot, changer de carte ✔

- **Placer le robot sur la carte** (remplace « 2D Pose Estimate » de RViz) : appuyer
  sur sa position, glisser vers où il regarde. Délai : 5 min
  (`initial_transform_timeout`, 60 s par défaut dans Nav2).
- **Charger cette carte** (validé en simulation le 2026-11-13) : liste des cartes du
  dossier de cartes. Le robot s'arrête, la carte et ses points (`<nom>_points.yaml`,
  créé vide s'il n'existe pas) sont chargés (changeMap, puis clearAllCostmaps), puis il
  faut replacer le robot. Commande équivalente : `carte <nom>`. Au lancement suivant,
  c'est la carte de l'argument `carte:=` qui est chargée.

### 6.2 Cartographie depuis la page ✔ (2026-10-26, sur le robot 2026-12-02)

1. **Nouvelle carte** : bouton de l'onglet Cartographie (commande `cartographier`). La
   localisation (map_server et AMCL) est arrêtée, SLAM Toolbox démarré, sans relancer
   (`cycle_de_vie.py` : RESET et STARTUP de lifecycle_manager_localization, transitions
   de slam_toolbox lancé avec autostart false).
2. **Promener le robot** depuis l'onglet : maintenir ▲ ▼ ◀ ▶ (ou les flèches, ou
   W A S D). Vitesses : 0,5 m/s et 0,5 rad/s (au-delà, la carte se dédouble sur le vrai
   robot, voir section 4 ; le Manuel garde 2 rad/s). Publie sur `/cmd_vel_nav`, donc
   passe par le lisseur de vitesse et `collision_monitor` (le robot ralentit puis
   s'arrête devant un obstacle). Bouton relâché ou page figée : arrêt.
3. **Enregistrer** (commande `enregistrer <nom>`) : `<nom>.yaml` et `.pgm` par
   map_saver_cli en sous-processus (`save_map_timeout` 10 s requis), un point `base` au
   point de départ, retour en navigation, robot replacé automatiquement.
   **Abandonner** (commande `abandonner`) : retour à la carte d'avant, replacer le robot.
4. **Compléter la carte actuelle** : voir 5.6, « Porte ouverte et carte complétée ».

Les cartes créées depuis la page restent sur la machine du robot (`~/argos_cartes`
sur le Pi, voir 5.8) ; elles ne sont pas versionnées.

### 6.3 Messages du robot sur la page ✔

Le répartiteur publie ses messages sur `/argos/journal` (point enregistré, commande
refusée, échec de sauvegarde...). Ils s'affichent dans le **Journal** de la page,
préfixés « Robot : » (orange = avertissement, rouge = erreur).

### 6.4 Redémarrer la navigation ✔

Si le robot n'a pas été placé dans les 5 min, Nav2 abandonne son démarrage et refuse
toute destination. Sans rien relancer : placer le robot, puis bouton **Redémarrer la
navigation** (Réglages), ou commande `redemarrer_navigation`. Le répartiteur lit l'état
de chaque serveur (GetState) puis configure et active un par un ceux restés arrêtés,
sans RESET du gestionnaire.

### 6.5 Manuel avec LiDAR (2026-12-06) ✔ validé sur le robot

Comme un capteur à ultrasons : bouton en haut à droite de l'image (Manuel),
**SANS LIDAR** (conduite libre, par défaut) ou **AVEC LIDAR**. Commandes
`manuel lidar` et `manuel libre`, état `MANUEL lidar` ou `MANUEL`.

`garde_manuel` : une instance de collision_monitor (Nav2) à part, avec son propre
gestionnaire, réglée dans `config/garde_manuel.yaml`. Le répartiteur publie sur
`cmd_vel_manuel_lidar`, la garde sort sur `cmd_vel`. Mode « approach » : le contour du
robot est projeté sur sa trajectoire (courbes et rotations comprises), le robot ralentit
et s'arrête avant de toucher. Ni carte ni placement requis. LiDAR muet (plus de 0,5 s) :
robot arrêté. Lancée par `autonomie.launch.py`, donc aussi en simulation (contour du
vrai robot ; non vérifié en simulation).
Validé sur le robot : plus fiable qu'un premier essai écrit à la main (`freinage.py`,
cône de ±30°, retiré). Limite : objets bas et verre ne sont pas vus. Sur le Pi :
`ros2 lifecycle get /garde_manuel` doit donner `active`.

### 6.6 Point choisi sur la carte avec sa direction (2026-12-06) ✔ essayé sur le robot

Avant : un point créé d'un clic avait `theta: 0`, le robot se tournait vers la droite de
la carte à chaque arrivée. Maintenant, même geste que le placement (et que « 2D Goal
Pose » de RViz) : appuyer à l'endroit, glisser vers où le robot regardera, relâcher ;
commande `ajouter <nom> <x> <y> <theta>`. Sans glissé : theta 0, la page le signale. Sur
téléphone, glisser sur la carte de Service ne fait plus défiler la page. Les points
existants gardent leur theta : les recréer pour le corriger.

### 6.7 Menu ⏻ : veille, redémarrer, éteindre (2026-12-05) ✔

Bouton ⏻ de l'en-tête (téléphone : dans le menu ☰) : **Veille** (arrête la tâche,
devient **Réveiller** en veille), **Redémarrer** (tout le programme du robot, environ
1 min, puis replacer) et **Éteindre** (le Pi ; attendre 10 s puis couper la batterie),
avec confirmation. `systeme.py` : ordre donné par `sudo systemd-run` 2 s plus tard (la
réponse arrive à la page) ; refusé hors du service `argos`. « Redémarrer la
navigation » (Réglages) reste : il ne relance que Nav2 et garde la position.
Essayé sur le robot : Redémarrer ✔, Éteindre ✔.

## 7. Processeur, repos et veille

### 7.1 Mesures du processeur (2026-12-03)

Chaque optimisation est mesurée avant et après, dans 4 situations fixes (repos,
navigation, Manuel avec caméra, veille) : `essais/processeur/MESURES.md`.
```
python outils/mesure_processeur.py repos navigation manuel --note "changement essayé"
```
État de départ : 19 % du Pi au repos, 29 % en navigation, 21 % en Manuel. Plus gros
postes : Nav2 (35 à 48 % d'un cœur), répartiteur (12 %, 42 % en navigation).
Puissance : en attendant le capteur de courant (INA226), le Pi mesure la sienne :
`essais/alimentation/puissance_pi.sh` (3,1 W au repos, 2,3 W en veille).
Affiché aussi dans l'en-tête de la page, en petit : « CPU 19 % · 57 °C » (santé du
robot, `argos_mission/processeur.py`) ; orange dès 80 °C ou 90 %. Caché sur téléphone
(détail au toucher).

### 7.2 Repos et veille (2026-12-05) ✔ essayée sur le robot

État **REPOS** : robot arrêté, prêt (ex-« VEILLE »). **VEILLE** = économie de
batterie : après 2 min au REPOS sans commande (ou commande « veille »), navigation en
pause (PAUSE de `lifecycle_manager_navigation` puis, depuis le 2026-12-20, de
`lifecycle_manager_conduite`) et LiDAR arrêté. AMCL garde la position. Une page ouverte
ne réveille pas (« actualiser » ne compte pas) ; toute autre commande réveille le robot
(environ 6 s) puis s'exécute.

Problème : le pilote du LiDAR ne s'arrêtait pas vraiment sur `/stop_motor`. Solution :
correctif `deploiement/sllidar_arret.patch` (voir `essais/lidar/README.md`).

Mesuré sur le robot : endormir en 1,6 s, réveil en 5,9 s (LiDAR qui redémarre).
Processeur : 16,2 % au repos, 9,6 % en veille avec le LiDAR encore actif, 5,9 % LiDAR
arrêté, puis **2,4 %** avec, en veille, la boucle des roues à 2 Hz (`pont_moteurs` lit
`/argos/etat`) et celle du répartiteur espacée, enfin 3,1 % avec les servos relâchés
(état actuel, `essais/processeur/MESURES.md`).
En veille aussi : servos de la tête relâchés (ordre « R,1 » ajouté au croquis
`firmware/tourelle/suivi_fluide/`, téléversé depuis le Pi avec `esptool --no-stub`).
Non vérifié : tête libre à la main. Carte moteurs silencieuse : essayée puis retirée,
gain quasi nul.
Page : en veille, l'image de la caméra est coupée ; elle revient seule au réveil
(caméra et Wi-Fi consomment tant qu'on regarde).
Veille automatique après 2 min ✔ (vue en simulation et sur le robot, 2026-12-19).

## 8. Tête et suivi d'une personne (phase 4)

### 8.1 Pistes de départ (2026-11-10) et ce qui a été retenu

Idées notées avant les essais : webcam USB et modèle déjà entraîné sur COCO, version
« nano », image réduite, quantification et moteur ARM (NCNN ou TFLite), nœud de vision
démarré seulement quand il sert ; image en direct par `web_video_server` ; suivi d'une
couleur choisie sur la page (plages HSV mesurées sous l'éclairage réel, la couleur à
l'écran n'étant pas celle que voit la caméra), puis d'une personne.

Retenu à l'arrivée :
- Détection des personnes par **YOLO26n** et reconnaissance de la bonne personne par
  **OSNet** (x0,25), tous deux avec le moteur NCNN sur le Pi (`argos_vision`).
- Image en direct par le nœud `camera` (`argos_base`), flux MJPEG sur le port 8081,
  sans réencodage (pas de `web_video_server`).
- Suivi de couleur abandonné au profit du suivi d'une personne.
- Tourelle : croquis et protocole texte de l'essai 4 (`suivi_fluide.ino`), gardés
  (micro-ROS seulement s'il apporte quelque chose).
- Périmètre : reconnaissance de visages écartée ; détection de chute, plus tard.
- Toujours : déplacement par Nav2, jamais de vitesses envoyées directement aux moteurs
  par la vision.

### 8.2 Suivi d'une personne (2026-12-19 à 2026-12-22) ✔ validé sur le campus

Compétence qui marche n'importe où, sans carte ni placement ; revenir à la base reste
le rôle Service. Plan en 9 étapes et détails : `essais/suivi_personne/README.md`.
- Distance par le LiDAR ✔ ; détection sur le Pi ✔ (10 images/s, 256 x 448).
- Suivi avec contournement des obstacles ✔ en simulation (2026-12-20 : Nav2 sans carte,
  environ 1,4 m derrière la personne).
- Deux vraies personnes enregistrées, caméra et LiDAR, en 8 scènes ✔ (2026-12-20). Ne
  pas les confondre ✔ sur ces enregistrements (OSNet, 5 ms par personne sur le Pi ; une
  seule paire de personnes essayée).
- Nœud « regard » (la tête garde la personne au centre), essayé sur Argos avec une
  personne : 2,1° d'écart roues immobiles, retrouvée 2 fois sur 2 après s'être cachée ;
  2,2° corps qui pivote jusqu'à 76 °/s.
- Étape 7, la compétence « suivre » : 7a (Nav2 conduit et planifie sans carte ni
  placement) ✔ en simulation (Service revérifié 18 sur 18) et sur Argos (appel, base,
  veille, réveil ; 2,81 cœurs sur 4 en roulant avec la détection). 7b ✔ : nœud
  `regard` du paquet `argos_vision`, sur Argos, tête seule : 1,3° d'écart médian.
  7c ✔ en simulation non placée : rôle Suivi (commande « suivre »), 1,2 m derrière la
  personne, arrêt seul si la personne est perdue ou si le regard se tait. 7d ✔ : onglet
  « Suivi » de la page (« Suis-moi », STOP) ; en simulation, STOP en roulant : arrêté en
  0,4 s. 7e ✔ en simulation : la personne se choisit sur l'image de la page (cadres
  numérotés, « C'est moi », « Changer de personne ») ; le robot ne roule pas avant.
- Étape 8, sur Argos. 8a (2026-12-21) : premier suivi ; corrigés : tête levée pendant
  le choix, recul (ou pas de côté) quand la personne s'approche, 0,7 m/s pendant le
  suivi (0,5 ailleurs). 8b : distance gardée 1,5 m, tête jusqu'à 45°, preuve de
  reconnaissance mesurée. 8c : pendant le choix, la tête cadre le haut du corps comme
  pendant le suivi. 8d : la personne perdue n'était jamais reprise ; le regard publie
  les ressemblances `bonne` et `autre` pour en trouver la cause. 8e : reprise lente
  après un tour (ressemblance qui chute, pénombre) ; veto sur une image contredite,
  caméra à cadence fixe.
- **Suivi validé (2026-12-22, campus)** : lieu dégagé et bien éclairé, des gens
  autour ; le robot n'a suivi personne d'autre, même après avoir perdu de vue la
  personne suivie, et l'a retrouvée ; cartographie et Service validés le même jour. On
  n'y revient que si le terrain montre une limite (piste connue : reprise lente dans la
  pénombre).
- Corrigé au passage : l'angle de la tête arrivait 4 fois par seconde au lieu de 20
  (`liaison_tourelle.py`).

Jumeau en simulation (paquet `argos_simulation`) :
```
ros2 launch argos_mission argos.launch.py
# dans un autre terminal :
export ROS_DOMAIN_ID=42
ros2 run argos_simulation essai <parcours>
```

### 8.3 Image de la caméra sur la page ✔

Flux du nœud `camera` affiché par `src/argos_web/web/outils/flux.js`, ouvert seulement
tant que quelqu'un regarde : onglets Manuel, Service (bloc Caméra) et Suivi.

## 9. Leçons

- Réutiliser les réglages calibrés en simulation ; ne changer que ce que le matériel
  impose (MPPI bridé à 0,08 m/s par des accélérations modifiées).
- La simulation ne montre pas tout : rotation limitée à 0,5 rad/s par le LiDAR réel,
  obstacles décalés quand la position est fausse, roues qui patinent.
- Un robot vu comme un cercle trop grand ne trouve plus de trajet près des murs :
  décrire son contour réel.
- Mesurer avant et après chaque optimisation, dans des situations fixes.
- Ne calculer que si quelqu'un regarde (caméra, carte des obstacles, santé) : le robot
  est sur batterie.
- Aucune fonction bloquante dans la boucle d'un microcontrôleur ; ne pas inonder une
  carte d'ordres ; vérifier d'où vient une limite (25 ordres/s : bibliothèque, pas
  ESP32).
- Un script qui publie dès son démarrage parle avant d'être connecté : attendre un
  abonné ; rosbridge ne renvoie pas le dernier message gardé : prévoir « actualiser ».
- Isoler la simulation du vrai robot (domaine ROS) quand les deux partagent un réseau.
- Un service systemd doit attendre le réseau, et le « linger » est requis pour ROS 2
  hors session.
