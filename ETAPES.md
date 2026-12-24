# Feuille de route

Mise à jour le 2026-12-06. Principe : un composant, un essai, une mesure. Peu de
fonctions nouvelles avant que le robot réel roule. Architecture : `ARCHITECTURE.md`.

| Phase | Contenu | État |
|---|---|---|
| 0. Simulation | Étapes 1 à 6 plus bas : clavier, SLAM, Nav2, points, répartiteur, page web | Fait |
| 1. Base logicielle | Répartiteur en rôles (ex-fonctionnalités), tests automatiques, application web, rôle Manuel | Validé en simulation (2026-11-13) ; application (2026-11-20) ; lancement réel et rôle Manuel ✔ (2026-12-02) ; reste 3 (protéger la page) |
| 2. Essais par composant | Tourelle, Pi 5, LiDAR, moteurs, alimentation | Tourelle, Pi, moteurs ✔ ; LiDAR seul ✔ (2026-11-28) ; robot monté, première carte réelle ✔ (2026-12-01, `maps/maison.yaml`) |
| 3. Robot réel | Assemblage, pilotes, refaire les étapes 1 à 6 sur le vrai robot | Intégré (2026-12-02) : aller, retour, patrouille, Manuel, cartographie. Écart trouvé ensuite : tête muette en Manuel, d'où la refonte de l'interface (2026-12-03, testée sans robot, **recette du robot à faire**) ; reste : essais longs, autonomie de la batterie (capteur INA226 à acheter) |
| 4. Tête | Tourelle sur le robot, nœud « regard », rôle Suivi | À venir |
| 5. Supervision | Claude comme superviseur, rôle Observation | À venir |

## Phase 1 : base logicielle

1. **Valider la réorganisation en simulation** ✔ (2026-11-13) : 25 vérifications sur
   25, scénario automatique `essais/architecture/non_regression.py`. Reste à faire à
   la main : Ctrl+C pendant un trajet. Branche `revue-architecture`, fusionnée
   dans `main` (supprimée le 2026-12-06).
2. ✔ **Lancement sans simulation** (2026-12-01) : `robot.launch.py` (pilotes, Nav2
   sans nav2_bringup, répartiteur, page) et `config/nav2_robot.yaml` (réglages du
   vrai robot par-dessus ceux de la simulation : repères, portée du LiDAR,
   rotation 0,5 rad/s, robot de 21 cm de rayon : 19 cm devant l'axe, 8 derrière,
   14,5 de large).
   Paquets Nav2 sur le Pi : 23, sans RViz ni Gazebo (`essais/raspberry/README.md`).
   Validé sur le vrai robot (2026-12-01), par le répartiteur comme en simulation :
   aller à un point (2,9 m en 9 s, 0,5 m/s), retour à la base (avec demi-tour),
   patrouille de 55 s arrêtée par « veille ». Nav2 : environ 50 % d'un cœur.
   Leçon : réutiliser les réglages calibrés en simulation et ne changer que ce que
   le matériel impose. Une première version qui modifiait le contrôleur MPPI
   (accélérations, contour) le bridait à 0,08 m/s.
   Destinations choisies avec la carte, le LiDAR superposé à la carte (77 % des
   points sur les murs : position juste) et la caméra.
   ✔ Intégration complète (2026-12-02) : `robot.launch.py` lance aussi la tête
   (nœud `tourelle`, relancé si l'ESP32 est débranché) et SLAM Toolbox à l'arrêt
   (`config/slam_robot.yaml`) ; cartographie depuis le répartiteur vérifiée (tour
   sur place, carte enregistrée et chargée, robot placé dessus, carte d'essai
   supprimée). Page rechargée : la commande « actualiser » republie état, points,
   position et carte (rosbridge ne transmet pas le dernier message gardé quand il
   s'est abonné avant l'éditeur). Essais : `essais/navigation/README.md`.
   Reste : placer le robot dans les 5 min (sinon redémarrer la navigation) ;
   smoother_server inutilisé (à retirer aussi de cycle_de_vie.py) ; écarts de style
   anciens (aller_a.py, cycle_de_vie.py, argos.launch.py) dans test_flake8.
3. **Protéger la page** (mot de passe, rosbridge limité au réseau local) : avant
   tout usage hors de la maison, et avant d'ouvrir un accès au superviseur.
4. ✔ **Rôle Manuel** (conduire le corps et la tête depuis la page), 2026-12-02.
   - ✔ Application (2026-11-20) : `src/argos_web/web/` découpée (thème, onglets par
     rôle, menu, panneau Manuel pour PC, téléphone couché et debout). Validée par
     l'utilisateur sur son téléphone, avec un banc d'essai provisoire
     (`essais/appli/`, résultats et problèmes résolus dans son README).
   - ✔ `pont_moteurs` : vitesse maximale 0,70 m/s, rampe d'accélération (0,4 m/s²),
     roue libre quand les ordres cessent, freinage sur ordre 0 ou sens opposé.
   - ✔ `roles/manuel.py` et ses tests (un test par bouton : prendre les commandes,
     conduite et STOP, aligner, STOP pendant aligner, odométrie muette, rendre la
     main) ; nœud `tourelle` : la tête est un organe commandable dans tous les modes
     (`/argos/tete/vitesse`, `/argos/tete/viser`), 0,3 % d'un cœur au repos (banc :
     5 %). Sur le robot : roue libre 0,72 s, STOP 0,40 s, aligner 30° en 1 s, tête
     tournée pendant que Nav2 conduit. Banc d'essai retiré. Relu par des agents de
     contrôle (sécurité d'aligner, minuteries, ESP32 débranché).
   - ✔ Page (agent, 2026-12-02) : bloc Caméra dans Service (image et tête, jamais les
     roues, fermé par défaut), image de Manuel seulement en mode MANUEL, textes
     plus clairs. Arbitre des organes (`organes.py`) : quand Suivi prendra la tête.
   - ✔ Caméra mesurée (2026-12-01, `essais/tourelle/README.md`, « Diffusion de
     l'image ») : le banc prend 11 % d'un cœur même sans spectateur ; le JPEG de la
     caméra transmis tel quel en 1280 x 720 à 15 images/s n'en prend que 0,6 %
     (Wi-Fi : 1,2 Mo/s).
   - ✔ Nœud `camera` (`argos_base`, 2026-12-01) : JPEG de la caméra tel quel,
     1280 x 720, 15 images/s, caméra ouverte seulement quand quelqu'un regarde,
     anti-scintillement 60 Hz. Vérifié sur le Pi : 0 % au repos, 0,6 % avec un
     spectateur. Relu par un agent de contrôle : spectateur muet détecté en 5 s,
     caméra libérée avant la fin du fil, cadence tenue (tolérance 8 ms).
   - ✔ Banc sans caméra (il utilise le nœud) ; page en 16:9 sur PC, téléphone couché
     et debout ; onglet caché ou écran verrouillé : le robot s'arrête et le flux
     se coupe. Pour plus tard (relecture) : se désabonner de /odom et /map onglet
     caché, image réduite pour le téléphone.
   - À savoir : sous Windows, `argos-pi.local` met 11 s à répondre ; ouvrir la page
     par l'adresse IP (http://192.168.2.78:8080). Pour la phase 3 : aligner le
     lisseur de vitesse de Nav2 (2,5 m/s², réglage TurtleBot) sur la rampe du robot.
     Le rôle Cartographie aura ses propres limites : rotation 0,5 rad/s au plus
     (mesuré le 2026-12-01, `essais/lidar/` problème 3), le Manuel garde 2 rad/s.

## Phase 2 : essais par composant (dossier `essais/`)

| Essai | Reste à faire | Réussi quand |
|---|---|---|
| Tourelle (`essais/tourelle/`) | ✔ Suivi validé sur le Pi et sur batterie (essai 4) ; fixée sur le châssis, objet vert, image en direct (`--flux`) le 2026-11-14 | Suivi validé à la main, mesures dans le README ✔ |
| Pi 5 (`essais/raspberry/`) | ✔ Ubuntu Server 24.04, SSH par clé, ROS 2 Jazzy, échange avec le PC ; ✔ répartiteur et page web compilés et démarrés sur le Pi (2026-11-20, Nav2 partiel sans RViz) | `ros2 topic list` du Pi vu depuis le PC ✔ |
| LiDAR C1 (`essais/lidar/`) | ✔ Seul sur table (2026-11-28) : pilote officiel `sllidar_ros2` (celui d'apt ne gère pas le C1), 10 tours/s, 1 m vu à 2,6 cm près, flèche = 180° ; ✔ monté sur le robot (2026-12-01) : odométrie et LiDAR d'accord à 1 mm sur 38 cm, carte de la maison avec SLAM Toolbox, rotation limitée à 0,5 rad/s sinon la carte se dédouble ; position mesurée (2,3 cm derrière l'axe des roues, 15 cm du sol) et confirmée par un tour sur place ; reste : comprendre pourquoi SLAM surestime les rotations de 2,3 % | `/scan` affiché dans RViz sur le PC ✔ |
| Moteurs et encodeurs (`essais/moteurs/`) | Roues en l'air ✔ (protocole, vitesse à 3 %, nœud `pont_moteurs`, entraxe, rodage) ; au sol : marche avant ✔, rotation sur place ✔ (problème 7 : les roues partaient 0,25 à 0,9 s après l'ordre, essais trop courts ; régulateur de la carte réglé, départ en 0,1 s ; tour complet juste à 2 à 3 %) ; rampe, roue libre et freinage ✔ (2026-11-20, `essais/appli/`) ; entraxe 122 mm confirmé (2026-12-01 : 3 tours d'après les encodeurs, robot pile sur un repère au sol) | Robot sur cales : `cmd_vel` obéi ✔, `/odom` juste à 5 % sur 1 m (au sol) |
| Tête et corps (`essais/suivi_corps/`) | Liaison roues ✔, compensation ✔ (objet à 14 px du centre en médiane, corps à 60 °/s), suivi en rotation ✔ (objet à 50-100 °/s : 34 px, tourelle jamais en butée), rejoindre et suivre à 40 cm ✔ (0,50 m/s en avant et en arrière), recherche de l'objet perdu ✔ premier essai (retrouvé en 11,5 s) ; reste : répéter la recherche 10 fois | Le robot cherche, suit et rejoint l'objet vert, de façon fluide |
| Alimentation (`essais/alimentation/`) | Pi sur batterie ✔, tourelle ✔, moteurs 20 min à fond ✔ (Pi jamais sous 5,016 V) ; tout ensemble, LiDAR compris ✔ (2026-12-01, 5,04 V, aucun manque de courant) ; reste : câblage définitif (fusible, interrupteur, Wago), arrêt d'urgence, autonomie | Pi + LiDAR + moteurs sans redémarrage du Pi ; l'arrêt d'urgence coupe les moteurs |

**Décision moteurs (prise le 2026-11-13).** La carte du châssis Yahboom,
**YB-ESF01 V2.0**, pilote les moteurs : STM32F103 avec son propre programme, quatre
pilotes de moteur AT8236, quatre entrées d'encodeur, liaison USB-C (CH340) vers le Pi,
alimentation 5 à 12 V (13 V au maximum ; batterie 12,6 V chargée : OK). Un nœud ROS 2
sur le Pi traduira `cmd_vel` en vitesses de roues et les encodeurs en `/odom`. L'ESP32
reste dédié à la tourelle. La carte d'extension MSPM0 du kit ne sert pas.
Raison : `cmd_vel` et `/odom` avec le moins de code à nous (pilotes et programme de
la carte déjà faits et réglés pour ces moteurs). À vérifier dans `essais/moteurs/` :
le protocole exact (non trouvé dans la doc officielle), la précision de l'odométrie,
le temps de réaction. `MATERIEL.md` (estimation de départ, ESP32 + linorobot2) n'est
pas modifié.
Leçon de l'essai tourelle, toujours valable : aucune fonction bloquante dans la
boucle d'un microcontrôleur, et ne pas inonder la carte d'ordres.

## Phase 3 : robot réel

1. Assemblage, description du robot (URDF : roues, LiDAR, dimensions réelles),
   rayon du robot dans `nav2_params.yaml` (aujourd'hui celui du TurtleBot3).
2. Pilotes : base roulante, `rplidar_ros`, IMU.
3. Refaire les étapes 1 à 6 sur le vrai robot, dans l'ordre : clavier, SLAM, Nav2,
   répartiteur, page web. Mesures sur le Pi : `ros2 topic hz /cmd_vel_nav`
   (10 Hz tenus), `htop`, `vcgencmd measure_temp`.
4. Réussi = les livrables du `README.md`, dans une vraie pièce.

## Phase 4 : tête (tourelle et Suivi)

1. Nœud « regard » sur le Pi : reprend `essais/tourelle/suivi_fluide.py` (vision,
   direction de la cible). La tourelle garde son croquis `suivi_fluide.ino` et son
   protocole texte, qui marche : micro-ROS seulement s'il apporte quelque chose.
2. Rôle Suivi (`roles/suivi.py`) : détails dans « Pistes notées ».
   Suivre une personne : compétence qui marche n'importe où, sans carte ni placement
   (`essais/suivi_personne/README.md`, plan en 9 étapes). Distance par le LiDAR ✔,
   détection sur le Pi ✔ (10 images/s), suivi avec contournement des obstacles ✔ (en
   simulation seulement, 2026-12-20 : Nav2 sans carte, environ 1,4 m derrière la personne).
   Deux vraies personnes enregistrées, caméra et LiDAR, en 8 scènes ✔ (2026-12-20).
   Ne pas les confondre ✔ sur ces enregistrements (OSNet, 5 ms par personne sur le Pi ;
   une seule paire de personnes essayée). Nœud « regard » ✔ (la tête garde
   la personne au centre) : essayé sur Argos avec une personne, roues immobiles : 2,1°
   d'écart, retrouvée 2 fois sur 2 après s'être cachée ; 2,2° corps qui pivote jusqu'à 76 °/s.
   Encore un programme d'essai (`essais/`), pas un nœud du robot. En cours : étape 7,
   la compétence « suivre » ; 7a (Nav2 conduit et planifie sans carte ni placement) ✔ en
   simulation (Service revérifié 18 sur 18) et sur Argos (appel, base, veille, réveil ;
   2,81 cœurs sur 4 en roulant avec la détection). 7b ✔ : nœud « regard »
   (paquet `argos_vision`) essayé sur Argos, tête seule : 1,3° d'écart médian. 7c ✔ en
   simulation non placée : rôle Suivi (commande « suivre »), 1,2 m derrière la personne,
   s'arrête seul s'il perd la personne ou si le regard se tait. 7d ✔ : onglet « Suivi » de la page
   (« Suis-moi », STOP) ; en simulation, STOP en roulant : arrêté en 0,4 s. 7e ✔ en simulation :
   la personne se choisit sur l'image de la page (cadres numérotés, « C'est moi »,
   « Changer de personne ») ; le robot ne roule pas avant. 8a (2026-12-21) : premier suivi
   sur Argos ; corrigés : tête levée pendant le choix, recul (ou pas de côté) quand la
   personne s'approche, 0,7 m/s pendant le suivi (0,5 ailleurs). 8b : distance gardée 1,5 m,
   tête jusqu'à 45°, preuve de reconnaissance mesurée. 8c : pendant le choix, la tête cadre
   le haut du corps comme pendant le suivi. 8d : la personne perdue n'est jamais reprise ;
   le regard publie les ressemblances `bonne` et `autre` pour en trouver la cause. 8e :
   reprise lente après un tour (ressemblance qui chute, pénombre) ; veto sur une image
   contredite, caméra à cadence fixe. **Suivi validé (2026-12-22, campus)** : lieu dégagé et
   bien éclairé, des gens autour ; il n'a suivi personne d'autre, même après m'avoir perdu
   de vue, et m'a retrouvé ; cartographie et Service aussi. On n'y revient que si le
   terrain montre une limite (piste connue : reprise lente dans la pénombre). Jumeau
   en simulation (paquet `argos_simulation`, `argos.launch.py robot:=argos monde:=maison
   carte:=maison_sim`, puis `ros2 run argos_simulation essai <parcours>`). Détails :
   `essais/suivi_personne/README.md`.
   Corrigé au passage : l'angle de la tête arrivait
   4 fois par seconde au lieu de 20 (`liaison_tourelle.py`).
3. Image à la demande sur la page (une photo, pas forcément un flux).

## Phase 5 : supervision

Le robot reste autonome ; le superviseur est un utilisateur de plus.

1. Accès : SSH vers le Pi, page protégée.
2. Tâches de Claude, par séances : surveiller une patrouille (journal, une photo de
   temps en temps), identifier un objet inconnu, régler et mesurer, développer.
3. Ce qui revient souvent devient un rôle (ex. Observation) et n'a plus
   besoin de lui.

Idées pour après (cas d'usage, interprète de texte, évolution de l'architecture) :
`PISTES.md`. Rien n'y est décidé.

Limite connue : il décide en secondes, pas en millisecondes. Jamais de pilotage
direct des moteurs par le superviseur : il donne des objectifs, Nav2 conduit.

# Étapes réalisées

Chaque terminal commence par :
```
source /opt/ros/jazzy/setup.bash
```

## Installation (une seule fois)

Voir `INSTALLATION.md` : PC neuf ou réinstallé (Ubuntu, ROS 2, Gazebo, projet).

## Étape 1 : Piloter le robot au clavier ✔

Terminal 1, simulation (Gazebo + RViz) :
```
ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False
```
Terminal 2, clavier (flèches, `q` pour quitter) :
```
ros2 run key_teleop key_teleop --ros-args -r key_vel:=cmd_vel -p twist_stamped_enabled:=false
```

## Étape 2 : Cartographier (SLAM) ✔

Terminal 1 :
```
ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False slam:=True
```
Terminal 2 : le clavier, comme à l'étape 1. Faire le tour de l'arène.

Terminal 3, sauvegarder la carte :
```
mkdir -p ~/Documents/Projet/argos_ws/maps
ros2 run nav2_map_server map_saver_cli -f ~/Documents/Projet/argos_ws/maps/arene
```
Résultat : `arene.pgm` (image) + `arene.yaml` (description).

## Étape 3 : Naviguer sur la carte ✔

```
ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False map:=$HOME/Documents/Projet/argos_ws/maps/arene.yaml
```
Dans RViz :
1. **2D Pose Estimate** → placer le robot. **À faire dans les 60 s**, sinon la
   navigation abandonne (relancer).
2. **Nav2 Goal** → cliquer-glisser la destination.

Ce qui calcule le trajet :
- **NavFn** (Dijkstra) : le chemin le plus court sur la carte.
- **MPPI** : la conduite (marche arrière, orientation finale).

## Étape 4 : Aller à un point nommé ✔

Paquet `argos_mission` (dans `src/`) :
- `config/points.yaml` : nom → x, y, theta (relevés avec RViz → **Publish Point**
  + `ros2 topic echo /clicked_point`)
- `argos_mission/aller_a.py` (OBSOLÈTE depuis le répartiteur) : lit le YAML, envoie le goal à Nav2 via
  `BasicNavigator` (nav2_simple_commander)

Compiler (après chaque `git pull`) :
```
cd ~/Documents/Projet/argos_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```
Lancer (simulation de l'étape 3 démarrée, 2D Pose Estimate fait) :
```
ros2 run argos_mission aller_a alpha
```

## Étape 5 : Répartiteur à 3 modes ✔

- `maps/arene_points.yaml` : points + ordre de patrouille (un fichier par carte)
- `argos_mission/repartiteur.py` : états REPOS (appelé VEILLE jusqu'au 2026-12-05) /
  APPEL / PATROUILLE (+ ECHEC).
  Recalculait le chemin seulement s'il devenait bloqué ; depuis le 2026-12-06,
  chaque seconde (voir essais/navigation/README.md, problème 11). Depuis le 2026-11-13, la logique
  est rangée par rôle (`roles/service.py`), voir `ARCHITECTURE.md`.
- `config/nav2_params.yaml` : copie des paramètres Nav2, marge d'obstacle
  `inflation_radius` 0.70 → **0.25** (jamais sous 0.22, le rayon du robot)

Terminal 1, simulation avec nos paramètres :
```
ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False map:=$HOME/Documents/Projet/argos_ws/maps/arene.yaml params_file:=$HOME/Documents/Projet/argos_ws/src/argos_mission/config/nav2_params.yaml
```
Terminal 2, répartiteur :
```
ros2 run argos_mission repartiteur --ros-args -p fichier_points:=$HOME/Documents/Projet/argos_ws/maps/arene_points.yaml
```
Terminal 3, commandes (`appel <point>`, `patrouille`, `repos`) :
```
ros2 topic pub --once /argos/commande std_msgs/String "data: 'appel beta'"
```

Régler la marge en direct (sans relancer) :
```
ros2 param set /global_costmap/global_costmap inflation_layer.inflation_radius 0.25
ros2 param set /local_costmap/local_costmap inflation_layer.inflation_radius 0.25
```
Robot qui tourne sur place = manœuvre de secours de Nav2 (compteur « Recoveries »
dans RViz) : le contrôleur n'a pas trouvé comment avancer.

## Optimisation pour le Raspberry Pi 5 (en cours)

Allègements dans `config/nav2_params.yaml` (lignes marquées « ARGOS ») :
- MPPI : 1000 trajectoires (au lieu de 2000), model_dt 0.1 + time_steps 28
  (model_dt doit être >= 1/fréquence, sinon le contrôleur refuse de démarrer), 10 Hz (au lieu de 20 ; ne pas
  descendre plus bas), visualisation désactivée (la doc MPPI la déconseille hors débogage)
- Carte locale : `obstacle_layer` 2D au lieu de `voxel_layer` 3D (lidar 2D)
- AMCL : 200 à 1000 particules (au lieu de 500 à 2000)

À venir : fichier de lancement réduit (sans docking, routes, suivi de points).

Mesurer sur le Pi : `ros2 topic hz /cmd_vel_nav`, `htop`, `vcgencmd measure_temp`,
`vcgencmd get_throttled` (≠ 0x0 = le Pi ralentit à cause de la chaleur).

### Pistes notées (non appliquées)

- **Contrôleur Regulated Pure Pursuit au lieu de MPPI.** Observé : « Optimizer fail
  to compute path » dans les passages étroits → manœuvres de secours → nouveau chemin.
  RPP suit le chemin tracé, calcule beaucoup moins (bon pour le Pi), mais contourne
  moins bien un obstacle imprévu. Changement : un bloc dans `config/nav2_params.yaml`.
  À appliquer seulement si le besoin se confirme.
- **Exploration automatique** : le robot cartographie seul les zones inconnues
  (paquets du type `m-explore`, compatibilité Jazzy non vérifiée). Reportée : ajouter
  des fonctions seulement quand le robot réel marche, pour garder le débogage simple.
- **Démarrage automatique de la navigation** au premier placement du robot
  (navigation lancée avec `autostart: false`, puis STARTUP par le répartiteur) : plus
  de délai de 5 min ni de bouton « Redémarrer la navigation » à presser dans ce cas.
- **Vision : webcam USB** (~30-50 $, pilote ROS 2 `v4l2_camera`) + modèle d'IA déjà
  entraîné sur COCO (~80 objets : pomme, personne, tasse...). Quelques images/s sur le
  processeur du Pi (non mesuré). Suivi d'objet lent possible : direction donnée par la
  caméra, distance par le LiDAR. Plus rapide plus tard : accélérateur (Hailo, OAK-D).
  Optimisations retenues (à mesurer une par une sur le Pi, avec `htop`) : modèle
  « nano », image réduite (ex. 320 × 320), quantification INT8 + moteur ARM (NCNN ou
  TFLite), détection espacée + traceur OpenCV entre deux, suivi de couleur si suffisant.
  Nœud de vision démarré seulement quand on en a besoin (futur mode SUIVI).
  Périmètre décidé : reconnaître des objets, suivre un objet ou une personne (tourelle
  2 axes, servos pilotés par l'ESP32 ou l'Arduino, alimentés par un 5 V séparé), image
  en direct sur la page web (`web_video_server`, port 8080 par défaut : à changer, déjà
  pris par la page). Écarté : reconnaissance de visages. Plus tard : détection de chute.
  Mode SUIVI, précisé le 2026-11-10 après l'essai `essais/tourelle/` : la couleur à
  suivre se choisit dans une palette de carreaux sur la page, envoyée par son nom
  (commande « suivre rouge »). Chaque nom correspond à une plage HSV rangée dans un
  YAML, mesurée sur de vrais objets sous l'éclairage du bâtiment (la couleur à l'écran
  n'est pas celle que voit la caméra). Peu de couleurs bien séparées (ex. rouge, vert,
  bleu, jaune) ; éviter orange, rose, marron, proches de la peau. Déplacement par Nav2, comme pour une personne
  (`essais/suivi_personne/`), jamais de vitesses envoyées directement aux moteurs. Tourelle : garder le croquis et le protocole texte de l'essai 4
  (`suivi_fluide.ino`), qui acceptent 500 ordres/s. L'ancienne limite de 25 ordres/s
  venait de la bibliothèque ESP32Servo, pas de l'ESP32 (voir `essais/tourelle/README.md`). Vérifier qu'il
  reste 2 broches libres pour les servos sur la carte du robot. Ordre : couleur, puis
  personne (modèle COCO), visage seulement si la décision change.

## Étape 6 : Page web ✔

Paquet `argos_web` (dans `src/`) :
- `web/index.html` : la page (carte, mode, points, réglages, journal)
- `web/roslib.min.js` : bibliothèque roslib.js 1.4.1 (copie locale, marche sans Internet)
- `launch/argos_web.launch.py` : démarre rosbridge (port 9090) + serveur HTTP (port 8080)

Le répartiteur publie aussi `/argos/points` et accepte : `base`, `ajouter <nom>`,
`ajouter <nom> <x> <y> [<theta>]`, `supprimer <nom>`, `definir_patrouille <nom>...`.
Point **`base`** = point de retour (bouton « Retour à la base »).

Première fois seulement (sinon rosdep n'installe rien, en silence) :
```
sudo rosdep init
rosdep update
```
Installer et compiler (après chaque `git pull`) :
```
cd ~/Documents/Projet/argos_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```
Lancer : simulation (terminal 1) + répartiteur (terminal 2) comme à l'étape 5, puis
terminal 3 :
```
ros2 launch argos_web argos_web.launch.py
```
Ouvrir **http://localhost:8080** (depuis un téléphone sur le même réseau :
`http://<adresse IP du PC>:8080`).

⚠ Aucune protection : toute personne sur le réseau peut piloter le robot. À traiter
avant un usage réel.

## Lancement en une commande ✔

`src/argos_mission/launch/argos.launch.py` démarre tout : simulation, Nav2 réduit
(sans docking, routes, suivi de points, dans un seul processus), répartiteur, page web (RViz en option).
```
ros2 launch argos_mission argos.launch.py
```
Options : `carte:=arene` (fichiers `maps/<carte>.yaml` et `maps/<carte>_points.yaml`),
`rviz:=true` (RViz, outil de développement), `gazebo_gui:=false`.

⚠ **Simulation et vrai robot sur le même réseau** (2026-12-19) : des commandes de la
simulation avaient atteint le robot. Elle a maintenant son propre domaine ROS (42, le
robot est sur 0). Dans chaque autre terminal qui lui parle (`ros2 topic`, scripts) :
```
export ROS_DOMAIN_ID=42
```
La page web n'a besoin de rien. Les commandes des étapes 1 à 5, sans `argos.launch.py`,
ne sont PAS isolées : taper cette ligne d'abord dans chaque terminal, ou éteindre le robot.
Placer le robot depuis la page web (bouton **Placer le robot sur la carte** : appuyer
sur sa position, glisser vers où il regarde). Délai : 5 min (`initial_transform_timeout`, 60 s par défaut dans Nav2).

## Page web : placer le robot ✔, changer de carte ✔

- **Placer le robot sur la carte** : remplace « 2D Pose Estimate » de RViz.
- **Charger cette carte** : liste des `maps/<nom>.yaml`. Le robot s'arrête, la carte
  et ses points (`maps/<nom>_points.yaml`, créé vide s'il n'existe pas) sont chargés,
  puis il faut replacer le robot. Commande équivalente : `carte <nom>`.
  Au prochain lancement, c'est la carte `carte:=` (par défaut `arene`) qui est chargée.

## Cartographie depuis la page web

1. **Pilotage manuel** ✔ : carte « Pilotage manuel » de la page, maintenir
   ▲ ▼ ◀ ▶ (ou les flèches du clavier). Seulement au repos. Vitesses : 0,5 m/s et
   0,8 rad/s. Publie sur `/cmd_vel_nav`, donc passe par `collision_monitor` (le robot
   ralentit puis s'arrête devant un obstacle). Bouton relâché ou page figée : arrêt.
2. **Nouvelle carte** ✔ : bouton « Nouvelle carte » (commande `cartographier`).
   La localisation (map_server + AMCL) est arrêtée, SLAM Toolbox démarré, sans relancer.
   Promener le robot avec le pilotage manuel, la carte se dessine sur la page.
3. **Enregistrer** (commande `enregistrer <nom>`) : `maps/<nom>.yaml` + `.pgm`, un point
   `base` au point de départ, retour en navigation, robot replacé automatiquement.
   **Abandonner** (commande `abandonner`) : retour à la carte d'avant, replacer le robot.
4. **Compléter la carte actuelle** (2026-12-06, écrit, à essayer) : voir plus bas.

Note : les cartes créées depuis la page n'existent que sur la machine du robot tant
qu'on ne les a pas envoyées sur GitHub (`git add maps && git commit && git push`).

## Messages du robot sur la page ✔

Le répartiteur publie ses messages sur `/argos/journal` (point enregistré, commande
refusée, échec de sauvegarde...). Ils s'affichent dans le **Journal** de la page,
préfixés « Robot : » (orange = avertissement, rouge = erreur).

## Redémarrer la navigation ✔

Si le robot n'a pas été placé dans les 5 min, Nav2 abandonne son démarrage et refuse
toute destination. Sans rien relancer : placer le robot, puis bouton **Redémarrer la
navigation** (Réglages), ou commande `redemarrer_navigation`. Le répartiteur configure
puis active un par un les serveurs de navigation restés arrêtés.

## Commandes avec réponse, santé, page refaite, tests (2026-12-03) : recette à faire

Pourquoi : une commande pouvait se perdre sans un mot, et la page ne disait pas
si le robot l'avait reçue. Audit et plan : `essais/refonte_interface/`.
- Chaque commande porte un identifiant ; le répartiteur répond sur `/argos/reponse`
  (reçu, puis fait / refusé / erreur) ; file d'attente, plus de commande perdue.
- Santé du robot sur `/argos/sante` (1 fois/s, seulement si une page écoute) :
  répartiteur, navigation, placé, roues, LiDAR, tête. La tête signale son ESP32
  sur `/argos/tete/etat`.
- Page refaite : chaque commande suit un toast ; barre de témoins dans l'en-tête ;
  dialogues dans la page ; un seul module parle à ROS (`web/noyau/liaison.js`).
- Déplacement refusé : le toast propose le geste qui répare (« Placer le robot » ou
  « Redémarrer la navigation »), d'après la santé du robot.
- Page servie par `serveur_page.py` (le navigateur revérifie chaque fichier : pas
  de mélange ancienne / nouvelle page après une mise à jour).

Vérifier sans robot (Windows ou Ubuntu, depuis la racine du dépôt) :
```
python -m pip install pytest flake8 playwright websockets pyyaml pillow
python outils/verifier.py
```
Depuis le 2026-12-06 : style vérifié sur tous les paquets (lancements, tests, page,
outils), comme `colcon test` ; `outils/deployer.py` lance cette vérification
d'abord (environ 2 min) et n'envoie rien au robot si elle est rouge.
Montrer la page sans robot : `python src/argos_web/test/robot_factice.py`, puis
http://localhost:8080.

Recette du vrai robot (depuis le PC, robot démarré) :
```
python outils/recette_robot.py --tete            # puis --roues, robot dégagé
```
Rapport écrit dans `essais/recettes/`.

## Navigation : contour réel du robot (2026-12-03) : 21 / 21 trajets réussis

Constat en recette : échecs « au hasard », voie pourtant dégagée. Cause (journaux
de Nav2) : le robot était vu comme un cercle de 21 cm ; près d'un mur, son centre
tombait déjà « en collision », donc aucun trajet possible, et le recul refusé.
Correction (`config/nav2_robot.yaml`) : contour rectangulaire réel (19 cm devant,
8 cm derrière, 14,5 cm de large, 1 cm de marge), contrôleur qui vérifie ce contour,
carte locale en cases de 2,5 cm. Objectif : passer dans un espace de 20 cm.

Essai de trajets en série (robot démarré, placé, espace dégagé) :
```
python outils/essai_navigation.py --tours 2 --note "contour réel"
```
Rapport : `essais/recettes/navigation_<date>_<heure>.md`.
Résultat (2026-12-03, carte maison, 3 tours) : 21 / 21, écart à l'arrivée 2 à 20 cm
(Nav2 accepte 25 cm). Passage étroit franchi ensuite (constat de l'utilisateur,
largeur non mesurée).

## Mesures du processeur (2026-12-03)

Chaque optimisation est mesurée avant et après, dans 4 situations fixes (repos,
navigation, Manuel avec caméra, veille) : `essais/processeur/MESURES.md`.
```
python outils/mesure_processeur.py repos navigation manuel --note "changement essayé"
```
État de départ : 19 % du Pi au repos, 29 % en navigation, 21 % en Manuel.
Plus gros postes : Nav2 (35 à 48 % d'un cœur), répartiteur (12 %, 42 % en navigation).
Batterie : même principe dès que le capteur de courant (INA226) sera là. En
attendant, le Pi mesure sa propre puissance : `essais/alimentation/puissance_pi.sh`
(3,1 W au repos, 2,3 W en veille).
Affichés aussi dans l'en-tête de la page, en petit : « CPU 19 % · 57 °C » (santé du
robot, `argos_mission/processeur.py`) ; orange dès 80 °C ou 90 %. Caché sur téléphone
(détail au toucher).

## Démarrage automatique (2026-12-05) : installé, validé par redémarrage réel

Allumer le robot suffit : la page répond après environ 1 min. Service systemd,
installé une fois : `bash essais/raspberry/installer_demarrage.sh` (détails :
`essais/raspberry/README.md`). Validé : Pi redémarré 3 fois, page revenue en 39 à
68 s, commandes et santé reçues après fermeture des sessions SSH, trajets faits.
Deux pièges corrigés : attendre l'adresse Wi-Fi ; « linger » (sinon Ubuntu efface la
mémoire partagée de ROS 2 à la fermeture de la dernière session SSH).

## Robot coincé : roues bloquées ou qui patinent (2026-12-05) : en service

Obstacle plus bas que le LiDAR : Nav2 ne le voit pas (problèmes 6 et 7 de
`essais/navigation/README.md`). `pont_moteurs` surveille (`argos_base/blocage.py`) :
roues bloquées (ordre donné, encodeurs immobiles 1,5 s) ou qui patinent (encodeurs
qui avancent, LiDAR qui ne voit rien bouger en 2 s). Alors : moteurs arrêtés,
message dans le journal de la page, 3 s sans avancer dans le sens bloqué (reculer
permis). Seuil du patinage mesuré en roulant (écart de scans d'au moins 24,5 cm,
seuil 6 cm). Désactivable : `surveiller_blocage: false` dans `config/base.yaml`.
Essayé : robot soulevé pendant un trajet, patinage détecté en 10 s, une seule alerte
par incident ; l'odométrie est ramenée là où le robot est resté. À essayer : le
bloquer à la main.

## Carte : obstacles vus par le LiDAR (2026-12-05) : en service, coût négligeable

Pendant une session, Nav2 garde en mémoire les obstacles vus par le LiDAR (carte
globale) et les efface quand il revoit la place libre ; la carte enregistrée ne
change pas (redémarrage = carte d'origine). La page Service les montre maintenant
en corail par-dessus la carte (`outils/carte.js`), et le robot en rectangle à sa
vraie taille. Demandés au robot seulement tant que la carte est à l'écran, une fois
toutes les 2 s. Coût mesuré au repos : 17,6 % du Pi sans, 18,0 % avec
(`essais/processeur/MESURES.md`) ; rien quand personne ne regarde la carte.

## Témoin Localisation (2026-12-05) : en service

Le robot peut se croire ailleurs sans le savoir (problème 8 de
`essais/navigation/README.md`). Robot à l'arrêt, toutes les 5 s, si une page regarde :
part des points du LiDAR qui tombent sur les murs de la carte (`localisation.py`).
Mesuré : 91 % bien placé, 33 % placé faux. Orange sous 70 % : replacer le robot.
Après un patinage, `pont_moteurs` ramène l'odométrie là où le robot est resté.

## Placement : obstacles mémorisés effacés (2026-12-05) : écrit, à vérifier

Après chaque « placer », une fois qu'AMCL a pris la position, les obstacles mémorisés
par Nav2 sont effacés : peints quand le robot se croyait ailleurs, ils étaient
décalés et pouvaient fermer des passages (problème 9 de `essais/navigation/README.md`).
Seulement si Nav2 est actif. À vérifier : message « Obstacles mémorisés effacés »
dans le journal de la page après un placement.

## Menu ⏻ : veille, redémarrer, éteindre (2026-12-05) : en service

Bouton ⏻ de l'en-tête (téléphone : dans le menu ☰) : **Veille** (arrête la tâche,
devient **Réveiller** en veille), **Redémarrer** (tout le programme du robot, ~1 min,
puis replacer) et **Éteindre** (le Pi ; attendre 10 s puis couper la batterie), avec
confirmation. `systeme.py` : ordre donné par `sudo systemd-run` 2 s plus tard (la
réponse arrive à la page) ; refusé hors du service argos. « Redémarrer la navigation »
(Réglages) reste : il ne relance que Nav2 et garde la position.
Essayé sur le robot : Redémarrer ✔ ; Éteindre ✔ (essayé par l'utilisateur).

## Porte ouverte et carte complétée (2026-12-06)

Porte fermée à la cartographie, ouverte ensuite (problème 11 de
`essais/navigation/README.md`) :
- **Le LiDAR remplace la carte** (`combination_method: 0`, carte globale) et chemin
  recalculé chaque seconde : essayé ✔, le robot passe par la porte de la chambre.
- Mais dans une pièce absente de la carte, AMCL se perd (robot dans la chambre, vu
  à la cuisine) : il compare le LiDAR aux murs de la carte, et il n'y en a pas.

D'où **Compléter la carte** (écrit, testé sans robot, **à essayer**) : bouton de
l'onglet Cartographie, commande `completer`. Robot placé ; SLAM Toolbox repart de
sa mémoire de la carte (`maps/<nom>.posegraph` + `.data`, service `deserialize_map`,
depuis la position d'AMCL) ; on promène le robot dans les nouvelles zones, puis
`enregistrer` (sans nom) écrase la carte, l'ancienne étant gardée sous
`<nom>_avant` (choisissable dans Service). Repère inchangé : les points restent.
Coût : seulement pendant la séance (SLAM à la place d'AMCL).
- Toute carte enregistrée depuis le 2026-12-06 garde sa mémoire (`serialize_map`).
  « maison » n'en a pas : la refaire une fois, porte de la chambre ouverte.
- À vérifier : taille des fichiers de mémoire ; carte complétée droite (sinon,
  revenir à `<nom>_avant` et refaire la carte de zéro pour l'agrandir).

## Santé sortie du répartiteur (2026-12-06)

`argos_mission/sante.py` (classe `Sante`, créée par le répartiteur comme les rôles) :
témoins de la page (`/argos/sante`), mesure de localisation, état de Nav2. Elle lit
l'état du répartiteur et n'écrit que le sien. Répartiteur : 978 → 870 lignes ; la
suite de son allègement viendra des compétences (pas 2 de la fin d'ARCHITECTURE.md).
Règle : le nouveau code va dans un module ou un rôle, plus dans `repartiteur.py`.

## Lancement commun robot et simulation (2026-12-06) : en service sur le robot

`launch/autonomie.launch.py` : localisation, SLAM, Nav2, garde_manuel, répartiteur,
page. `robot.launch.py` (pilotes) et `argos.launch.py` (Gazebo) l'incluent avec
`simulation:=false|true` : un seul endroit à changer, même comportement.
Sur le robot : mêmes nœuds et mêmes paramètres qu'avant (comparés), placement et
appel essayés. Simulation relancée le 2026-12-19 : placement et trajet ✔. Elle n'utilise
plus `localization_launch.py` de nav2_bringup mais les mêmes nœuds que le robot.

## Cartes du robot hors du dépôt (2026-12-06) : en service

Le dépôt GitHub est public : la carte de la maison et ses points n'y sont plus
(retirés, l'historique les garde). Sur le Pi, cartes et points vivent dans
`~/argos_cartes` (`robot.launch.py`, argument `dossier_cartes`) ; `maps/` du dépôt
ne garde que les cartes de simulation. `outils/deployer.py` copie `~/argos_cartes`
dans `sauvegardes/argos_cartes` du PC (ignoré par git) avant chaque déploiement.
Tests de la page : carte inventée, `src/argos_web/test/cartes/`.

## Manuel avec LiDAR (2026-12-06) : garde_manuel ✔ (validé au robot)

Comme un capteur à ultrasons : bouton en haut à droite de l'image (Manuel),
**SANS LIDAR** (conduite libre, inchangée, par défaut) ou **AVEC LIDAR**.
Commandes `manuel lidar` / `manuel libre`, état `MANUEL lidar` / `MANUEL`.

`garde_manuel` : une instance de collision_monitor (Nav2, déjà installé) à part,
lancée par `robot.launch.py` avec son propre gestionnaire, réglée dans
`config/garde_manuel.yaml`. Le répartiteur publie sur `cmd_vel_manuel_lidar`, la
garde sort sur `cmd_vel`. Mode « approach » : le contour du robot est projeté sur
sa trajectoire (courbes et rotations comprises), le robot ralentit et s'arrête
avant de toucher. Ni carte ni placement requis. LiDAR muet (> 0,5 s) : robot
arrêté. En simulation aussi depuis `autonomie.launch.py` (contour du vrai robot, plus
petit que le TurtleBot3 ; pas encore essayé en simulation).
Validé au robot : plus fiable qu'un premier essai fait main (`freinage.py`, cône
de ±30°, retiré). Limite : objets bas et verre ne sont pas vus. Sur le Pi :
`ros2 lifecycle get /garde_manuel` doit donner `active`.

## Point choisi sur la carte avec sa direction (2026-12-06) : ✔ (essayé au robot)

Avant : un point créé d'un clic avait `theta: 0`, le robot se tournait vers la droite
de la carte à chaque arrivée. Maintenant, même geste que le placement (et que
« 2D Goal Pose » de RViz) : appuyer à l'endroit, glisser vers où le robot regardera,
relâcher ; commande `ajouter <nom> <x> <y> <theta>`. Sans glissé : theta 0, la page
le signale. Sur téléphone, glisser sur la carte de Service ne fait plus défiler la
page. Les points existants gardent leur theta : les recréer pour le corriger.

## Repos et veille (2026-12-05) : en service, essayée sur le robot

État **REPOS** : robot arrêté, prêt (ex-« VEILLE »). **Veille** (menu ⏻) arrête la
tâche en cours et met le robot en veille.
**VEILLE** = économie de batterie : après 2 min au REPOS sans commande (ou commande
« veille »), navigation en pause (PAUSE de `lifecycle_manager_navigation`
puis, depuis le 2026-12-20, de `lifecycle_manager_conduite`) et LiDAR arrêté. AMCL garde la position. Une page ouverte ne réveille pas (« actualiser » ne
compte pas) ; toute autre commande réveille le robot (environ 6 s) puis s'exécute.
Pilote du LiDAR corrigé pour que `/stop_motor` l'arrête vraiment
(`essais/lidar/sllidar_arret.patch`, voir `essais/lidar/README.md`).
Essayé sur le robot : endormir 1,6 s, réveil 5,9 s (LiDAR qui redémarre). Processeur :
16,2 % au repos, 5,9 % en veille ; puis **2,4 %** avec, en veille, la boucle des
roues à 2 Hz (pont_moteurs lit /argos/etat) et celle du répartiteur espacée
(`essais/processeur/MESURES.md`).
En veille aussi : servos de la tête relâchés (ordre « R,1 » ajouté au croquis
`essais/tourelle/suivi_fluide`, téléversé depuis le Pi avec `esptool --no-stub`).
À vérifier : tête libre à la main. (Carte moteurs silencieuse : essayé puis retiré,
gain quasi nul.)
Page : en veille, l'image de la caméra (bloc Caméra de Service) est coupée ; elle
revient seule au réveil (caméra et Wi-Fi consomment tant qu'on regarde).
Veille automatique après 2 min ✔ (vue en simulation et sur le robot, 2026-12-19).

## Monde plus grand : entrepôt ✔ (testé 2026-11-06, simulation de référence)

La carte `arene` (monde `tb3_sandbox`) est donc obsolète.
`tb3_sandbox` est trop petit pour une grande carte (la carte ne peut pas dépasser le
monde simulé). Monde retenu : `src/argos_mission/worlds/warehouse.sdf`, entrepôt
d'environ 27 x 45 m copié de turtlebot4_simulator (jazzy), avec les plugins LiDAR et
IMU ajoutés. Internet requis au premier lancement (modèles Gazebo Fuel).
Voir le monde seul (sans robot) : `gz sim src/argos_mission/worlds/warehouse.sdf`.
`argos.launch.py` lance maintenant ce monde (robot en (0, 0)) à la place de
`tb3_sandbox`. La carte `arene` ne correspond plus : en créer une nouvelle depuis la
page (« Nouvelle carte », puis « Enregistrer »), puis la lancer avec `carte:=<nom>`.
Testé 2026-11-06 : RTF 99-100 % une fois le pilote NVIDIA installé (INSTALLATION.md, 1b),
pilotage manuel à 0,5 m/s confirmé.
