# Journal technique

Ce journal garde, pour chaque étape réalisée, ce qui a été fait, les problèmes
rencontrés, leurs causes, les solutions, les mesures et les leçons. La feuille de
route (phases, reste à faire) est dans [ETAPES.md](ETAPES.md), les commandes courantes
dans [INSTALLATION.md](INSTALLATION.md) (sections 6 à 8),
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

Installation du poste et compilation : [INSTALLATION.md](INSTALLATION.md). La
simulation actuelle : `argos.launch.py` (2.7).

### 2.1 à 2.4 Étapes 1 à 4 : clavier, carte, navigation, point nommé ✔ (historique)

Faites en octobre 2026 avec le TurtleBot3 et la carte `arene`, retirés du dépôt le
2026-12-26 (dernière version : commit 19d3b40). Étape 1 : pilotage au clavier
(`key_teleop`, flèches). Étape 2 : carte faite avec SLAM Toolbox, enregistrée par
`map_saver_cli` (une image `.pgm` et sa description `.yaml`). Étape 3 : navigation
depuis RViz, **2D Pose Estimate** dans les 60 s (sinon la navigation abandonne son
démarrage), puis **Nav2 Goal** ; NavFn (Dijkstra) trace le chemin le plus court, MPPI
conduit (marche arrière, orientation finale). Étape 4 : points nommés dans un YAML
(nom → x, y, theta, relevés avec **Publish Point** de RViz) et nœud `aller_a`
(`BasicNavigator`), remplacés par le répartiteur à l'étape 5 (dernière version :
commit a521872).

### 2.5 Étape 5 : répartiteur à 3 modes ✔

`argos_mission/repartiteur.py` : états REPOS (appelé VEILLE jusqu'au 2026-12-05),
APPEL, PATROUILLE (plus ECHEC), action Nav2 NavigateToPose (`goToPose`), point par
point pour la patrouille ; logique rangée par rôle depuis le 2026-11-13
(`roles/service.py`). Un fichier de points par carte (`maps/<carte>_points.yaml`).
Chemin recalculé chaque seconde depuis le 2026-12-06 (avant : seulement s'il devenait
bloqué ; voir 5.6). Marge d'obstacle `inflation_radius` 0.70 → **0.25** dans
`config/nav2_params.yaml` (jamais sous 0.22, rayon du TurtleBot3).

Commandes (topic `/argos/commande`) : `appel <point>`, `base`, `patrouille`, `repos`.
En simulation, taper d'abord `export ROS_DOMAIN_ID=42` dans le terminal (voir 5.9).
```
ros2 topic pub --once /argos/commande std_msgs/String "data: 'base'"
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
Lancer seule : `ros2 launch argos_web argos_web.launch.py`, puis http://localhost:8080.
Aucune protection : toute personne sur le réseau peut piloter le robot (ETAPES.md,
phase 1).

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
d'AWS ; avant, des arguments choisissaient TurtleBot3 ou Argos, entrepôt ou maison.
Partie commune avec le vrai robot : `autonomie.launch.py` (voir 3.6).

### 2.8 Monde plus grand : entrepôt (2026-11-06, retiré)

Entrepôt de 27 x 45 m (turtlebot4_simulator), monde par défaut jusqu'au 2026-12-26,
retiré avec le TurtleBot3 (commit 19d3b40). RTF 99 à 100 % avec le pilote NVIDIA.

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

### 2.10 Pistes Nav2

Pistes : voir [ETAPES.md](ETAPES.md#pistes-rien-nest-décidé), section Pistes.

## 3. Base logicielle (phase 1)

### 3.1 Réorganisation en rôles (2026-11-13) ✔

Répartiteur découpé en aiguillage et rôles (`roles/`), un seul actif, sans import
ROS dans les rôles (39 tests sans ROS à l'époque). Validé en simulation : 25
vérifications sur 25 par le scénario automatique `essais/architecture/non_regression.py`
(ce qu'il couvre : ARCHITECTURE.md). Reste à faire à la main : Ctrl+C pendant un trajet.

Deux pannes sorties par cette validation répétée (elles existaient déjà avant) :
1. **Robot sans carte après une cartographie.** Après « enregistrer », le journal
   répétait « change map service not available » : redémarrage de la localisation
   jamais reçu. Cause probable : `cycle_de_vie.py` créait un client de service neuf à
   chaque appel, et ROS 2 peut perdre la première demande d'un client tout juste créé
   (1 fois sur 3). Solution : clients créés au démarrage et gardés ; map_server vérifié
   avant de charger une carte, avec un message d'erreur.
2. **Appel trop tôt qui figeait le répartiteur.** « 'NavigateToPose' action server not
   available, waiting... » en boucle : `goToPose` (BasicNavigator) attend le serveur
   sans limite. Solution : présence vérifiée (5 s au plus), refus sinon. Révélé par une
   simulation précédente mal arrêtée : vérifier que tout est arrêté avant de relancer.

Leçon commune : aucune attente sans limite dans le répartiteur ; toute attente d'un
autre nœud a un délai et un message d'erreur.

### 3.2 Lancement sans simulation (2026-12-01) et intégration (2026-12-02) ✔

`robot.launch.py` : pilotes, Nav2 sans nav2_bringup, répartiteur, page.
`config/nav2_robot.yaml` : réglages du vrai robot par-dessus ceux de la simulation
(repères, portée du LiDAR, rotation 0,5 rad/s, taille du robot). Paquets Nav2 sur le
Pi : 23, sans RViz ni Gazebo (`essais/raspberry/README.md`).

Validé sur le vrai robot (2026-12-01) : aller à un point (2,9 m en 9 s, 0,5 m/s),
retour à la base (avec demi-tour), patrouille de 55 s. Nav2 : environ 50 % d'un cœur.
LiDAR superposé à la carte : 77 % des points sur les murs (position juste). Une
première version qui modifiait le contrôleur MPPI (accélérations, contour) le bridait
à 0,08 m/s (`essais/navigation/README.md`, problème 1).

Intégration complète (2026-12-02) : `robot.launch.py` lance aussi la tête (nœud
`tourelle`, relancé si l'ESP32 est débranché) et SLAM Toolbox à l'arrêt
(`config/slam_robot.yaml`). Cartographie depuis le répartiteur vérifiée (carte
enregistrée et chargée, robot placé dessus).

Problème : page rechargée sans état. Cause : rosbridge ne transmet pas le dernier
message gardé quand il s'est abonné avant l'éditeur. Solution : la commande
« actualiser » republie état, points, position et carte.
Limite connue : placer le robot dans les 5 min, sinon « Redémarrer la navigation »
(voir 6.4).

### 3.3 Rôle Manuel (2026-11-20 à 2026-12-02) ✔

Conduire le corps et la tête depuis la page.
- Application (2026-11-20) : `src/argos_web/web/` découpée (thème, onglets par rôle,
  menu, panneau Manuel pour PC, téléphone couché et debout). Validée sur téléphone
  avec un banc d'essai provisoire (`banc_manuel.py`, qui jouait le rôle Manuel et le
  nœud tourelle avant leur écriture ; retiré le 2026-12-02, commit e774b8d).
- `pont_moteurs` : vitesse maximale 0,70 m/s, rampe d'accélération 0,4 m/s², roue
  libre quand les ordres cessent, freinage sur ordre 0 ou sens opposé.
- `roles/manuel.py`, un test par bouton. Nœud `tourelle` : la tête est commandable
  dans tous les modes (`/argos/tete/vitesse`, `/argos/tete/viser`), 0,3 % d'un cœur au
  repos (banc : 5 %).
- Mesuré sur le robot : roue libre en 0,72 s, STOP en 0,40 s, aligner 30° en 1 s, tête
  tournée pendant que Nav2 conduit.
- Page (2026-12-02) : bloc Caméra dans Service (image et tête, jamais les roues), image
  de Manuel seulement en mode MANUEL ; onglet caché ou écran verrouillé : le robot
  s'arrête et le flux se coupe. Arbitre des organes (qui tient la tête) : prévu dans
  ARCHITECTURE.md, non écrit à ce jour.
- Image : nœud `camera` (`argos_base`), JPEG de la caméra tel quel, 0,6 % d'un cœur
  avec un spectateur (`essais/tourelle/README.md`, « Diffusion de l'image ») ;
  spectateur muet détecté en 5 s.
- Sous Windows, `argos-pi.local` met 11 s à répondre : ouvrir la page par l'adresse IP ;
  solution durable : adresse fixe donnée au Pi par la box.

Mesures au banc d'essai (2026-11-20), retrouvées ensuite par le vrai rôle :

| Essai | Mesure |
|---|---|
| Avancer 1 s (clavier W) | 22 cm |
| Pivoter 0,7 s (clavier A) | 27° |
| Aligner, tête à 45° | corps tourné de 45° en 1,1 à 1,7 s, regard fixe, hauteur de la tête inchangée |
| Départ « plein avant » avec la rampe | 0,22 m/s à 0,5 s, 0,36 m/s à 1,1 s, dépassement d'environ 15 % au relâché |
| Touche lâchée (roue libre) | de 0,45 m/s à l'arrêt en 0,84 s, sur 20 cm |
| STOP (freinage) | de 0,40 m/s à l'arrêt en 0,47 s, sur 11 cm |
| Bouton opposé tenu | freine jusqu'à 0 en 0,5 s, puis repart dans l'autre sens |

Problèmes du banc :
1. **Image de la caméra absente de la page** (« SANS IMAGE »), alors que le flux
   s'affichait sur sa propre page (port 8081). Diagnostic : messages de Chrome lus par
   le protocole DevTools, réponse sans en-tête CORS pour `/flux?t=...` (`curl /flux`
   en avait un). Cause : le serveur vidéo ne reconnaissait que `/flux` exactement ;
   avec un paramètre, il renvoyait sa page HTML. Solution : paramètre ignoré, en-tête
   CORS envoyé. Fausse piste : la règle « ORB » de Chrome.
2. **Pic de vitesse au démarrage** (0,35 m/s pour 0,28 demandé). Cause : le joystick
   passe de 0 au maximum d'un coup, et le régulateur de la carte (réglé nerveux,
   problème 7 de `essais/moteurs/README.md`) dépasse sur un ordre brutal. Solution :
   rampe d'accélération dans `pont_moteurs` (0,4 m/s²), pour toutes les sources
   d'ordres ; vitesse maximale portée à 0,70 m/s (limite mesurée).
3. **Recentrer ne faisait rien, et Aligner semblait recentrer la tête.** Cause : oubli
   du banc, l'ordre ne partait vers la tourelle qu'au mouvement suivant. D'où un test
   automatique par bouton dans le vrai rôle.

### 3.4 Commandes avec réponse, santé, page refaite, tests (2026-12-03) ✔

Pourquoi : une commande pouvait se perdre sans un mot, et la page ne disait pas si le
robot l'avait reçue. Défauts relevés par un audit du code (commit f74f61e) :
commandes perdues (une seule en attente, écrasée par la suivante pendant que la
boucle est bloquée, jusqu'à 330 s) ; aucune réponse aux commandes (« LIAISON OK »
même répartiteur arrêté) ; aucune santé des organes ; écriture série sans délai
maximal ; ESP32 figé non détecté ; chaque panneau de la page publiait lui-même sur
ROS ; `window.confirm` bloquait la page ; aucun test de la page.

Réalisé :
- Réponse à chaque commande munie d'un identifiant, sur `/argos/reponse` (reçu, puis
  fait, refusé ou erreur) ; file d'attente ; commande périmée après 10 s
  (`protocole.py`). La forme texte simple (`appel alpha`) reste acceptée.
- Santé du robot sur `/argos/sante` (1 fois/s, seulement si une page écoute) :
  répartiteur, navigation, placé, roues, LiDAR, tête (ESP32 sur `/argos/tete/etat`).
- Page refaite : un toast par commande, témoins dans l'en-tête, dialogues dans la
  page, un seul module parle à ROS (`web/noyau/liaison.js`). Déplacement refusé : le
  toast propose le geste qui répare (« Placer le robot » ou « Redémarrer la
  navigation »).

Défauts trouvés par les nouveaux tests, corrigés :
- roslib 1.4.1 : l'option `reconnect_on_close: false` casse tout abonnement ;
- nœud `tourelle` : sans position annoncée par l'ESP32, il publiait l'angle demandé
  comme atteint, même ESP32 muet (la page montrait un regard qui n'avait pas eu lieu) ;
- `http.server` : le navigateur pouvait garder d'anciens fichiers après une mise à
  jour ; d'où `serveur_page.py`, qui lui fait revérifier chaque fichier.

Bilan sans robot ce jour-là : 100 tests sans ROS, 22 scénarios dans un vrai navigateur
contre le robot factice, et 12 défauts trouvés en relisant le code, tous corrigés.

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
Documentation dédoublonnée : PISTES fusionné dans ETAPES (section Pistes), bancs
`essais/appli` et `essais/refonte_interface` versés dans les sections 3.3 et 3.4,
commandes du robot dans INSTALLATION (section 8), READMEs d'essais résumés.

Recette du vrai robot : `python outils/recette_robot.py --tete` (puis `--roues`,
robot dégagé), rapport dans `essais/recettes/`. Née d'une tête muette en Manuel, cause
introuvable sans le robot : elle vérifie chaque maillon (page, rosbridge, nœud, ESP32)
séparément. 2026-12-20 avec la tête : VERTE (caméra comprise ; roues non demandées).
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

Un dossier par composant dans `essais/`, avec mesures, problèmes et solutions ;
résultats : [essais/README.md](../essais/README.md).

**Décision moteurs (2026-11-13).** La carte du châssis Yahboom, **YB-ESF01 V2.0**,
pilote les moteurs : STM32F103 avec son propre programme, quatre pilotes de moteur
AT8236, quatre entrées d'encodeur, liaison USB-C (CH340) vers le Pi, alimentation 5 à
12 V (13 V au maximum ; batterie 12,6 V chargée : OK). L'ESP32 reste dédié à la
tourelle ; la carte d'extension MSPM0 du kit ne sert pas. Raison : `cmd_vel` et
`/odom` avec le moins de code à écrire (pilotes et programme de la carte déjà faits et
réglés pour ces moteurs). Résultat : nœud `pont_moteurs` (`argos_base`), protocole,
odométrie et temps de réaction mesurés dans `essais/moteurs/README.md`. `MATERIEL.md`
(estimation de départ : ESP32 et linorobot2) reste inchangé, pour comparaison.

## 5. Robot réel : navigation et exploitation (phase 3)

Pas de description URDF ni d'IMU sur le robot (`essais/navigation/README.md`,
problème 7) : contour dans `config/nav2_robot.yaml`, position du LiDAR par une
transformation statique de `robot.launch.py`. Problèmes numérotés : même fichier.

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

Obstacle plus bas que le LiDAR, invisible pour Nav2 : si les roues se bloquent ou
patinent, `pont_moteurs` arrête les moteurs (`blocage.py`). Patinage vu en 10 s ✔,
blocage à la main non vérifié (`essais/navigation/README.md`, problème 7).

### 5.3 Carte : obstacles vus par le LiDAR (2026-12-05, retirée de la page le 2026-12-27)

Pendant une session, Nav2 garde en mémoire les obstacles vus par le LiDAR (carte
globale) et les efface quand il revoit la place libre ; la carte enregistrée ne change
pas. La page Service les a montrés en corail par-dessus la carte, demandés seulement
tant que la carte était à l'écran, une fois toutes les 2 s (coût au repos : 17,6 % du
Pi sans, 18,0 % avec). Couche retirée de la page le 2026-12-27 : elle tournait avec le
robot pendant une rotation (`essais/navigation/README.md`, problème 10). Le robot
reste dessiné en rectangle à sa vraie taille.

### 5.4 Témoin Localisation (2026-12-05) ✔

Part des points du LiDAR sur les murs de la carte (`localisation.py`) : 91 % bien placé,
33 % placé faux, orange sous 70 % (`essais/navigation/README.md`, problème 8).

### 5.5 Placement : obstacles mémorisés effacés (2026-12-05), non vérifié

Après chaque placement, Nav2 oublie les obstacles peints quand le robot se croyait
ailleurs (`essais/navigation/README.md`, problème 9).

### 5.6 Porte ouverte et carte complétée (2026-12-06)

Porte fermée à la cartographie, ouverte ensuite : le robot passe ✔, mais dans une pièce
absente de la carte, AMCL se perd (`essais/navigation/README.md`, problème 11).

D'où **Compléter la carte** (écrit, testé sans robot, non vérifié sur le robot) :
bouton de l'onglet Cartographie, commande `completer`. Robot placé ; SLAM Toolbox
repart de sa mémoire de la carte (`<nom>.posegraph` et `.data`, service
`deserialize_map`, depuis la position d'AMCL) ; on promène le robot dans les nouvelles
zones, puis `enregistrer` (sans nom) écrase la carte, l'ancienne étant gardée sous
`<nom>_avant`. Repère inchangé : les points restent. Toute carte enregistrée depuis le
2026-12-06 garde sa mémoire (`serialize_map`) ; « maison » n'en a pas : la refaire une
fois, porte ouverte. À vérifier : taille des fichiers de mémoire, carte complétée
droite (sinon, revenir à `<nom>_avant`).

### 5.7 Démarrage automatique (2026-12-05) ✔

Allumer le robot suffit : la page répond après environ 1 min. Service systemd
`argos`, installé une fois : `bash deploiement/installer_demarrage.sh`. Validé : Pi
redémarré 3 fois, page revenue en 39 à 68 s, commandes et santé reçues après fermeture
des sessions SSH, trajets faits. Deux pièges corrigés (adresse Wi-Fi attendue,
« linger » activé) : `essais/raspberry/README.md`.

2026-12-26 : fichiers de démarrage rangés dans `deploiement/`, journaux du Pi dans
`~/argos_journaux` ; recette VERTE après migration (`essais/recettes/2026-12-26_1800.md`).
Lancée moins d'une minute après le démarrage, la recette voit Nav2 « inconnu »
(`2026-12-26_1759.md`, et sans doute celle du 2026-12-21) : la santé n'a pas encore
reçu l'état de la navigation. Le message de la recette le dit désormais.

### 5.8 Cartes du robot hors du dépôt (2026-12-06) ✔

Le dépôt est public : la carte de la maison et ses points n'y sont plus. Sur le Pi,
cartes et points vivent dans `~/argos_cartes` (argument `dossier_cartes` de
`robot.launch.py`, première carte réelle : `maison`) ; `maps/` ne garde que la carte
de simulation `maison_sim`.
`outils/deployer.py` copie `~/argos_cartes` dans `sauvegardes/argos_cartes` du PC
(ignoré par git) avant chaque déploiement. Tests de la page : carte inventée,
`src/argos_web/test/cartes/`.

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
2. **Promener le robot** : maintenir ▲ ▼ ◀ ▶ (ou les flèches, ou W A S D). Vitesses :
   0,5 m/s et 0,5 rad/s (au-delà, la carte se dédouble sur le vrai robot,
   `essais/lidar/README.md`, problème 3 ; le Manuel garde 2 rad/s). Ordres sur
   `/cmd_vel_nav`, donc par le lisseur et `collision_monitor` (arrêt devant un
   obstacle). Bouton relâché ou page figée : arrêt.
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
gestionnaire (`config/garde_manuel.yaml`), de `cmd_vel_manuel_lidar` vers `cmd_vel`.
Mode « approach » : le contour du robot est projeté sur sa trajectoire (courbes et
rotations comprises), le robot ralentit et s'arrête avant de toucher. Ni carte ni
placement requis ; LiDAR muet plus de 0,5 s : robot arrêté. Plus fiable qu'un premier
essai écrit à la main (`freinage.py`, cône de ±30°, retiré). Limite : objets bas et
verre ne sont pas vus. Non vérifié en simulation. Sur le Pi :
`ros2 lifecycle get /garde_manuel` doit donner `active`.

### 6.6 Point choisi sur la carte avec sa direction (2026-12-06) ✔ essayé sur le robot

Avant : un point créé d'un clic avait `theta: 0`, le robot se tournait vers la droite de
la carte à chaque arrivée. Maintenant, même geste que le placement (et que « 2D Goal
Pose » de RViz) : appuyer à l'endroit, glisser vers où le robot regardera, relâcher ;
commande `ajouter <nom> <x> <y> <theta>`. Sans glissé : theta 0, la page le signale. Sur
téléphone, glisser sur la carte de Service ne fait plus défiler la page. Les points
existants gardent leur theta : les recréer pour le corriger.

### 6.7 Menu ⏻ : veille, redémarrer, éteindre (2026-12-05) ✔

Bouton ⏻ de l'en-tête : **Veille** (devient **Réveiller** en veille), **Redémarrer**
(tout le programme du robot, environ 1 min, puis replacer) et **Éteindre** (le Pi ;
attendre 10 s puis couper la batterie), avec confirmation. `systeme.py` : ordre donné
par `sudo systemd-run` 2 s plus tard (la réponse arrive à la page) ; refusé hors du
service `argos`. Essayé sur le robot : Redémarrer ✔, Éteindre ✔.

## 7. Processeur, repos et veille

### 7.1 Mesures du processeur (2026-12-03)

Chaque optimisation est mesurée avant et après, dans 4 situations fixes (repos,
navigation, Manuel avec caméra, veille) : commande et résultats dans
`essais/processeur/MESURES.md`. Puissance du Pi, en attendant le capteur de courant
(INA226) : `essais/alimentation/puissance_pi.sh` (3,1 W au repos, 2,3 W en veille).
Affiché aussi dans l'en-tête de la page, en petit : « CPU 19 % · 57 °C » (santé du
robot, `argos_mission/processeur.py`) ; orange dès 80 °C ou 90 %. Caché sur téléphone
(détail au toucher).

### 7.2 Repos et veille (2026-12-05) ✔ essayée sur le robot

État **REPOS** : robot arrêté, prêt (ex-« VEILLE »). **VEILLE** = économie de
batterie : après 2 min au REPOS sans commande (ou commande « veille »), navigation en
pause (PAUSE de `lifecycle_manager_navigation` puis, depuis le 2026-12-20, de
`lifecycle_manager_conduite`) et LiDAR arrêté. AMCL garde la position. Une page ouverte
ne réveille pas (« actualiser » ne compte pas) ; toute autre commande réveille le robot
puis s'exécute.

Problème : le pilote du LiDAR ne s'arrêtait pas vraiment sur `/stop_motor`. Solution :
correctif `deploiement/sllidar_arret.patch` (voir `essais/lidar/README.md`).

Mesuré sur le robot : endormir en 1,6 s, réveil en 5,9 s (LiDAR qui redémarre).
Processeur en veille, étape par étape : `essais/processeur/MESURES.md`. En veille
aussi : servos de la tête relâchés (ordre « R,1 » du croquis
`firmware/tourelle/suivi_fluide/` ; tête libre à la main non vérifiée) et image de la
caméra coupée sur la page (elle revient seule au réveil). Veille automatique après
2 min ✔ (simulation et robot, 2026-12-19). Carte moteurs silencieuse en veille :
essayée puis retirée, gain quasi nul (la ligne de `MESURES.md` à 3,1 % l'inclut encore).

## 8. Tête et suivi d'une personne (phase 4)

### 8.1 Pistes de départ (2026-11-10) et ce qui a été retenu

Idées de départ : modèle « nano » déjà entraîné sur COCO, moteur ARM (NCNN ou TFLite),
nœud de vision démarré seulement quand il sert, image par `web_video_server`, suivi
d'une couleur puis d'une personne. Retenu :
- détection des personnes par **YOLO26n** et reconnaissance de la bonne personne par
  **OSNet** (x0,25), avec NCNN sur le Pi (`argos_vision`) ; suivi de couleur abandonné ;
- image par le nœud `camera` (MJPEG, port 8081, sans réencodage) ;
- tourelle : croquis et protocole texte de l'essai 4 (`suivi_fluide.ino`) ;
- reconnaissance de visages écartée ; détection de chute, plus tard ;
- déplacement toujours par Nav2, jamais de vitesses envoyées aux moteurs par la vision.

### 8.2 Suivi d'une personne (2026-12-19 à 2026-12-22) ✔ validé sur le campus

Compétence qui marche n'importe où, sans carte ni placement ; revenir à la base reste
le rôle Service. Plan en 9 étapes, mesures et corrections : `essais/suivi_personne/README.md`.
- Détection sur le Pi (10 images/s) ; distance par le LiDAR ; deux personnes distinguées
  sur 8 scènes enregistrées (OSNet, 5 ms par personne) : 2,9 s sur la mauvaise, dont
  0,1 s en se croyant sûr ; une seule paire de personnes.
- Nœud `regard` (`argos_vision`) : la tête garde la personne au centre (1,3° d'écart
  médian, tête seule).
- Rôle Suivi (commande « suivre ») : Nav2 conduit sans carte ni placement, environ
  1,5 m derrière la personne, arrêt si elle est perdue ; onglet « Suivi » de la page
  (choix de la personne sur l'image, « Suis-moi », STOP).
- **Validé le 2026-12-22 sur le campus**, des gens autour : le robot n'a suivi personne
  d'autre et a retrouvé la personne perdue de vue. Piste connue : reprise lente dans la
  pénombre.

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
