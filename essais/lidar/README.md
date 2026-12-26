# Essai du LiDAR RPLIDAR C1 (2026-11-28, puis 2026-12-01)

But : faire marcher le LiDAR seul sur le Pi (posé sur une table), puis monté sur le
robot, jusqu'à une première carte (voir « Essai sur le robot monté »).

## Matériel

- RPLIDAR C1 (Slamtec) : 5 000 mesures par seconde, 8 à 12 tours/s (10 par défaut),
  0,72° entre deux mesures à 10 tours/s, portée 0,05 à 12 m (6 m sur du noir),
  précision ±30 mm, résolution 15 mm
  ([fiche Slamtec](https://www.slamtec.com/en/C1/Spec)).
- Liaison USB par puce CP2102N (10c4:ea60), 460 800 bauds. Elle a un numéro de série,
  donc un nom fixe sans règle udev :
  `/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_2426acec1c5ef01189c75c401045c30f-if00-port0`
  (les deux cartes CH340, moteurs et tourelle, n'ont pas de numéro de série : les
  programmes du robot les trouvent par leur identifiant USB).

## Installation du pilote (sur le Pi, une seule fois)

Pilote officiel de Slamtec, compilé dans un espace de travail à part, hors du dépôt :
```
mkdir -p ~/pilotes_ws/src && cd ~/pilotes_ws/src
git clone --depth 1 https://github.com/Slamtec/sllidar_ros2.git
cd sllidar_ros2 && git apply ~/Documents/Projet/argos_ws/deploiement/sllidar_arret.patch
cd ~/pilotes_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install
```
(20 s de compilation sur le Pi 5.)

Correction `deploiement/sllidar_arret.patch` (2026-12-05, pour la veille du robot) : sur le C1,
le service `/stop_motor` du pilote ne l'arrêtait pas (mesures toujours à 10 Hz).
Une ligne ajoutée (`drv->stop()`) : le LiDAR s'arrête vraiment ; `/start_motor` le
relance (premières mesures en 3 à 4 s).

## Lancer

```
source ~/pilotes_ws/install/setup.bash
ros2 launch sllidar_ros2 sllidar_c1_launch.py serial_port:=/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_2426acec1c5ef01189c75c401045c30f-if00-port0
```
Voir le scan sur le PC Ubuntu : `rviz2`, repère fixe `laser`, affichage LaserScan sur
`/scan` (fiabilité « Best Effort »).

## Résultats

| Étape | Résultat |
|---|---|
| 1. Branchement | Reconnu au premier démarrage, nom fixe (voir plus haut) |
| 2. Pilote | `/scan` à 10,0 tours/s (écart 1 ms), 720 cases par tour, 86 % valides |
| 3. Affichage | Scan visible dans RViz sur le PC ; reçu par Wi-Fi à 9,7 tours/s |
| 4. Précision | Tablette posée à 1,00 m : vue à 1,026 m, 1 mm de variation sur 92 mesures (écart probablement dû au point de départ de la mesure au mètre : bord ou centre du LiDAR) |
| 4. Orientation | La **flèche** du LiDAR correspond à **180°** dans ROS (0° = côté câble). Sur le robot : déclarer le LiDAR tourné d'un demi-tour |
| 4. Zone cachée | Côté câble, obstacle fixe à 7,8 cm sur environ 50° : sans doute le câble ou son adaptateur |

À savoir :
- Les 720 cases sont un découpage du pilote : le C1 fait environ 500 mesures par tour
  à 10 tours/s. Les trous isolés (une case) viennent de là.
- Un tour ne donne qu'une **tranche** de la pièce, à la hauteur du LiDAR. La carte
  se construit en roulant (SLAM), en assemblant des milliers de tranches.
- Posé sur une table encombrée, le LiDAR voit surtout les objets de la table : des
  traits séparés, à cause des sauts de distance entre objets proches et murs.
- La taille des points dans RViz ne change que l'affichage. La finesse de la carte
  est la taille des cases du SLAM : garder 5 cm (2,5 cm au plus fin utile, vu la
  précision de ±3 cm).

## Problèmes rencontrés

1. **Le pilote installé par apt ne démarre pas la mesure.**
   - Symptôme : `ros-jazzy-rplidar-ros` (2.1.0) lit le numéro de série et la santé du
     LiDAR, puis « Cannot start scan: '80008002' ». Pas de fichier de lancement C1.
   - Cause : sa bibliothèque Slamtec (SDK 1.12) est trop ancienne pour le C1.
   - Solution : pilote officiel `sllidar_ros2` compilé depuis ses sources (voir
     Installation) ; le paquet apt est retiré, pour n'avoir qu'un pilote.
2. **La tablette n'apparaissait pas à 1 m.**
   - Cause : la personne qui prenait la photo était juste derrière le LiDAR (mesure
     à 8 cm). Faire les mesures en s'éloignant d'au moins 1 m.

## Essai sur le robot monté (2026-12-01)

Robot complet sur batterie (Pi, LiDAR, caméra, tourelle, moteurs), par terre.

| Étape | Résultat |
|---|---|
| Alimentation | 5,04 V, aucun manque de courant, LiDAR et moteurs en marche |
| LiDAR monté | 10,0 tours/s, 92 % de mesures valides (86 % sur la table) ; rien du robot dans le faisceau, objet le plus proche à 63 cm |
| Avance 0,15 m/s pendant 2,5 s | 0,380 m d'après les encodeurs **et** d'après le LiDAR ; cap dévié de 0,8° |
| Rotation 0,6 rad/s pendant 2,5 s | 83,9° pour environ 86° prévus, sans glissement |
| Orientation | Confirmée : flèche du LiDAR vers l'avant du robot = 180° dans ROS |
| Cartographie | Carte de la maison, environ 13 x 10 m, murs nets : `maison`, gardée sur le Pi dans `~/argos_cartes` (hors dépôt) |

Installé sur le Pi : `ros-jazzy-slam-toolbox` (230 paquets, dont Qt pour son module
RViz : de la place sur le disque, rien qui tourne) et `ros-jazzy-nav2-map-server`
(enregistrement de la carte). SLAM Toolbox : environ 9 % du processeur.

Lancé pour cet essai par un script provisoire (`carto.sh`, retiré le 2026-12-02) :
la cartographie se fait maintenant depuis l'onglet Cartographie, avec
`robot.launch.py`. Réglages SLAM : `src/argos_mission/config/slam_robot.yaml`
(défauts de SLAM Toolbox, sauf repère `base_link`, portée 12 m, un scan tous les
20 cm ou 11°, rotations sur place comptées).

## Vérifications (2026-12-01)

**Position du LiDAR, par un tour sur place** (`tour_sur_place.sh`). Position juste :
SLAM voit le robot rester sur place ; fausse : il le voit décrire un cercle.

| Position déclarée | Erreur réelle | Cercle vu par SLAM |
|---|---|---|
| 10 cm devant (fausse exprès) | 12,3 cm | 11,7 cm |
| 0 cm (carte `maison`) | 2,3 cm | 2,0 cm |
| 2,3 cm derrière (mesurée) | 0 | 0,8 cm (bruit) |

**Entraxe** : sur 3 tours, SLAM compte 1 110° quand les encodeurs comptent 1 084°
(+2,3 %, il suggérerait 119 mm). Repère au sol, 3 tours d'après les encodeurs
(`trois_tours.py`, 1 080,2°) : le robot s'arrête **pile sur le repère**. L'entraxe
de 122 mm est juste ; c'est SLAM qui surestime les rotations d'environ 2,3 %.
Cause inconnue (voir Reste à faire).

## Problèmes rencontrés (suite)

3. **La carte se dédoublait par endroits.**
   - Symptôme : murs en double, décalés en éventail, sur une partie de la carte
     ([carte_essai1.png](carte_essai1.png)). Aucune erreur dans les journaux.
   - Cause : rotations trop rapides. L'onglet Manuel tourne jusqu'à 2 rad/s ; le
     LiDAR met 0,1 s par tour, le robot tourne donc de 11° pendant un seul tour.
     Chaque tour arrive déformé et SLAM le recale mal en orientation.
   - Solution : rotation limitée à 0,5 rad/s pendant la cartographie (variable
     `ROTATION_MAX` du banc). Même parcours : carte propre
     ([carte_essai2.png](carte_essai2.png)).
   - Pour le vrai rôle Cartographie : ses propres limites de vitesse, plus lentes
     que celles du rôle Manuel (rotation 0,5 rad/s au plus ; la vraie limite reste
     à chercher). L'avance à 0,70 m/s n'a pas gêné.
4. **Le Pi ne voyait pas la carte moteurs** au premier démarrage : câble USB mal
   branché. Rebranché, reconnue (1a86:7522).
5. **Le tour sur place ne mesurait rien** (trois tours identiques à 0,1 cm, même
   avec une position du LiDAR fausse exprès).
   - Diagnostic : SLAM n'avait publié aucune position pendant les tours ; scans et
     repères arrivaient pourtant à l'heure.
   - Cause : par défaut, SLAM Toolbox ne prend une nouvelle mesure qu'après un
     déplacement, quel que soit l'angle tourné (code de `shouldProcessScan`).
   - Solution : `check_min_dist_and_heading_precisely: true` dans les réglages SLAM
     (aujourd'hui `src/argos_mission/config/slam_robot.yaml`).
   - Aussi : `kill -INT` sur `ros2 launch` n'arrêtait pas SLAM ; deux SLAM du même
     nom se gênaient. Arrêt par motif, vérifié avant l'essai suivant.

## Reste à faire

1. ✔ Position du LiDAR mesurée (2026-12-01) : centre à 2,3 cm **derrière** le
   milieu de l'axe des roues motrices, centré, bas de la partie tournante à 15 cm
   du sol. Reportée dans `robot.launch.py` (`LIDAR_X`) ; la carte `maison` a été
   faite avec 0 cm. Confirmée par le tour sur place (voir Vérifications).
2. Comprendre pourquoi SLAM surestime les rotations d'environ 2,3 % alors que les
   encodeurs sont justes. Pistes : échelle des angles du LiDAR (pilote), heure des
   scans par rapport à l'odométrie. À voir avant de régler la localisation de Nav2.
3. Origine de `maison` : `pont_moteurs` tournait depuis le premier essai, donc
   l'origine de la carte est le point de départ du premier essai, pas du second.
   Sans effet sur la carte ; à savoir pour placer le point « base ».
4. L'odométrie a montré un pic de vitesse (0,19 m/s pour 0,15 demandés), alors que
   la distance est juste : bruit du calcul de vitesse ou vrai dépassement, à vérifier.
