# Essai : suivre une personne (étude du 2026-12-19)

But : préparer le rôle Suivi (« suis-moi »). Inspiration : Beni (Mondo Robotics).
Suite de `essais/suivi_corps/`, où la cible était un objet vert de taille connue.

## Principe retenu

- **Direction** : caméra de la tête + petit modèle d'IA qui détecte une personne.
- **Distance** : LiDAR, dans la direction où regarde la tête. La caméra n'a qu'un
  objectif : elle ne mesure pas la profondeur.
- **Déplacement** : Nav2. Il ne reste à coder que la position de la personne.

## Ce que disent les sources

- Caméra simple + RPLIDAR A1 + Nav2 : erreur de 2 cm à l'arrêt, 5 à 13 cm en roulant.
  Mais LiDAR à 48 cm du sol (le nôtre : 16 cm) et personnes immobiles.
  (https://www.mdpi.com/1424-8220/26/21/7046)
- Caméra seule : erreur jusqu'à 0,5 m. (https://arxiv.org/pdf/2204.10540)
- YOLO26n sur Pi 5 : environ 65 ms par image (NCNN FP16, 640 px), Pi sans autre
  travail. (https://docs.ultralytics.com/guides/raspberry-pi)
- Caméra de profondeur OAK-D Lite : 269 $ US. Pas maintenant : elle perd aussi une
  personne cachée, et la distance n'est pas le point le plus difficile.

## Deux solutions de Nav2 Jazzy (lues dans le code source)

| | `follow_point.xml` (essayé, écarté : essai 3) | `opennav_following` (1.3.14, par apt) |
|---|---|---|
| Obstacles | contournés (chemin recalculé à 1 Hz) | non contournés (ligne directe) |
| Personne perdue | va à la dernière position connue | tourne pour chercher, puis abandonne |
| Distance gardée | 1 m (`TruncatePath`) | 1 m (`desired_distance`) |
| Reçoit | position (PoseStamped) sur `goal_update` | position (PoseStamped) |

Même entrée : on peut changer d'avis sans refaire la détection.

## Risques

1. Vitesse : Nav2 à 0,5 m/s au plus, une personne marche à environ 1,3 m/s.
2. Points du LiDAR sur une cheville de 10 cm (calcul ; 720 points par tour, soit 0,5°,
   mesuré le 2026-12-19) : 11 à 1 m, 5 ou 6 à 2 m, 3 ou 4 à 3 m. Suivre entre 1 et 2 m.
3. De près, la caméra ne voit que les jambes : lever la tête du robot (confirmé, +20°).
4. Nav2 voit la personne comme un obstacle : pas un problème en simulation (essai 3).
5. Cible perdue (coin, porte) ou confondue avec une autre personne : le plus difficile.
6. Licence : YOLO (Ultralytics) est en AGPL, le dépôt en MIT. Accepté (2026-12-19) si
   YOLO est le meilleur choix : le code du robot reste ouvert.

## Étapes

| # | Essai | Réussi quand | État |
|---|---|---|---|
| 1 | Distance d'une personne par le LiDAR, contre un mètre ruban | moins de 10 cm d'erreur entre 1 et 2 m | ✔ (2026-12-19), immobile et en marchant sur place |
| 2 | Vitesse de détection sur le Pi, Nav2 en marche | 10 images/s visées, 5 au minimum ; réponse en moins de 200 ms dans 95 % des cas ; Nav2 tient ses 10 Hz ; Pi sous 80 °C | ✔ (2026-12-19), modèle 256 x 448 ; à refaire en roulant, couloir vide (fausses détections) |
| 3 | Suivre un point mobile avec Nav2, en simulation | suit sans se bloquer ; 1,9 m au plus en marche | ✔ (2026-12-19), avec l'arbre du robot ; distances acceptées par l'utilisateur : environ 2 m en marche, 1,4 m au plus à l'arrêt |
| 4 | Nœud « regard » (caméra, tête), avec l'objet vert : publie la direction de la cible | l'objet vert est suivi par la tête comme dans `suivi_corps` | après 1 à 3 |
| 5 | Arbitre des organes (`organes.py`) : un seul maître pour la tête, un seul pour les roues | un test par conflit | après 4 |
| 6 | Compétences « suivre » (tête + roues) et « chercher » (tête, puis roues), sans ROS | tests sans robot | après 5 |
| 7 | Rôle Suivi avec l'objet vert : « suivre » ; cible perdue, « chercher » ; retrouvée, « suivre » | essai sur le robot | après 6 |
| 8 | La personne remplace l'objet vert : seul le nœud « regard » change | essai sur le robot | après 7 |

Couleur, puis personne (ordre prévu dans `ETAPES.md`) : l'objet vert est déjà détecté,
il permet de valider les étapes 4 à 7 sans l'IA.

La vision tourne dans un nœud ROS à part, démarré au besoin ; le rôle reçoit la
direction de la cible et dirige, il ne calcule pas (règle 4 d'`ARCHITECTURE.md`).

Découpage de la fin d'`ARCHITECTURE.md` (organes, compétences, rôles). Le LiDAR et la
caméra ne sont pas des organes : des capteurs, que plusieurs compétences lisent à la fois.

Essai 1 : `distance_personne.py` (sur le Pi, robot immobile), `--reel` = distance au
mètre ruban, du centre du LiDAR au devant des chevilles.

Résultats (2026-12-19, une personne, 10 s par mesure, environ 100 tours) :

| Mètre ruban | LiDAR | Erreur | Variation | Points (deux jambes) |
|---|---|---|---|---|
| 1 m | 1,025 m | +2,5 cm | 0,8 cm | 24 |
| 1,5 m | 1,579 m | +7,9 cm (pire 9,3) | 1,8 cm | 15 |
| 2 m | 2,087 m | +8,7 cm (pire 9,4) | 1,4 cm | 11 |
| 1,5 m, en marchant sur place | 1,534 m | +3,4 cm (pire 14,6) | 17,5 cm | 17 |

Les deux jambes sont vues dans tous les tours. En marchant, chaque jambe avance et recule
(1,46 à 1,76 m) : 92 % des tours restent sous 10 cm d'erreur. Lisser la distance sur
environ 1 s avant de la donner à Nav2. Pas encore essayé : une personne qui s'éloigne.
Immobile, l'erreur est toujours dans le même sens et stable : origine non établie
(LiDAR, ou mètre ruban arrêté aux orteils alors que le LiDAR voit le tibia, à 16 cm du
sol). Sans gravité pour suivre à 1 m.
Limite : le script prend l'objet étroit le plus proche ; un pied de table passerait pour
une jambe. C'est la caméra qui dira où regarder.

## Essai 2 : détection sur le Pi (préparation, 2026-12-19)

Choix relu par un agent critique : **YOLO26n** (le plus précis des petits modèles
comparés ; en secours NanoDet-Plus, licence libre) avec le moteur **NCNN**. Modèles
convertis au format de la caméra (16:9), en 384 x 640 et 192 x 320.

À mesurer : images/s et retard de la réponse, avec 1 à 4 cœurs, Nav2 en marche ; part des
images où la personne est vue à 1, 2 et 3 m, de face, de dos, de profil, jambes seules ;
fausses détections, pièce vide. Page du robot fermée : un seul programme tient la caméra.

Installation, hors du dépôt, dans `~/argos_ia` sur les deux machines :
- PC (Python 3.12, environnement `venv`) : `pip install ultralytics ncnn==1.0.20261020
  pnnx==20260526`, puis `yolo export model=yolo26n.pt format=ncnn imgsz=384,640`
  (renommer le dossier produit avant l'export suivant, qui l'écraserait).
  Garder cette version de `pnnx` : la suivante produit des modèles qui plantent
  (https://github.com/pnnx/pnnx/issues/293).
- Pi : `python3 -m venv --without-pip --system-site-packages ~/argos_ia/venv`, puis le
  paquet `ncnn` (aarch64, Python 3.12) téléchargé par le PC et décompressé dedans.
  OpenCV, NumPy et rclpy restent ceux du système. Dossiers des modèles dans
  `~/argos_ia/modeles`.

Script : `vitesse_detection.py` (usage en tête de fichier). Ses cadres sont ceux
d'Ultralytics à 1 px près en 384 x 640 (deux photos d'exemple). 256 x 448 ajouté ensuite.

### Vitesse (robot immobile, Nav2 à l'arrêt, aussi vite que possible)

| Modèle | 1 cœur | 2 cœurs | 3 cœurs | 4 cœurs |
|---|---|---|---|---|
| 384 x 640 | 9,1 images/s | 10,4 | 9,3 | 8,1 |
| 192 x 320 | 37,8 images/s | 43,2 | 40,0 | 33,8 |

Un seul cœur suffit : le deuxième apporte 14 %, les suivants ralentissent.

### Une personne, tête à +20°, 1 cœur, 10 images/s demandées, seuil 0,4

Part des images où elle est vue (confiance médiane) :

| Cas | 384 x 640 | 192 x 320 |
|---|---|---|
| 1 m, de face | 100 % (0,71) | 100 % (0,78) |
| 1 m, de dos | 100 % (0,64) | 100 % (0,77) |
| 1 m, de profil | 97 % (0,67) | 100 % (0,67) |
| 2 m, de dos | 100 % (0,90) | 100 % (0,85) |
| 3 m, de dos | 100 % (0,90) | 100 % (0,71) |

Hauteur de la tête, à 1 m de face : horizontale 29 % et 91 % ; +10° 100 % et 92 % ;
+20° et +30° 100 % partout.

### Pièce vide et coût

| Modèle | Fausses détections (30 s) | Retard, 95 % sous | Processeur |
|---|---|---|---|
| 384 x 640 (9,3 images/s) | 0 % des images | 149 ms | 1,04 cœur |
| 384 x 640 à 5 images/s | 0 % (15 s) | 147 ms | 0,56 cœur |
| **256 x 448** (10 images/s) | 0 % | 95 ms | 0,62 cœur |
| 192 x 320 (10 images/s) | **66 %** | 70 ms | 0,32 cœur |

192 x 320 écarté : il prend un objet immobile de la pièce pour une personne (confiance
jusqu'à 0,63, autant que de vraies détections : monter le seuil ne suffit pas).
**256 x 448 retenu** : à 1 m de profil, personne vue dans 100 % des images (0,77), retard
95 % sous 93 ms.

### Nav2 en marche (256 x 448, 1 cœur, trajets entre couloir2 et couloir4)

| | Sans détection (3 trajets) | Avec détection |
|---|---|---|
| Nav2 | 10,0 Hz | 10,0 Hz, plus long écart 122 ms |
| Détection | | 10,0 images/s, retard 95 % sous 102 ms |
| Processeur (détection), température | | 0,66 cœur, 64 °C au plus |

Les 7 trajets ont réussi. Pendant ces 45 s, une « personne » est vue dans 10 % des images
(confiance médiane 0,54, directions de -35° à +32°). Explication probable, non vérifiée :
une personne suivait le robot à distance, et deux étaient assises sur un canapé.

À retenir pour « suivre » : la caméra voit aussi des personnes que le LiDAR ne voit pas
(assises, jambes au-dessus de 16 cm). Ne suivre que quelqu'un vu par les deux : caméra,
et jambes du LiDAR dans la même direction.

À corriger avant de combiner les deux : à 3 m, la caméra place la personne à -4,4°, le
LiDAR à environ -1°. Focale en 16:9 supposée, ou tête pas tout à fait centrée.

## Essai 3 : suivre une cible avec Nav2 (simulation, 2026-12-19)

Script : `suivre_point.py` (usage en tête de fichier). Une fausse personne (deux jambes
de 10 cm vues par le LiDAR) marche, s'arrête, repart, revient vers le robot.

### Méthode retenue : l'arbre du robot, but remplacé en route

Un but à 1 m de la personne, renvoyé à Nav2 quand il a bougé de plus de 0,3 m (classe
`Suiveur`, valeurs en tête du script). Série : 10 suivis prévus, chacun suivi d'un retour à
`base` avec le même arbre, rotation limitée à 0,5 rad/s comme sur le vrai robot. Deux
n'ont pas eu lieu (destination inaccessible, remplacée depuis dans le script).

| Critère | Résultat sur 8 suivis | |
|---|---|---|
| Aucun blocage, refus ni abandon en route, au moins 100 buts remplacés | 279 remplacés, 0 problème ; 8 retours sur 8 | ✔ |
| Réponse de Nav2 en moins de 200 ms | 34 ms au plus | ✔ |
| Aucun recul ni rotation de secours | 0 (2 annulations à temps, le suivi a repris) | ✔ |
| Au plus 1 arrêt pour 10 m de marche | 9 en 99 m, de 0,5 s au plus | ✔ |
| Personne trop près : immobile en 0,7 s | 0,3 à 0,8 s | presque |
| Arrêt entre 1,0 et 1,3 m | 1,1 à 1,4 m | ✘ |
| À 0,4 m/s : médiane 1,9 m, maximum 2,5 m | 2,1 m en ligne droite ; 2,6 à 3,0 m (maximum 3,3) si le robot doit d'abord se retourner | ✘ |

- Le retard s'additionne : lissage (0,5 s), seuil de 0,3 m, recalcul du chemin 1 fois par
  seconde. Et le robot (0,5 m/s au plus) ne rattrape que 10 cm par seconde une personne à
  0,4 m/s. À 0,8 m/s, il finit à plus de 6 m.
- Personne non vue pendant 5 s : le robot s'arrête, puis reprend quand elle est revue.
- À retenir pour le rôle Suivi : annuler quand elle est trop près (se taire laisse l'ancien
  but actif) ; juger l'arrivée par la distance, car Nav2 peut annoncer « réussi » pour un
  but qu'il n'a pas encore pris en compte (`pipeline_sequence.cpp`) ; annuler dès la
  première manœuvre de secours, car un nouveau but ne l'interrompt pas
  (https://github.com/ros-navigation/navigation2/issues/6082).

### Première méthode, écartée : follow_point.xml

Script : version du commit ddacee2. Quand le suivi fonctionne :

| La personne | Distance robot-personne |
|---|---|
| marche à 0,4 m/s | environ 1,5 à 1,7 m |
| marche à 0,8 m/s (robot : 0,5 au plus) | jusqu'à 5,4 m, rattrapée à l'arrêt |
| s'arrête | environ 1,2 m |
| revient vers le robot | il ne recule pas (distance finale 0,7 à 0,9 m) |

**Le blocage vient du changement d'arbre de navigation.** Quand les essais alternaient
`follow_point.xml` et l'arbre habituel (retour à `base`), Nav2 finissait par se figer
(robot immobile, aucune erreur) ou par abandonner au départ, à partir du 2e ou 3e essai,
dans les quatre simulations lancées après nettoyage du PC. Avec `follow_point.xml` seul :
**8 suivis sur 8 sans abandon ni blocage**.

- Nav2 recrée ses liaisons internes à chaque changement d'arbre
  (`bt_action_server_impl.hpp:246-264`). Cause probable, non prouvée : un défaut de
  Fast DDS 2.14.6 bloque alors des réponses (https://github.com/eProsima/Fast-DDS/pull/6542,
  corrigé en 2.14.8 ; apt propose 2.14.7, sans ce correctif).
- Le vrai robot n'est pas touché : il garde toujours le même arbre. Le rôle Suivi ne doit
  donc pas en changer.
- Après un abandon, le contrôleur peut continuer de rouler vers l'ancien but (vu sur un
  trajet vers `base`, annoncé en échec, terminé 24 s plus tard).
- Écartés : `default_server_timeout` à 500 ms, arrêt de la mémoire partagée (aucun ne
  règle le blocage), et la relance du contrôleur à 50 Hz quand la personne est arrêtée
  (20 257 relances sans blocage ; du calcul gaspillé tout de même).
- `opennav_following` écarté : il impose l'arrêt de la détection de collision.

## Problèmes rencontrés

1. **Une surface plate prise pour une jambe** (à 38 cm devant le robot).
   Causes : coupée aux bords de la zone regardée (±20°), elle paraissait étroite ; et
   quelques points sans réponse (`inf`), dans un tour sur deux, la coupaient en deux.
   Solution : découper les objets sur ±90° et garder ceux dont le milieu est devant ;
   tolérer un trou de 3 cm dans un même objet (pas un nombre de points : l'écart entre
   deux points grandit avec la distance).
2. **Mesure qui varie de 13 cm à 1 m** (médiane 1,095 m). La personne bougeait sans doute
   encore après avoir écrit « prêt » : même place, mesure suivante à 1,025 m, stable.
   Solution : attendre 10 s avant de mesurer.
3. **Installer `python3-venv` sur le Pi aurait mis à jour le Python du système** (11
   paquets, vu en simulant avec `apt-get install -s`). Solution : environnement créé
   sans pip, `ncnn` copié depuis le PC.
4. **À 3 m, le script de l'essai 1 annonçait 2,63 m.** Il avait pris un objet étroit plus
   proche, à 17° sur la droite ; les jambes étaient bien à 3,00 m, presque en face.
   Solution : ne chercher les jambes que dans la direction donnée par la caméra.
5. **La simulation a envoyé des commandes au vrai robot** (même réseau, même domaine
   ROS). Le robot en veille s'est réveillé, s'est cru en (0, 0) et a chargé un serveur de
   Nav2 de la simulation ; il n'a pas roulé. Solution : `argos.launch.py` met la
   simulation dans le domaine 42 (le robot est sur 0), vérifié : aucun nœud visible sur le
   domaine 0. Autres terminaux : `export ROS_DOMAIN_ID=42` ; `suivre_point.py` refuse de
   démarrer sinon. Programme du robot relancé ensuite.
6. **Messages de ROS perdus sur le PC**, erreur « open_and_lock_file failed ». Le serveur
   de la page d'une simulation mal arrêtée tenait des verrous de la mémoire partagée.
   Solution : arrêter aussi `serveur_page.py`, puis `fastdds shm clean`.
7. **Nav2 coupé après 2 min** : le répartiteur, sans commande, met le robot en veille (la
   veille automatique marche). Solution : le script lui envoie « repos » à chaque phase.
