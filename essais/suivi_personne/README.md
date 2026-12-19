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

| | `follow_point.xml` (à essayer en premier) | `opennav_following` (1.3.14, par apt) |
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
3. De près, la caméra ne voit que les jambes : lever la tête du robot.
4. Nav2 voit la personne comme un obstacle : à vérifier en simulation.
5. Cible perdue (coin, porte) ou confondue avec une autre personne : le plus difficile.
6. Licence : YOLO (Ultralytics) est en AGPL, le dépôt en MIT. Accepté (2026-12-19) si
   YOLO est le meilleur choix : le code du robot reste ouvert.

## Étapes

| # | Essai | Réussi quand | État |
|---|---|---|---|
| 1 | Distance d'une personne par le LiDAR, contre un mètre ruban | moins de 10 cm d'erreur entre 1 et 2 m | ✔ (2026-12-19), immobile et en marchant sur place |
| 2 | Vitesse de détection sur le Pi, Nav2 en marche | au moins 5 images/s, Nav2 tient ses 10 Hz, Pi sous 80 °C | à faire |
| 3 | `follow_point.xml` en simulation | suit un point mobile sans se bloquer | à faire |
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
