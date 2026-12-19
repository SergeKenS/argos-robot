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
2. Points du LiDAR sur une cheville de 10 cm (calcul, 0,72° entre deux mesures) :
   8 à 1 m, 4 à 2 m, 2 ou 3 à 3 m. Suivre entre 1 et 2 m.
3. De près, la caméra ne voit que les jambes : lever la tête du robot.
4. Nav2 voit la personne comme un obstacle : à vérifier en simulation.
5. Cible perdue (coin, porte) ou confondue avec une autre personne : le plus difficile.
6. Licence : YOLO (Ultralytics) est en AGPL, le dépôt en MIT. À trancher avant de l'intégrer.

## Étapes

| # | Essai | Réussi quand | État |
|---|---|---|---|
| 1 | Distance d'une personne par le LiDAR, contre un mètre ruban | moins de 10 cm d'erreur entre 1 et 2 m | à faire |
| 2 | Vitesse de détection sur le Pi, Nav2 en marche | à fixer avant l'essai | à faire |
| 3 | `follow_point.xml` en simulation | suit un point mobile sans se bloquer | à faire |
| 4 | Rôle Suivi (`roles/suivi.py`) et ses tests | | après 1 à 3 |
