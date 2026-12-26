# Rapports de recette et de trajets

Rapports datés, écrits par des outils lancés depuis le PC, robot allumé (ils passent par
rosbridge, comme la page). Ce sont des archives : ne pas les modifier à la main.

- `<date>_<heure>.md` : [outils/recette_robot.py](../../outils/recette_robot.py). Chaque
  maillon (page, rosbridge, répartiteur, Nav2, roues, LiDAR, caméra, tête) vert ✔ ou
  rouge ✘, avec quoi faire. Sans option, aucun mouvement ; `--tete`, puis `--roues`.
- `navigation_<date>_<heure>.md` : [outils/essai_navigation.py](../../outils/essai_navigation.py).
  Série de trajets (« appel <point> », « base ») : réussite, durée, écart à l'arrivée.
  Sert à comparer deux réglages de Nav2 sur les mêmes trajets.
