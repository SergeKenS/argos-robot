# Processeur du robot : mesures

But : chaque optimisation est mesurée avant et après, dans les mêmes conditions.
Une ligne par mesure, ajoutée par le script (ne pas mesurer à la main) :
```
python outils/mesure_processeur.py repos navigation manuel --note "changement essayé"
```

Situations (toujours les mêmes) :
- **repos** : robot placé, en veille, immobile ; 30 s.
- **navigation** : un tour de tous les points de la carte, puis la base.
- **manuel** : rôle Manuel, flux de la caméra regardé, robot immobile ; 30 s.
Dans les trois, une page est simulée (santé et état écoutés).

Lecture : **Total** = part du Pi entier (4 cœurs). Les colonnes suivantes sont en
% d'UN cœur (100 = un cœur plein). Page = rosbridge + serveur de la page ;
Autres = ROS 2, système, SSH. Version = commit du code sur le Pi.

| Date | Version | Situation | Durée | Total | Nav2 | Répartiteur | Roues | LiDAR | Tête | Caméra | Page | SLAM | Autres | Temp. | Changement essayé |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 2026-12-03 | 6102c9b | repos | 30 s | **19.0 %** | 35 | 12 | 5 | 4 | 0 | 0 | 8 | 0 | 13 | 57 °C | état de départ (contour réel) |
| 2026-12-03 | 6102c9b | navigation | 120 s | **29.3 %** | 48 | 42 | 7 | 4 | 0 | 0 | 8 | 0 | 9 | 59 °C | état de départ (contour réel) |
| 2026-12-03 | 6102c9b | manuel | 30 s | **20.6 %** | 37 | 13 | 5 | 4 | 0 | 2 | 8 | 0 | 14 | 58 °C | état de départ (contour réel) |
| 2026-12-05 | 49da338 | repos | 30 s | **17.6 %** | 34 | 12 | 6 | 3 | 0 | 0 | 7 | 0 | 8 | 55 °C | page sans carte des obstacles (référence) |
| 2026-12-05 | 49da338 | repos | 30 s | **18.0 %** | 34 | 12 | 6 | 3 | 0 | 0 | 8 | 0 | 8 | 55 °C | page avec carte des obstacles (1 envoi / 2 s) |
