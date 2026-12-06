# Processeur du robot : mesures

But : chaque optimisation est mesurée avant et après, dans les mêmes conditions.
Une ligne par mesure, ajoutée par le script (ne pas mesurer à la main) :
```
python outils/mesure_processeur.py repos navigation manuel --note "changement essayé"
```

Situations (toujours les mêmes) :
- **repos** : robot placé, au repos (état REPOS), immobile ; 30 s. Avant le
  2026-12-05, cet état s'appelait « veille ».
- **navigation** : un tour de tous les points de la carte, puis la base.
- **manuel** : rôle Manuel, flux de la caméra regardé, robot immobile ; 30 s.
- **veille** (depuis le 2026-12-05) : commande « veille » (Nav2 en pause, LiDAR
  arrêté) ; 30 s. Ne pas mesurer juste après un placement (Nav2 démarre encore).
Dans tous les cas, une page est simulée (santé et état écoutés).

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
| 2026-12-05 | feb50ab | repos | 30 s | **16.2 %** | 34 | 12 | 7 | 2 | 0 | 0 | 9 | 0 | 0 | 55 °C | référence pour la veille |
| 2026-12-05 | feb50ab | veille | 30 s | **9.6 %** | 8 | 12 | 6 | 2 | 0 | 0 | 7 | 0 | 2 | 55 °C | veille : Nav2 en pause, LiDAR toujours actif (pilote) |
| 2026-12-05 | feb50ab | veille | 30 s | **5.9 %** | 5 | 9 | 5 | 0 | 0 | 0 | 0 | 0 | 4 | 53 °C | veille : Nav2 en pause, LiDAR arrêté (pilote corrigé) |
| 2026-12-05 | c67383b | veille | 30 s | **7.0 %** | 6 | 9 | 7 | 0 | 0 | 0 | 7 | 0 | 0 | 53 °C | veille : avant cadences réduites (référence) |
| 2026-12-05 | 393b114 | veille | 30 s | **11.9 %** | 20 | 11 | 6 | 1 | 0 | 1 | 6 | 0 | 1 | 54 °C | mesure ratée : prise juste après le placement, Nav2 encore en démarrage |
| 2026-12-05 | 393b114 | veille | 30 s | **2.4 %** | 2 | 2 | 3 | 0 | 0 | 0 | 1 | 0 | 1 | 54 °C | veille : roues à 2 Hz, répartiteur espacé |
| 2026-12-05 | d83693f | veille | 30 s | **3.1 %** | 2 | 2 | 2 | 0 | 0 | 0 | 1 | 0 | 5 | 50 °C | veille : servos relâchés, carte moteurs silencieuse |
