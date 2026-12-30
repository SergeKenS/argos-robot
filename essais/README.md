# Essais

Essais composant par composant, avant et pendant l'intégration dans le robot. Chaque
dossier décrit le matériel, les mesures et les problèmes rencontrés (symptôme,
diagnostic, cause, solution).

| Dossier | Composant | Résultat clé | État | Critère de réussite |
|---|---|---|---|---|
| [raspberry](raspberry/README.md) | Raspberry Pi 5 8 Go, Ubuntu Server 24.04, ROS 2 Jazzy | Installé sans écran ni lecteur microSD ; démarrage automatique (service `argos`) | Terminé, en service | `ros2 topic list` du Pi vu depuis le PC ✔ |
| [alimentation](alimentation/README.md) | Batterie 3S, convertisseur 12 V vers 5 V 5 A | Pi jamais sous 4,999 V en charge réelle ; ports USB débloqués (`PSU_MAX_CURRENT`) | En service ; autonomie à mesurer | Pi, LiDAR et moteurs sans redémarrage du Pi ✔ ; l'arrêt d'urgence coupe les moteurs (à faire) |
| [moteurs](moteurs/README.md) | Carte Yahboom YB-ESF01, moteurs 520 à encodeur | Protocole décodé, rodage, régulateur réglé ; nœud `pont_moteurs` | Terminé | `cmd_vel` obéi ✔, `/odom` juste à 5 % sur 1 m au sol ✔ |
| [tourelle](tourelle/README.md) | Tête caméra à deux servos, ESP32 | Croquis `suivi_fluide` : 500 ordres/s au lieu de 25 ; image diffusée pour 0,6 % d'un cœur | Terminé, intégré (nœuds `tourelle` et `camera`) | Suivi validé à la main, mesures dans le README ✔ |
| [lidar](lidar/README.md) | RPLIDAR C1 | Pilote corrigé (arrêt réel), position mesurée, première carte de la maison | Terminé ; SLAM surestime les rotations de 2,3 % (ouvert) | `/scan` affiché dans RViz sur le PC ✔ |
| [navigation](navigation/README.md) | Nav2 sur le vrai robot | Appel, base, patrouille ; 21 trajets sur 21 (2026-12-03) | En service ; problèmes ouverts listés |  |
| [processeur](processeur/MESURES.md) | Charge du Pi | Mesure avant et après chaque optimisation ; veille à 3,1 % du Pi | Outil, une ligne par mesure |  |
| [recettes](recettes/README.md) | Rapports générés | Dernière recette du robot verte le 2026-12-26 | Archives |  |
| [architecture](architecture/README.md) | Non-régression en simulation | 16 vérifications sur 16 sur `maison_sim` (2026-12-26) | Outil |  |
| [suivi_corps](suivi_corps/README.md) | Tête et corps ensemble, objet vert | Retard équivalent de la tête ramené de 253 à 64 ms | Clos, remplacé par le suivi d'une personne | Le robot cherche, suit et rejoint l'objet vert, de façon fluide |
| [suivi_personne](suivi_personne/README.md) | Suivre une personne sans carte (YOLO26n, OSNet, LiDAR, Nav2) | Validé sur le campus de l'UQAM le 2026-12-22 | Validé ; passants (étape 9) à faire |  |
