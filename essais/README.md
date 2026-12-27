# Essais

Essais composant par composant, avant et pendant l'intégration dans le robot. Chaque
dossier décrit le matériel, les mesures et les problèmes rencontrés (symptôme,
diagnostic, cause, solution).

| Dossier | Composant | Résultat clé | État |
|---|---|---|---|
| [raspberry](raspberry/README.md) | Raspberry Pi 5 8 Go, Ubuntu Server 24.04, ROS 2 Jazzy | Installé sans écran ni lecteur microSD ; démarrage automatique (service `argos`) | Terminé, en service |
| [alimentation](alimentation/README.md) | Batterie 3S, convertisseur 12 V vers 5 V 5 A | Pi jamais sous 4,999 V en charge réelle ; ports USB débloqués (`PSU_MAX_CURRENT`) | En service ; autonomie à mesurer |
| [moteurs](moteurs/README.md) | Carte Yahboom YB-ESF01, moteurs 520 à encodeur | Protocole décodé, rodage, régulateur réglé ; nœud `pont_moteurs` | Terminé |
| [tourelle](tourelle/README.md) | Tête caméra à deux servos, ESP32 | Croquis `suivi_fluide` : 500 ordres/s au lieu de 25 ; image diffusée pour 0,6 % d'un cœur | Terminé, intégré (nœuds `tourelle` et `camera`) |
| [lidar](lidar/README.md) | RPLIDAR C1 | Pilote corrigé (arrêt réel), position mesurée, première carte de la maison | Terminé ; SLAM surestime les rotations de 2,3 % (ouvert) |
| [appli](appli/README.md) | Page web, conduite manuelle (banc) | Comportement de conduite repris par le rôle Manuel | Terminé, banc retiré |
| [navigation](navigation/README.md) | Nav2 sur le vrai robot | Appel, base, patrouille ; 21 trajets sur 21 (2026-12-03) | En service ; problèmes ouverts listés |
| [refonte_interface](refonte_interface/README.md) | Page et répartiteur | Commandes avec réponse, santé du robot ; 100 tests sans ROS, 22 scénarios navigateur | Terminé |
| [processeur](processeur/MESURES.md) | Charge du Pi | Mesure avant et après chaque optimisation ; veille à 3,1 % du Pi | Outil, une ligne par mesure |
| [recettes](recettes/README.md) | Rapports générés | Recette du robot verte le 2026-12-20 | Archives |
| [architecture](architecture/README.md) | Non-régression en simulation | 25 vérifications sur 25 (2026-11-13) ; carte `maison_sim` depuis le 2026-12-26 | Outil |
| [suivi_corps](suivi_corps/README.md) | Tête et corps ensemble, objet vert | Retard équivalent de la tête ramené de 253 à 64 ms | Clos, remplacé par le suivi d'une personne |
| [suivi_personne](suivi_personne/README.md) | Suivre une personne sans carte (YOLO26n, OSNet, LiDAR, Nav2) | Validé sur le campus de l'UQAM le 2026-12-22 | Validé ; passants (étape 9) à faire |
