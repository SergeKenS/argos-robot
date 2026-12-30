# Feuille de route

Mise à jour le 2026-12-30. Principe : un composant, un essai, une mesure. Peu de
fonctions nouvelles tant que le robot réel n'a pas fait ses essais longs.
Détails, problèmes et mesures de chaque étape : [JOURNAL.md](JOURNAL.md).

| Phase | Contenu | État |
|---|---|---|
| 0. Simulation | Clavier, SLAM, Nav2, points nommés, répartiteur à 3 modes, page web (TurtleBot3 dans Gazebo, remplacé le 2026-12-26 par le jumeau d'Argos) | Fait (2026-10 et 2026-11) |
| 1. Base logicielle | Répartiteur en rôles, tests automatiques, application web, rôle Manuel, commandes avec réponse | Fait (2026-11-13 à 2026-12-03), sauf la protection de la page ; vérification aussi sur GitHub à chaque envoi (2026-12-30) |
| 2. Essais par composant | Tourelle, Pi 5, LiDAR, moteurs, tête et corps, alimentation | Composants validés un par un, puis tous ensemble sur batterie (2026-12-01) ; reste l'alimentation définitive |
| 3. Robot réel | Assemblage, pilotes, étapes 1 à 6 refaites sur le vrai robot | Intégré (2026-12-02) : appel, retour à la base, patrouille, Manuel, cartographie ; 21 trajets sur 21 (2026-12-03) ; démarrage automatique (2026-12-05) ; recette du robot VERTE (2026-12-20) ; reste : essais longs, autonomie |
| 4. Tête | Tourelle sur le robot, nœud « regard », rôle Suivi | Fait : suivi d'une personne validé sur le campus (2026-12-22) ; image de la caméra sur la page, seulement quand quelqu'un regarde |
| 5. Supervision | Supervision à distance, rôle Observation | À venir |

## Phase 1 : reste à faire

1. **Protéger la page** : mot de passe, rosbridge limité au réseau local. Aujourd'hui,
   toute personne sur le réseau peut piloter le robot. À faire avant tout usage hors
   d'un réseau de confiance, et avant d'ouvrir l'accès de la phase 5.
2. Retirer `smoother_server`, relevé comme inutilisé (`launch/autonomie.launch.py` et
   `argos_mission/cycle_de_vie.py`).
3. Vérifier à la main : Ctrl+C pendant un trajet (seul point du scénario de
   non-régression du 2026-11-13 non automatisé).

## Phase 2 : reste à faire (`essais/alimentation/`)

1. Câblage définitif : fusible, interrupteur général, connecteurs Wago.
2. Arrêt d'urgence qui coupe les moteurs.
3. Mesure de la batterie (tension et courant, capteur INA226 à acheter) : alerte sur
   la page vers 10,5 V, arrêt propre avant 9 V.
4. LiDAR : comprendre pourquoi SLAM Toolbox surestime les rotations de 2,3 %
   (`essais/lidar/README.md`).

## Phase 3 : reste à faire

1. **Essais longs** : patrouilles répétées, sur batterie, avec mesures (trajets
   réussis, processeur, température).
2. **Autonomie de la batterie** : même principe que les mesures du processeur
   (situations fixes, avant et après), dès que le capteur INA226 est là.
3. Aligner l'accélération du lisseur de vitesse de Nav2 (2,5 m/s², valeur
   d'origine de Nav2 dans `nav2_params.yaml`) sur la rampe du robot (0,4 m/s², `base.yaml`).
4. Points écrits mais jamais vérifiés sur le robot (voir JOURNAL.md) :
   - « Compléter la carte » (commande `completer`) ;
   - message « Obstacles mémorisés effacés » après un placement ;
   - roues bloquées à la main (le patinage, lui, est vérifié) ;
   - tête libre à la main en veille ;
   - garde LiDAR du Manuel en simulation.
5. Problèmes ouverts : obstacle plus bas que le LiDAR invisible
   (`essais/navigation/README.md`, problème 6). La couche des obstacles de Nav2 sur
   la carte de la page, qui tournait avec le robot (problème 10), est retirée de la
   page (2026-12-27, décision de l'utilisateur).

Pistes notées, non appliquées : contrôleur Regulated Pure Pursuit, démarrage
automatique de la navigation au premier placement, exploration automatique
(JOURNAL.md, « Pistes Nav2 notées »).

## Phase 4 : limites connues

Suivi validé : on n'y revient que si le terrain montre une limite. Pistes connues :
reprise lente dans la pénombre ; passants qui coupent la route (étape 9 de
`essais/suivi_personne/README.md`) ; vitesse de suivi (0,7 m/s) inférieure à la
marche d'une personne.

## Phase 5 : supervision à distance, rôle Observation

Le robot reste autonome et n'en dépend jamais. Le superviseur est une personne ou un
programme, par séances.

1. Accès : SSH vers le Pi et page protégée (phase 1, point 1).
2. Tâches : surveiller une patrouille (journal, une photo de temps en temps),
   identifier un objet inconnu, régler et mesurer.
3. Ce qui revient souvent devient un rôle (ex. Observation) qui tourne sur le robot.

Limite : le superviseur décide en secondes, pas en millisecondes. Il donne des
objectifs, Nav2 conduit : jamais de pilotage direct des moteurs.

## Commandes courantes

Depuis la racine du dépôt. Vérifier le code (Windows ou Ubuntu, sans robot ; obligatoire
avant chaque commit) :
```
pip install pytest flake8 playwright websockets pyyaml pillow numpy pyserial opencv-python
python outils/verifier.py
```
Montrer la page sans robot : `python src/argos_web/test/robot_factice.py`, puis
http://localhost:8080.

Simulation (PC Ubuntu, dépôt cloné dans `~/Documents/Projet/argos_ws`) :
```
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install && source install/setup.bash
ros2 launch argos_mission argos.launch.py       # jumeau d'Argos, maison simulée, carte maison_sim
```
La simulation tourne dans le domaine ROS 42 : dans tout autre terminal qui lui parle,
`export ROS_DOMAIN_ID=42` (la page web n'a besoin de rien).

Vrai robot (depuis le PC, robot allumé, joint à `argos-pi.local` ; les trois
derniers outils acceptent `--hote <adresse_du_pi>`) :
```
python outils/deployer.py                      # vérifie, envoie la branche, recompile, relance (carte maison)
python outils/recette_robot.py --tete          # puis --tete --roues, robot dégagé
python outils/essai_navigation.py --tours 2 --note "réglage essayé"        # robot placé, il ROULE
python outils/mesure_processeur.py repos navigation manuel --note "changement essayé"
```
Rapports : `essais/recettes/` (recettes, trajets) et `essais/processeur/MESURES.md`.
Sur le Pi (SSH) : `bash deploiement/nav.sh stop` ou `start` (passe par le service
`argos` s'il est installé).

## Autres documents

- [JOURNAL.md](JOURNAL.md) : journal technique (étapes réalisées, problèmes, mesures).
- [ARCHITECTURE.md](ARCHITECTURE.md) : organisation du code.
- [PISTES.md](PISTES.md) : idées pour la suite, rien n'y est décidé.
- [INSTALLATION.md](INSTALLATION.md) : installer le poste de développement.
