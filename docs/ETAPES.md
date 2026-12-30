# Feuille de route

Mise à jour le 2026-12-30. Principe : un composant, un essai, une mesure. Peu de
fonctions nouvelles tant que le robot réel n'a pas fait ses essais longs.
Détails, problèmes et mesures de chaque étape : [JOURNAL.md](JOURNAL.md). Commandes
(simulation, vérification, robot réel) : [INSTALLATION.md](INSTALLATION.md).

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
   page (2026-12-27).

Pistes Nav2 notées, non appliquées : section [Pistes](#pistes-rien-nest-décidé),
« Navigation ».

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

## Pistes (rien n'est décidé)

Idées discutées depuis le 2026-11-15 ; seul ce qui est marqué **Fait** est fait.
Pistes d'architecture (organes, compétences, recettes) :
[ARCHITECTURE.md](ARCHITECTURE.md), « Évolution ».

### Cas d'usage

Ce qui distingue Argos des autres robots Nav2, c'est sa tête. Du plus simple au plus
ambitieux :

| # | Cas d'usage | Ce que fait le robot | S'appuie sur |
|---|---|---|---|
| 1 | « Suis-moi », puis « retourne à ta base » | Suit une personne, puis revient seul | **Fait** : rôle Suivi (2026-12-22), puis commande `base` du rôle Service |
| 2 | Ronde qui regarde | À chaque point de patrouille, la tête balaie la pièce ; la page signale ce qui a changé (porte ouverte, objet au sol, personne présente) | Patrouille + tête (rôle Observation) |
| 3 | « Trouve l'objet » | Visite les pièces une à une, cherche avec la tête, revient dire où il est | Recherche de l'objet perdu, étendue au bâtiment |
| 4 | Regard qui anticipe | La tête regarde vers où le robot va tourner, ou vers la personne qui lui parle | Tête seule ; coût faible, fort effet en démonstration |
| 5 | Objectifs écrits en phrases | « Va voir si la chambre 102 est libre » devient : aller, regarder, répondre | Interprète de texte (plus bas) |

Ordre conseillé : 2 (il réutilise presque tout l'existant), 4 comme finition, puis 3
et 5.

### Interprète de texte

- Un champ de texte sur la page, sans voix. Un nœud à part reçoit la phrase, l'état du
  robot et les commandes permises, et répond par des commandes existantes.
- C'est un client de plus, pas un état du robot : il ne fait rien de plus qu'un
  bouton. Le répartiteur ne change pas, il refuse déjà ce que l'état n'autorise pas.
- La page affiche ce qui a été compris, ou le refus. Plusieurs demandes : une commande
  après l'autre. Tests sans robot : phrase donnée, commande attendue.
- À choisir : modèle d'IA en ligne (comprend bien, demande Internet, payé à l'usage)
  ou sur le Pi (sans réseau, comprend moins, charge à mesurer) ; confirmer avant un
  déplacement (conseillé au début), car un modèle peut mal comprendre.

### Navigation

- **Regulated Pure Pursuit au lieu de MPPI.** Observé : « Optimizer fail to compute
  path » dans les passages étroits, puis manœuvres de secours. RPP suit le chemin et
  calcule beaucoup moins (bon pour le Pi), mais contourne moins bien un obstacle
  imprévu. Un bloc de `config/nav2_params.yaml`, seulement si le besoin se confirme.
- **Démarrage de la navigation au premier placement** (`autostart: false`, puis
  STARTUP par le répartiteur) : plus de délai de 5 min ni de bouton « Redémarrer la
  navigation » à presser.
- **Exploration automatique** (paquets du type `m-explore`, Jazzy non vérifié) :
  reportée, pour garder le débogage simple.
- **Passages étroits.** Le robot s'arrête quand le passage se resserre, même deux fois
  plus large que lui. Idée : capteurs de proximité sur un ESP32, pour avancer là où le
  LiDAR juge l'espace trop juste.

### Vision plus rapide

Aujourd'hui : YOLO26n et OSNet avec ncnn sur le processeur du Pi, 10 images/s. Si
le besoin augmente : accélérateur (Hailo, OAK-D), image réduite (320 x 320) et INT8,
ou détection espacée avec un traceur OpenCV entre deux détections. Chaque
optimisation est mesurée seule sur le Pi (`outils/mesure_processeur.py`).

### Page web

Pour plus tard : se désabonner de `/odom` et `/map` quand l'onglet est caché, et
envoyer une image réduite au téléphone.
