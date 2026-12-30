# Architecture

Organisation du code d'Argos, et raisons des choix. Feuille de route :
[ETAPES.md](ETAPES.md). Idées non décidées : [PISTES.md](PISTES.md).

But : ajouter une fonction du robot (un rôle) sans toucher aux autres, et tester sa
logique sans robot ni simulation.

## Trois niveaux

Chaque niveau fonctionne sans celui du dessus.

```
3. Supervision : une personne sur la page web, ou un programme distant (script, SSH)
      donne des objectifs, lit le journal, regarde la caméra
            |  /argos/commande              ^  /argos/etat, /argos/journal, /argos/points,
            |  (texte, ou {id, texte})      |  /argos/reponse (par commande), /argos/sante
            v                               |
2. Raspberry Pi 5 : autonomie
      Répartiteur -> rôle actif -> Nav2, SLAM Toolbox
      nœud « regard » (argos_vision) : vision et tête pendant un suivi
            |  cmd_vel, angles visés de la tête   ^  odométrie, angles de la tête
            v                                     |
1. Microcontrôleurs : temps réel
      carte moteurs Yahboom (roues, encodeurs), ESP32 de la tête (deux servos)
```

Le robot ne dépend pas du niveau 3 : sans page ouverte ni programme distant, il
finit sa mission, repasse au repos, puis en veille s'il est placé sur la carte. Un
suivi lancé ne dépend pas non plus de la page.

## Vocabulaire

- **Rôle** : un mode du robot, un comportement complet. Un seul actif à la fois :
  Service (appel, base, patrouille), Cartographie, Manuel, Suivi.
- **Repos** (`REPOS`) : aucun rôle actif, robot immobile et prêt. État au démarrage.
- **Veille** (`VEILLE`) : repos économe, après 2 min au repos sans commande (robot
  placé) ou par la commande `veille` : Nav2 en pause (AMCL garde la position), LiDAR
  arrêté, servos de la tête relâchés, odométrie et boucle du répartiteur ralenties.
  Toute commande sauf `actualiser`, `veille`, `redemarrer` et `eteindre` réveille le
  robot (quelques secondes) avant de s'exécuter.
- **Outils du robot** : ce que le répartiteur offre aux rôles (aller à un point,
  annuler, conduire, viser avec la tête, signaler, cartes et points, SLAM, Nav2 sans
  carte). Écrits une fois.
- **Compétence** : savoir-faire réutilisable par plusieurs rôles (`competences/`).

## Paquets

| Paquet | Contenu | Où il tourne |
|---|---|---|
| `argos_mission` | Répartiteur, rôles et compétences, lancements (`autonomie.launch.py` commun, `argos.launch.py` simulation, `robot.launch.py` robot réel), paramètres Nav2 | PC (simulation), Pi |
| `argos_web` | Page web (rosbridge + serveur HTTP, port 8080) | PC, Pi |
| `argos_base` | Pilotes du robot réel : `pont_moteurs` (carte moteurs : `cmd_vel` vers les roues, encodeurs vers `/odom` et `odom -> base_link`, chien de garde, roues bloquées ou qui patinent), `tourelle` (tête), `camera` (flux MJPEG lu par la page et par le regard) | Pi seulement |
| `argos_vision` | Nœud `regard` : détection YOLO26n et reconnaissance OSNet (ncnn), la tête garde la personne au centre ; actif seulement pendant un suivi ; publie `/argos/regard/cible` (format : `cible.py`) | Pi seulement |
| `argos_simulation` | Jumeau d'Argos dans Gazebo (modèle, pont ROS-Gazebo), personne simulée (mannequin), banc de mesure du suivi (`ros2 run argos_simulation essai <parcours>`) | PC seulement |

`argos_base` est le niveau 1 vu par ROS : il remplace ce que Gazebo fournit en
simulation (`cmd_vel`, `/odom` ; le LiDAR a son pilote, `sllidar_ros2`). Partout, la
logique sans ROS est à part et testée seule (ex. `carte_yahboom.py`, `cinematique.py`).
Moteurs : [essais/moteurs/README.md](../essais/moteurs/README.md).

## Arborescence

```
src/                     chaque paquet : code, config/, test/ (sans ROS)
├── argos_base/          pont_moteurs.py, carte_yahboom.py, cinematique.py, blocage.py,
│                        tourelle.py, liaison_tourelle.py, camera.py
├── argos_mission/       repartiteur.py et ses modules (tableau ci-dessous),
│                        roles/, competences/, launch/, config/ (nav2_params,
│                        nav2_robot, nav2_suivi, slam_robot, garde_manuel)
├── argos_vision/        regard.py (nœud) ; sans ROS : analyse.py, cible.py, visee.py,
│                        bonne_personne.py, geometrie.py, detecteur.py, empreinte.py, flux.py
├── argos_simulation/    essai.py, parcours.py, vue.py, bilan.py, modeles/ (argos, mannequin)
└── argos_web/
    ├── serveur_page.py  sert web/ (port 8080) tel quel, sans compilation
    ├── web/             index.html, style.css, app.js (onglets, menu, panneau visible)
    │                    noyau/ (liaison.js, seul à utiliser ROSLIB ; robot.js ; commandes.js)
    │                    panneaux/ (un fichier par rôle), ui/, outils/, polices/ (hors ligne)
    └── test/            robot_factice.py (vrai code du robot sans ROS), test_page.py (navigateur)

outils/     verifier.py (tous les tests sans robot), deployer.py (sauvegarde les cartes
            du Pi, installe la branche, relance), recette_robot.py (vrai robot, rapport
            dans essais/recettes/), essai_navigation.py, mesure_processeur.py
maps/       carte de la simulation (maison_sim) et ses points
firmware/   programme de l'ESP32 de la tête (tourelle/suivi_fluide/)
deploiement/  démarrage du robot sur le Pi (service systemd, nav.sh, correctif du LiDAR)
essais/     essais composant par composant, avec mesures et problèmes résolus
```

Les cartes du robot réel sont des données, pas du code : `~/argos_cartes` sur le Pi
(argument `dossier_cartes` de `robot.launch.py`), hors du dépôt.

Retirés le 2026-12-26 (dernière version : commit 19d3b40) : le TurtleBot3, le monde
entrepôt, la carte `arene` et le banc 2D du suivi (`essais/suivi_personne/suiveur.py`,
décision reprise dans `competences/suivre.py`). La simulation lance toujours le jumeau
d'Argos dans la petite maison (`argos.launch.py`, carte `maison_sim`).

## Fichiers de `argos_mission`

| Fichier | Ce qu'il fait | ROS |
|---|---|---|
| `repartiteur.py` | Nœud : reçoit les commandes, les aiguille, publie l'état ; fournit les outils du robot | oui |
| `protocole.py` | Format des commandes et des réponses, file, péremption | non |
| `roles/__init__.py` | Le modèle commun `Role` et ses règles | non |
| `roles/service.py` | Appel, base, patrouille, échec | non |
| `roles/cartographie.py` | Nouvelle carte, ou carte actuelle complétée : enregistrer ou abandonner | non |
| `roles/manuel.py` | Conduite depuis la page (libre ou avec LiDAR), aligner le corps sur la tête | non |
| `roles/suivi.py` | Suivre une personne : choix sur la page, surveillance du regard, arrêt au moindre doute | non |
| `competences/suivre.py` | Où aller pour suivre la personne (avancer, reculer, planifier, chercher, pivoter, s'arrêter), sans carte | non |
| `competences/nav_libre.py` | Nav2 sans carte (planificateur du suivi, contrôleur), piloté sans attendre ; réception de `/argos/regard/cible` ; prêté au rôle Suivi | oui |
| `cartes.py` | Cartes, points nommés, patrouille, fichiers YAML | non |
| `cycle_de_vie.py` | Démarrer et arrêter Nav2 et SLAM Toolbox ; pause de Nav2 et arrêt du LiDAR pour la veille | oui |
| `sante.py` | Santé pour la page : lit l'état du répartiteur, mesure la localisation, état de Nav2 | oui |
| `localisation.py` | Part des points du LiDAR sur les murs (témoin Localisation) | non |
| `processeur.py` | Charge et température du Pi | non |
| `systeme.py` | Redémarrer le programme (service `argos`), éteindre le Pi | non |

`test_repartiteur.py` exécute le vrai `repartiteur.py` avec un faux ROS ;
`test_suivi.py` exerce le rôle Suivi avec un faux `nav_libre`.

## Commandes

Texte sur `/argos/commande`, premier mot en tête. Listes tirées de `repartiteur.py`
et de `roles/*.py`.

| Commande | Traitée par |
|---|---|
| `repos`, `veille`, `reveiller` | Répartiteur (arrêt du rôle actif, veille, réveil seul) |
| `redemarrer`, `eteindre` | Répartiteur, via `systeme.py` (programme, Pi) |
| `ajouter <nom> [<x> <y> [<theta>]]`, `supprimer <nom>`, `definir_patrouille <nom>...` | Répartiteur (points, patrouille) |
| `carte <nom>`, `placer <x> <y> <theta>`, `redemarrer_navigation`, `actualiser` | Répartiteur (carte, position, Nav2, republication) |
| `appel <point>`, `base`, `patrouille` | Service |
| `cartographier`, `completer`, `enregistrer [<nom>]`, `abandonner` | Cartographie |
| `manuel`, `manuel libre`, `manuel lidar`, `aligner` | Manuel |
| `suivre`, `choisir <numéro>` | Suivi |

États publiés sur `/argos/etat` : `REPOS`, `VEILLE`, `APPEL <point>`,
`PATROUILLE <point>`, `ECHEC <point>`, `CARTOGRAPHIE`, `CARTOGRAPHIE <carte>`,
`MANUEL`, `MANUEL lidar`, `SUIVI choix`, `SUIVI`.

## Contrat d'un rôle

Une classe qui hérite de `Role` (`roles/__init__.py`) :

| Élément | Rôle |
|---|---|
| `commandes` | Les commandes qu'il comprend (premier mot) |
| `entrees` | Celles qui le démarrent quand il n'est pas actif |
| `exclusive` | Message de refus s'il bloque tout le reste tant qu'il dure, même `repos` (Cartographie), sinon `None` |
| `entrer()` | Démarrer. `False` si impossible : le robot reste au repos |
| `commande(mots)` | Traiter une de ses commandes |
| `fin_de_tache(resultat)` | Nav2 a fini le trajet : `'reussi'`, `'echec'` ou `'annule'` |
| `points_modifies()` | Les points ou la patrouille ont changé |
| `conduite(avance, rotation)` | Ordre de conduite venu de la page (utilisé par Manuel) |
| `tic()` | Appelé environ 10 fois par seconde tant qu'il est actif |
| `sortir()` | S'arrêter proprement |
| `etat()` | Texte publié sur `/argos/etat`. `None` = il a fini, retour au repos |

Règles :
1. Un rôle ne connaît pas les autres et n'importe pas ROS. Il n'utilise que les
   outils du robot.
2. Seul le répartiteur passe de l'un à l'autre, toujours par `sortir()`.
3. Les réceptions de messages notent, la boucle principale agit (imposé par
   BasicNavigator).
4. Ce qui est lent ou lourd (vision, IA) tourne dans un nœud ROS séparé, actif au
   besoin. Le rôle dirige, il ne calcule pas.
5. Ajouter un rôle = un fichier + une ligne dans `ROLES` (`repartiteur.py`) + ses
   tests. Plus un panneau dans `src/argos_web/web/panneaux/` et une entrée dans
   `PANNEAUX` (`app.js`) s'il a des boutons.

## Aiguillage d'une commande

1. Un rôle exclusif est actif et la commande n'est pas à lui (ni `actualiser`) : refus.
2. `repos` : quitter le rôle actif ; `veille` : le quitter et mettre le robot en veille.
3. Commande commune : outil du répartiteur (nombre de mots vérifié).
4. Sinon, le rôle qui comprend la commande. S'il n'est pas actif, on quitte l'actif
   et on entre dans celui-ci, à condition que la commande soit une de ses `entrees`.
5. Après chaque action : si le rôle actif n'a plus d'état, retour au repos ; puis
   l'état est publié s'il a changé.

Côté page, chaque panneau est une section `data-panneau` ; `app.js` n'affiche que
celui choisi et bascule sur celui du rôle actif quand l'état change.

## Réponse à chaque commande

Format dans `protocole.py`. La page envoie `{"id", "texte"}` sur `/argos/commande`
(le texte seul reste accepté, sans réponse : terminal, scripts). Le répartiteur
range la commande dans une file (50 au plus), répond `recu` aussitôt, puis `ok`,
`refus` ou `erreur` avec un texte, sur `/argos/reponse`. Le statut vient des messages
signalés pendant le traitement : un rôle n'a rien de spécial à faire. `repos` et
`veille` passent devant et annulent les commandes en attente, sauf `actualiser` et
les modifications de points (`ajouter`, `supprimer`, `definir_patrouille`) ; une
commande restée plus de 10 s dans la file est refusée (périmée), sauf `actualiser`,
`repos` et `veille`. `placer x y θ` ne répond qu'une fois la position reprise par AMCL.

Santé (`/argos/sante`, JSON, une fois par seconde, seulement si quelqu'un écoute) :
rôle, commande en cours, navigation, placé, roues (odométrie fraîche), LiDAR (scan
frais), tête (ok / muette / absente, d'après `/argos/tete/etat` du nœud tourelle),
veille, file, localisation (% des points du LiDAR sur les murs), processeur et
température du Pi.

## La tête : qui la commande

La tête est indépendante des roues. Le nœud `tourelle` obéit au dernier ordre reçu
sur `/argos/tete/viser` (angles) ou `/argos/tete/vitesse`, sans arbitrage. Trois
sources aujourd'hui :
- la page : panneau Manuel (en `MANUEL` seulement) et bloc Caméra du panneau Service
  (hors suivi et hors veille) ;
- le rôle Manuel, pour `aligner` (outil `viser_tete` du répartiteur) ;
- le nœud `regard`, pendant un suivi, jusqu'à 20 fois par seconde quand il a une cible.

Pendant un suivi, la page ne commande plus la tête : le panneau Suivi ne la pilote
pas, et le bloc Caméra du panneau Service la relâche et désactive ses boutons
(`service.js`). Cet arbitrage est fait par la page, pas par le robot : un autre client
(terminal, script) peut encore publier sur `/argos/tete/*`. Aucun arbitre côté robot
(« organes », plus bas) n'est écrit.

## Suivi d'une personne : branchement

Validé sur le campus le 2026-12-22 (`essais/suivi_personne/README.md`).
- Le rôle Suivi publie `SUIVI choix`, ce qui réveille le nœud `regard` : il lit le
  flux du nœud `camera` (pas de topic image), garde la personne au centre avec la
  tête et publie les personnes vues et la cible sur `/argos/regard/cible`.
- La page affiche les personnes numérotées ; `choisir <numéro>` part vers le regard
  par `/argos/regard/designer`.
- Toutes les 0,2 s, `competences/suivre.py` décide où aller ; `nav_libre.py` le fait
  faire par Nav2 sans carte, dans le repère des roues (`odom`) : ni carte ni
  placement requis.
- Nav2 est en deux groupes (`autonomie.launch.py`) : la conduite (contrôleur,
  lisseur, anti-collision), active dès le lancement, commune aux trajets et au suivi ;
  les trajets, qui attendent le placement. Le suivi ajoute son propre planificateur
  (`/suivi/planner_server`, `nav2_suivi.yaml`), à l'arrêt tant qu'on ne suit personne.
- Le suivi s'arrête seul, robot freiné : personne perdue, regard muet ou en panne,
  aucune personne choisie dans les 60 s.

En simulation, il n'y a ni caméra ni regard : `argos_simulation/essai.py` publie une
cible à partir de la vérité de Gazebo, avec retard, bruit et champ de vision.

## Décisions revues (et pourquoi)

- **Pas de commande `activer <rôle>`.** Une commande démarre elle-même son rôle
  (`appel alpha` démarre Service). Un seul message au lieu de deux, et rien ne change
  pour la page ni pour un autre client.
- **`/argos/etat` garde un format texte simple.** Le changer obligeait à modifier la
  page et le répartiteur d'un coup, sans pouvoir tester l'un sans l'autre.
- **Les rôles n'importent pas ROS.** Avant, toute la logique vivait dans un nœud de
  487 lignes, testable seulement en simulation : chaque changement demandait de
  relancer Gazebo. C'était la dette la plus coûteuse.
- **`ECHEC` appartient à Service**, pas au robot entier.
- **Les points et la patrouille restent des outils communs** (pas un réglage de
  Service) : la page les modifie au repos, et d'autres rôles pourront s'en servir.
- **Aucune attente sans limite dans le répartiteur** : délai et message d'erreur
  pour toute attente d'un autre nœud (voir « Problèmes rencontrés »).

Points faibles connus (feuille de route dans `ETAPES.md`) :
- La page et rosbridge n'ont aucune protection. La page parle aussi directement à
  Nav2 pour la conduite pendant la cartographie (`/cmd_vel_nav`) et la marge de
  sécurité (`set_parameters`).
- La liste des serveurs de navigation existe en double (`autonomie.launch.py` et
  `cycle_de_vie.py`).
- Les réglages changés depuis la page (ex. marge) ne sont pas sauvegardés.
- La tête n'a pas d'arbitre (section « La tête »).

## Vérifier

Tests sans robot (276 : 150 `argos_mission`, 37 `argos_base`, 41 `argos_vision`,
13 `argos_simulation`, 35 page web), plus le style du code :
```
python outils/verifier.py
```
`outils/deployer.py` le lance et refuse de déployer si un test échoue. Sur le robot
réel : `outils/recette_robot.py`.

Non-régression en simulation (`essais/architecture/non_regression.py`), qui parle
au répartiteur comme la page. Il couvre appel, base, patrouille (point
inaccessible sauté, tous inaccessibles = échec), suppression d'un point en cours de
patrouille, destination refusée robot non placé, changement de carte, cartographie
(enregistrer puis abandonner, répétée par `carto_repetee.py`), redémarrage de la
navigation. Il ne couvre ni Manuel, ni Suivi (banc à part dans `argos_simulation`),
ni la veille. Depuis le 2026-12-26, il passe sur la carte `maison_sim` (versionnée,
carte par défaut de `argos.launch.py`) : il ajoute le point `cible`, place le robot à
la base (3,5 ; 0 ; cap pi), puis remet les points d'origine à la fin. Passe complète
sur `maison_sim` le 2026-12-26 : 16 vérifications sur 16 (arrivée à 3 cm du point).
Avant : 25 sur 25 le 2026-11-13, sur l'ancienne carte `entrepot` (non versionnée, retirée).

### Problèmes rencontrés pendant la validation

1. **Robot sans carte après une cartographie** (1 fois sur 3) : la localisation ne
   redémarrait pas. Cause probable : ROS 2 peut perdre la première demande d'un
   client de service tout juste créé, et `cycle_de_vie.py` en créait un à chaque
   appel. Solution : clients créés au démarrage et gardés.
2. **Un appel trop tôt figeait le répartiteur** : `goToPose` (BasicNavigator) attend
   le serveur de navigation sans limite. Solution : présence vérifiée (5 s au plus),
   refus sinon.

## Évolution : organes, compétences, rôles

Direction retenue pour combiner des comportements (patrouiller en observant) sans
écrire un rôle de plus à chaque combinaison. Défaut connu des machines à états :
elles deviennent fragiles en grossissant.

| Niveau | Définition | Exemples |
|---|---|---|
| **Organe** | Ce qui ne se partage pas. Un seul maître à la fois | roues, tête |
| **Compétence** | Brique réutilisable. Déclare les organes qu'elle prend et ce qu'il lui faut pour démarrer. Finit par « réussi » ou « échec, raison » | aller à un point (roues), balayer (tête), suivre une cible (tête + roues) |
| **Rôle** | L'état du robot, un seul actif, affiché par la page | Appel, Patrouille, Ronde d'observation, Suivi |

Deux façons de combiner, et seulement deux : **en même temps** (organes différents)
et **l'une après l'autre**. Une recette qui donne un organe à deux compétences en
même temps serait refusée au chargement, par un test automatique.

En place :
- `competences/` existe : `suivre.py` (décision sans ROS) et `nav_libre.py` (outil
  ROS créé par le répartiteur et prêté au rôle). Une compétence décide ; ce qui parle
  à ROS pour elle est un outil du robot.
- La sécurité sous les rôles : chien de garde de `pont_moteurs` (toujours actif),
  anti-collision de Nav2 pour les trajets, le suivi et le Manuel avec LiDAR (le
  Manuel libre conduit à vue).

Pistes, rien n'est codé :
- les organes dans le répartiteur (qui tient les roues, qui tient la tête), à
  commencer par la tête (section « La tête ») ;
- les autres compétences extraites de Service (aller à un point, patrouiller) ;
  « chercher » avec la tête, à partir de `essais/suivi_corps/` ;
- les recettes écrites en données ; Service deviendrait les rôles Appel et Patrouille ;
- un rôle Observation (balayer avec la tête à chaque point, noter ce qui est vu).

Ce qui ne changerait pas : les trois niveaux, le robot qui ne dépend jamais du
niveau 3, les tests sans ROS, les commandes et le format de `/argos/etat`.

## Modèles comparés

- **WPILib** (robots de compétition FRC) : le plus proche. Défauts : une composition
  garde tous ses organes pendant toute sa durée ; l'intérieur d'une composition est
  moins visible au débogage.
- **ros2_control** : un seul maître par interface matérielle.
- **Open-RMF** : tâches décrites en données. **SkiROS2** : compétences composées.
- **PX4** : modèle actuel d'Argos (un mode à la fois, l'humain reprend toujours la main).
- Arbres de comportement : possibles plus tard si les recettes ne suffisent plus ;
  plus lourds à apprendre et à déboguer.
