# Plan de la refonte (2026-12-03)

Suite de l'audit ([README.md](README.md)). Ordre de réalisation = ordre des
sections. Branche `refonte-interface`.

## 0. Ce qui ne change pas

- Les trois niveaux (ARCHITECTURE.md) : le robot ne dépend jamais de la page.
- Les commandes texte et le format de `/argos/etat` : un script ou
  `ros2 topic pub` qui envoie « appel alpha » marche toujours (sans réponse liée).
- Les rôles : aucune ligne à changer dans `roles/`.
- L'apparence validée par l'utilisateur (thème sombre, une couleur par rôle,
  panneaux Service, Cartographie, Manuel, téléphone couché et debout). La refonte
  porte sur la structure, les retours à l'utilisateur et la cohérence, pas sur un
  nouveau style.
- Sobriété : rien n'est calculé ni envoyé si personne ne regarde.

## 1. Protocole de commande avec réponse (robot)

**Envoi** (page) sur `/argos/commande`, toujours `std_msgs/String` :
`{"id": "p7f3-12", "texte": "appel alpha"}`. Un texte qui ne commence pas par
`{` est une commande à l'ancienne (sans réponse liée).

**Réponses** du répartiteur sur `/argos/reponse` (`std_msgs/String`, JSON) :
- `{"id", "statut": "recu"}` publié **dès la réception**, dans la fonction de
  réception (elle tourne aussi pendant les attentes de Nav2) : prouve que le
  répartiteur vit et a la commande en main ;
- puis une réponse finale, après traitement : `"ok"`, `"refus"` ou `"erreur"`,
  avec `"texte"`. Le statut vient des messages émis par `signaler()` pendant le
  traitement (avertissement = refus, erreur = erreur, sinon ok) : les rôles
  n'ont rien à changer, tous leurs refus passent déjà par `signaler()`.

**File d'attente** : `commande_en_attente` (une place) devient une file
(`collections.deque`, 50 places). Toutes les commandes sont traitées, dans
l'ordre. Corrige le défaut 1.

**Nouvelle commande commune** `placer <x> <y> <theta>` : la page ne publie plus
`/initialpose` elle-même. Réponse liée, et un seul chemin vers AMCL
(`Repartiteur.placer`, déjà utilisé par la cartographie).

## 2. Santé du robot (robot)

**Tête** (`tourelle.py`, `liaison_tourelle.py`) :
- la liaison note l'heure de la dernière ligne reçue de l'ESP32 ;
- sans ligne depuis 2 s, le nœud envoie « `Q,0` » : le croquis répond par sa
  ligne « Réglages : ... » sans rien changer (lettre inconnue : aucun réglage
  modifié, voir `traiterLigne` de `suivi_fluide.ino`). Pas de nouveau croquis à
  téléverser ;
- sans ligne depuis 5 s : tête « muette ». Publié sur `/argos/tete/etat`
  (`String` : `ok` ou `muette`), au changement et toutes les 5 s ;
- écriture série avec un délai maximal de 0,5 s : un ESP32 qui ne lit plus fait
  redémarrer le nœud au lieu de le figer (défaut 5).

**Robot entier** : le répartiteur publie `/argos/sante` (JSON, 1 fois par
seconde, **seulement si quelqu'un est abonné**) :
`role`, `navigation` (serveur NavigateToPose prêt), `place` (une position AMCL
reçue depuis le dernier chargement de carte), `roues` (odométrie de moins de
1 s), `lidar` (un éditeur sur `/scan` : compté, pas lu, pour ne rien décoder),
`tete` (`ok`, `muette`, `absente`), `file` (commandes en attente).

## 3. Page (refonte)

Nouvelle structure de `src/argos_web/web/` :

| Fichier | Rôle |
|---|---|
| `noyau/liaison.js` | Connexion rosbridge. Topics « durables » : recréés seuls après une reconnexion. Seul fichier qui touche à ROSLIB |
| `noyau/robot.js` | Données partagées (état, points, carte, pose, santé) et événements |
| `noyau/commandes.js` | `envoyer(texte)` : identifiant, toast « en cours », délais, réponse finale. Renvoie une promesse |
| `ui/toasts.js` | Messages éphémères : succès (4 s), refus et erreurs (restent jusqu'à fermeture) |
| `ui/dialogue.js` | Confirmation dans la page (remplace `window.confirm`) |
| `ui/sante.js` | Barre d'état de l'en-tête : Liaison, Robot, Navigation, Placé, Roues, LiDAR, Tête |
| `ui/clavier.js` | Un seul écouteur clavier ; chaque panneau déclare ses touches, seul le panneau visible les reçoit |
| `outils/tete.js` | Pilote de la tête unique (croix, joystick, recentrer, angles), utilisé par Manuel et Service |
| `panneaux/*.js` | Ne parlent qu'au noyau : plus de topic ni de `confirm` dedans |

Délais côté page : pas de « reçu » en 3 s = « Le robot ne répond pas » (erreur) ;
reçu mais pas de réponse finale en 15 s = le toast reste « en cours » ; une
réponse tardive met le toast à jour.

Flux continus (conduite, tête) : pas de toast par message. À la place, état
visible : tête muette, roues sans odométrie, et un toast unique si l'utilisateur
commande un organe en panne.

## 4. Tests

**Niveau 1, sans ROS** (`pytest`, quelques secondes) : tests existants + file
d'attente, réponses, `placer`, santé, nœud tourelle (ping, muette, délai
d'écriture, angles annoncés) avec un faux ROS et un faux ESP32.

**Niveau 2, page + robot factice** (Chrome sans écran, Playwright) :
`src/argos_web/test/robot_factice.py` = un faux rosbridge (protocole v2, en
Python) qui fait tourner le **vrai** répartiteur, les **vrais** rôles et le
**vrai** nœud `tourelle` (faux ROS, faux ESP32 série), plus un corps simulé
(odométrie) et la carte `maison`. `test_page.py` clique chaque bouton et
vérifie : commande reçue, toast affiché, état mis à jour ; tête en Manuel et en
Service ; robot qui ne répond pas ; ESP32 muet ; reconnexion ; page rechargée.
Le robot factice sert aussi à montrer la page sans robot.

**Niveau 3, robot réel** (`outils/recette_robot.py`, depuis le PC, par
rosbridge) : sans mouvement par défaut (liaison, répartiteur, santé, ESP32,
caméra, carte) ; tête avec `--tete` (petits angles, regard vérifié par les
lignes P de l'ESP32) ; roues avec `--roues` seulement (robot sur cales ou
espace dégagé). Résultat vert / rouge par maillon, écrit dans un fichier.

**Déclencheur** : `outils/verifier.py` lance les niveaux 1 et 2. Proposé, à
décider par l'utilisateur (non installé) : un crochet Claude Code
(`.claude/settings.json`) qui l'exécute avant tout `git push`, et une règle dans
CLAUDE.md : un ✔ « sur le robot » dans ETAPES.md exige un rapport de recette.

## 5. Hors de ce travail

Mot de passe de la page (reporté par l'utilisateur), simulation Gazebo (PC
Ubuntu éteint), suppression du doublon de la liste des serveurs Nav2, le
nouveau croquis de l'ESP32 (le ping utilise le croquis actuel).

## 6. Risques

- La page entière change : régression possible. Parade : niveau 2 avant tout
  envoi, et l'ancienne page reste dans l'historique git.
- Le faux rosbridge peut différer du vrai sur un détail (QoS, ordre des
  messages). Parade : la recette du matin passe par le vrai.
- `Q,0` suppose que l'ESP32 porte `suivi_fluide.ino`. Sinon la tête est déclarée
  « muette » à tort au repos : la recette le montre tout de suite.

## 7. Revue du plan par un agent (adoptée en entier)

- Attentes sans blocage : le répartiteur continue de lire ses messages pendant
  qu'il attend Nav2, un service ou `map_saver_cli` (lancé en sous-processus).
- Statut final : erreur > refus (avertissement sans info) > ok ; toute exception
  dans une commande devient une réponse `erreur` au lieu d'arrêter le nœud.
- Déplacement resté plus de 10 s dans la file : refusé (périmé). `veille` passe
  devant et retire les déplacements en attente.
- Santé publiée par une minuterie, avec la commande en cours ; navigation lue par
  `GetState` sans attendre ; LiDAR par un abonnement brut (pas de décodage).
- `placer` : la position part du robot avec l'incertitude de RViz, réponse sur la
  pose d'AMCL (5 s au plus).
- Page : commandes actives après la première santé ; bouton occupé pendant
  l'attente ; « résultat inconnu » si la liaison tombe ; cases de patrouille
  grisées pendant une modification.
