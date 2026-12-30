# Refonte de l'interface et recette (2026-12-03)

Besoin : la page reste muette (on ne sait pas si une commande passe), la tête ne
répondait plus en mode Manuel alors que l'intégration était notée « vérifiée de bout
en bout ». Objectifs :
1. des tests du code automatiques ;
2. des tests physiques, lancés sur feu vert ;
3. une interface repensée, où chaque commande reçoit une réponse visible.

Travail fait robot éteint : tout ce qui demande le matériel est regroupé dans la
recette (fin de ce fichier).

## 1. Audit (état au commit f74f61e)

### 1.1 Chaîne de chaque fonction

| Fonction | Chaîne | Preuve que ça marche aujourd'hui | Test automatique |
|---|---|---|---|
| Commandes texte (appel, base, patrouille, repos, veille, points, carte, cartographie, manuel, aligner, redémarrer) | page → `/argos/commande` → répartiteur → rôle → Nav2 / SLAM | Aucune : la page écrit « → Aller à X » au journal **avant** toute réponse | Répartiteur et rôles : oui (faux ROS). Page : non |
| Refus d'une commande | rôle → `signaler()` → `/argos/journal` | Une ligne de journal, sans lien avec la commande | Oui côté robot |
| Conduite Manuel | page → `/argos/manuel/corps` (10/s) → répartiteur → `cmd_vel` → `pont_moteurs` | Jauge de vitesse (odométrie) | Rôle : oui. Page : non |
| Tête (Manuel et bloc Caméra) | page → `/argos/tete/vitesse` (10/s) ou `/viser` → nœud `tourelle` → série → ESP32 | Angles sur `/argos/tete/angles`, **mais** le nœud publie la consigne quand l'ESP32 se tait (voir 1.2, point 4) | Lecture des lignes « P » seulement |
| Placement du robot | page → `/initialpose` → AMCL | Le robot bouge sur la carte quelques secondes après ; la page écrit « Robot placé » sans attendre | Non |
| Conduite en cartographie | page → `/cmd_vel_nav` → lisseur → collision_monitor | Carte qui se dessine | Non |
| Marge de sécurité | page → service `set_parameters` des deux costmaps | Seul échange avec réponse : journal « Marge appliquée » | Non |
| Image | page → `http://robot:8081/flux` → nœud `camera` | Image visible | Non |
| État du robot | répartiteur → `/argos/etat` ; « actualiser » pour une page qui arrive | Étiquette de l'en-tête | Oui côté robot |
| Santé des nœuds (roues, LiDAR, tête, Nav2, placement) | rien | Rien : la page dit « LIAISON OK » dès que rosbridge répond, même si le répartiteur est arrêté | Non |

### 1.2 Défauts trouvés

Classés du plus grave au moins grave. « Prouvé » = reproduit par un test écrit
pendant ce travail ; « lu » = vu dans le code, pas encore reproduit.

1. **Commandes perdues sans trace** (prouvé). Le répartiteur ne garde qu'une
   commande en attente (`commande_en_attente`). Une deuxième, arrivée avant que la
   boucle traite la première, l'écrase. C'est fréquent : la boucle est bloquée
   jusqu'à 5 s (`aller_vers`), 10 s (changer de carte), 60 s (enregistrer une
   carte), 330 s (redémarrer la navigation), et la page envoie deux
   « actualiser » à la connexion. Exemple : cocher deux points de patrouille
   d'affilée pendant un départ : la première coche est perdue.
2. **Aucune réponse aux commandes** (lu). Rien ne relie une commande à son
   résultat. Si le répartiteur est arrêté, la page affiche quand même
   « LIAISON OK » et « → Aller à X » : la commande part dans le vide.
3. **Aucune santé des organes** (lu). Tête, roues, LiDAR, Nav2, robot placé ou non :
   la page n'en sait rien. Un nœud `tourelle` qui redémarre en boucle (respawn)
   est invisible.
4. **La tête annonce la consigne comme si elle était atteinte** (lu,
   `tourelle.py`, `publier`). L'ESP32 n'envoie sa position que pendant un
   mouvement ; sans réponse, le nœud publie la cible. ESP32 muet = la page montre
   la tête qui tourne alors qu'elle ne bouge pas.
5. **Écriture série sans délai maximal** (lu, `liaison_tourelle.py`). Si l'ESP32
   cesse de lire (sans débrancher l'USB), `write` peut bloquer : le nœud `tourelle`
   se fige, sans erreur, sans relance.
6. **ESP32 figé non détecté** (lu). La liaison n'est déclarée perdue que sur une
   erreur du port. Un ESP32 alimenté mais planté passe inaperçu.
7. **Page : chaque panneau publie lui-même sur ROS** (lu). `/initialpose`,
   `/cmd_vel_nav`, `set_parameters`, `/argos/tete/*` : trois façons de créer les
   topics, de vérifier les permissions et de gérer le clavier (I J K L écoutées par
   deux panneaux en même temps). Chaque correctif s'est fait panneau par panneau.
8. **Confirmations par `window.confirm`** (lu) : bloque la page (les ordres répétés
   de la conduite s'arrêtent pendant la question), aspect du navigateur.
9. **Pas de test de la page** (lu). Les 62 tests couvrent répartiteur, rôles,
   carte moteurs, cinématique, liaison tourelle. Rien ne vérifie qu'un bouton envoie
   la bonne commande. Le seul test de bout en bout (`essais/architecture/
   non_regression.py`) demande la simulation sur le PC Ubuntu.
10. **Tests de style non lancés sous Windows** (`test_flake8`, `test_pep257`,
    `test_copyright` demandent ament) ; écarts anciens corrigés depuis : `outils/verifier.py` lance flake8 sur tous les paquets (docs/JOURNAL.md, section 3.4).

### 1.3 La tête en mode Manuel

Cause non trouvée sans le robot. Le code de la page et du nœud, relus ligne par
ligne, n'ont pas de défaut qui explique à coup sûr une tête qui ne répond plus
en Manuel et répond ailleurs. Candidats, du plus probable au moins probable :
- nœud `tourelle` figé (défaut 5) ou ESP32 planté (défaut 6) : la page n'a aucun
  moyen de le voir (défaut 4) ;
- nœud `tourelle` qui redémarre en boucle (port pris, ESP32 absent) ;
- ordres de la page qui ne partent pas (permission « MANUEL et panneau visible »).

La recette le tranche en une minute : elle vérifie chaque maillon
(page, rosbridge, nœud, ESP32) séparément.

## 2. Plan

Le plan détaillé, entièrement réalisé, reste dans l'historique git (commit a521872).

## 3. Résultats (sans robot, 2026-12-03)

Fait : protocole avec réponse et file d'attente, santé du robot, tête qui
signale son ESP32, page refaite (noyau unique, toasts, témoins, dialogues,
clavier), serveur de page sans cache périmé, robot factice, tests navigateur,
recette et déploiement scriptés.

Vérifié ici (`python outils/verifier.py`, tout vert, 5 passages de suite) :
- 100 tests sans ROS (répartiteur, rôles, protocole, tourelle, carte moteurs) ;
- 22 scénarios dans un vrai navigateur contre le robot factice : chaque bouton,
  tête en Manuel et en Service, ESP32 muet, répartiteur muet puis réponse
  tardive, robot muet après « reçu », conduite refusée robot muet, liaison coupée
  puis reconnexion, page rechargée (aussi pendant une cartographie), page cachée
  (flux coupés, pas d'abonnement en double), changement de carte, cartographie ;
- les tests échouent bien quand on casse le code (6 essais de ce type faits).

Relecture du code (après les tests) : 12 défauts, tous corrigés,
les importants avec un test : commande « reçue » puis robot muet restée en cours ;
deux placements de suite ; réponse tardive d'une commande abandonnée ; conduite
possible robot muet (Wi-Fi qui décroche) ; abonnements roslib qui s'empilent ;
« actualiser » refusé pendant la cartographie ; état non redemandé après un
silence du robot ; plus 5 mineurs (minuterie à vide, touches bloquées par une
case cochée, flux gardés page cachée, bouton occupé perdu, première commande
annoncée trop tard).

Défauts trouvés par ces tests, corrigés :
- roslib 1.4.1 : l'option `reconnect_on_close: false` casse tout abonnement ;
- nœud tourelle : sans position annoncée par l'ESP32, il publiait l'angle demandé
  comme atteint, même ESP32 muet (la page montrait un regard qui n'avait pas eu lieu) ;
- serveur `http.server` : le navigateur pouvait garder d'anciens fichiers après une
  mise à jour (mélange ancienne / nouvelle page).

**Non vérifié** : le vrai robot (éteint), le vrai rosbridge, Gazebo (PC Ubuntu
éteint). C'est l'objet de la recette.

## 4. Recette (robot allumé, depuis le PC Windows)

1. `python outils/deployer.py` : envoie la branche, fusionne sur le Pi (les points
   ajoutés depuis la page restent), recompile, relance. Rien n'est forcé.
2. `python outils/recette_robot.py --tete` : chaque maillon vert ou rouge, avec
   quoi faire ; rapport dans `essais/recettes/`.
3. À la main sur la page (http://argos-pi.local:8080) : Manuel, « Prendre les
   commandes », I J K L et le joystick tête, Recentrer ; Service, « Voir l'image »,
   tête. Chaque action doit afficher un toast.
4. Si tout est vert : `python outils/recette_robot.py --tete --roues` (robot dégagé).

Si la tête reste immobile en Manuel, la recette dit quel maillon manque : page
(toast « Tête »), nœud (`/argos/tete/etat` absent), ESP32 (« muette »), ou ordres
(viser OK mais vitesse non).

Suite : la recette est devenue l'outil de contrôle du robot. Rapports dans
`essais/recettes/` ; celle du 2026-12-20 est verte, tête comprise (viser et vitesse
tenue, comme la croix I J K L).
