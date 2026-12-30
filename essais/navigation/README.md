# Essai : Nav2 sur le vrai robot (2026-12-01)

But : refaire sur le vrai robot ce qui marchait en simulation (aller à un point,
retour à la base, patrouille), par le répartiteur et la page.

## Lancer (sur le Pi)

`bash deploiement/nav.sh start [carte]` (compile `argos_base`, `argos_vision`,
`argos_mission` et `argos_web`, puis lance `robot.launch.py`, par le service `argos` s'il
est installé ; journal dans `~/argos_journaux/nav/`), `nav.sh stop`.
Puis placer le robot depuis la page (onglet Service) dans les 5 min.

Outils (à lancer sur le Pi, Nav2 en marche, après `source /opt/ros/jazzy/setup.bash`) :
- `mission.py "commande" ...` : envoie des commandes au répartiteur (comme la page)
  et suit la mission seconde par seconde (chaque étage des ordres de vitesse,
  obstacle devant, gardien anti-collision).
- `replacer.py sauver|replacer` : garde la position AMCL avant un redémarrage de
  Nav2 et la redonne après (le robot n'a pas bougé).

## Résultats

| Essai | Résultat |
|---|---|
| Position (LiDAR sur la carte, script retiré depuis, voir l'historique git au commit a521872) | 77 % des points à moins de 10 cm d'un mur |
| Aller à `couloir` (2,8 m) | 2,89 m en 9 s, 0,5 m/s, arrivé |
| Retour à la base (demi-tour) | 2,91 m en 12 s, arrivé |
| Patrouille couloir et base, 55 s | environ 6 trajets, arrêtée par « veille » |
| Processeur de Nav2 en route | environ 50 % d'un cœur (12 % du Pi), 58 °C |
| Après relecture (lisseur 0,5 s, rotation 0,5) | base, couloir, base : 3 trajets réussis, aucun avertissement ; LiDAR sur la carte à 86 % |

## Intégration complète (2026-12-02)

`robot.launch.py` avec la tête et SLAM ; essais par les messages de la page :

| Essai | Résultat |
|---|---|
| Tête pendant que Nav2 conduit (aller et retour) | tête à +30°, -30°, 0° en route, trajets réussis à 0,4-0,56 m/s |
| Rôle Manuel | roue libre 0,72 s (11 cm), STOP 0,40 s (6 cm), aligner 30° : corps +33° en 1 s, tête recentrée ; STOP pendant aligner : arrêt après 2° |
| Cartographie (répartiteur) | démarrage 0,7 s, tour sur place, carte enregistrée en 4 s, chargée, robot placé ; retour sur `maison` |
| Page rechargée | état, carte, points, position du robot et caméra affichés aussitôt |

## Problèmes rencontrés

1. **Le robot ne dépassait pas 0,08 m/s**, et le contrôleur abandonnait (« Failed
   to make progress »).
   - Diagnostic : `mission.py` montre chaque étage ; le contrôleur MPPI sortait
     déjà 0,08 m/s, le lisseur, le gardien et les roues suivaient.
   - Cause : la première version de `nav2_robot.yaml` modifiait le contrôleur
     (accélérations, vérification du contour) au lieu de garder les réglages
     calibrés en simulation.
   - Solution : retour aux réglages de la simulation ; seuls changent les repères,
     la portée du LiDAR, la rotation (0,5 rad/s, limite mesurée du LiDAR), le
     rayon du robot (21 cm) et l'arrêt du lisseur (0,5 s).
   - Cause précise (relecture) : `ax_max` 0,4 dans MPPI. Il limite chaque pas de
     trajectoire à 0,04 m/s de plus que la vitesse mesurée : avec trois rampes en
     série (MPPI, lisseur, pont_moteurs), le robot plafonnait.
2. **Démarrage de Nav2 abandonné** si le robot n'est pas placé dans les 5 min :
   replacer puis « Redémarrer la navigation » (ou `replacer.py`).
3. **Un fichier de réglages cite `nav2_route` dans un commentaire** : le lancement
   échouait (substitution « $(...) » faite même dans les commentaires) ;
   `robot.launch.py` charge les réglages sans substitution.
4. **Commande ou position perdue** : un script qui publie aussitôt démarré parle
   avant d'être connecté. `mission.py` attend qu'un abonné écoute
   (`get_subscription_count`) ; `replacer.py` vérifie en plus qu'AMCL a pris la position.
5. **Arrêt du lisseur à 0,3 s trop court** (relecture) : un calcul du contrôleur a
   pris 333 ms ; le lisseur se serait tu en pleine course (roue libre). Passé à
   0,5 s. Rotation ramenée de 0,6 à 0,5 rad/s (limite mesurée).
6. **Obstacle plus bas que le LiDAR : invisible** (ouvert, 2026-12-05, pas encore
   essayé). Le LiDAR ne voit qu'un plan horizontal à sa hauteur. Un objet plus bas
   (seuil, câble, pied de chariot) n'existe pas pour Nav2 : le robot fonce dessus.
7. **Roues bloquées ou qui patinent : rien ne l'arrête** (remède en place,
   2026-12-05 ; patinage essayé, blocage à la main pas encore). Roues bloquées : Nav2 abandonne seulement après 10 s sans 50 cm
   de progrès (`progress_checker`), moteurs forcés pendant ce temps (chaleur,
   batterie). Roues qui patinent : l'odométrie compte un déplacement qui n'a pas
   lieu, la position dérive (le LiDAR corrige en partie). Aucune détection dans
   `pont_moteurs`. Pas d'IMU sur le robot (vérifié le 2026-12-05 : rien en USB,
   bus I2C du Pi vide, aucun topic) : la carte Yahboom n'en a pas, l'IMU prévue
   était sur la carte Waveshare de `docs/MATERIEL.md`, non achetée.
   Remède en place (2026-12-05) : `pont_moteurs` surveille (`argos_base/blocage.py`).
   Roues bloquées : ordre donné, encodeurs immobiles 1,5 s. Roues qui patinent :
   encodeurs qui avancent, LiDAR qui ne voit rien bouger en 2 s. Alors : moteurs
   arrêtés, message dans le journal de la page, 3 s sans avancer dans le sens bloqué
   (`pause_blocage`, reculer permis). Seuil du patinage choisi d'après une mesure en
   roulant : écart de scans d'au moins 24,5 cm, seuil 6 cm. Désactivable :
   `surveiller_blocage: false` dans `config/base.yaml`.
   Essai soulevé : patinage détecté en 10 s ; une alerte par incident (30 s). Après
   un patinage, l'odométrie est ramenée là où le robot est resté. Non vérifié : roues
   bloquées à la main.
8. **Robot perdu sans le savoir** (remède en place, 2026-12-05). AMCL le croyait à 6 m de sa
   vraie place (côté salon, il était à la base) et des trajets « réussissaient »
   quand même. Vérifié en comparant le LiDAR à la carte : 91 % des points sur les
   murs à la vraie place, environ 50 % à la place d'AMCL. Causes : roues en l'air
   (l'odométrie avance, le robot non), et un replacement fait depuis une position
   d'AMCL déjà fausse.
   Remède : témoin **Localisation** de la page (`localisation.py`) : part des points
   du LiDAR sur les murs, mesurée robot à l'arrêt, toutes les 5 s, seulement si une
   page regarde. 91 % bien placé, 33 % placé faux ;
   orange sous 70 % : replacer le robot. AMCL ne se corrige qu'en roulant, et
   seulement à environ 1 m du placement donné.
9. **Obstacles décalés sur la carte** (remède en place, 2026-12-05). Nav2 peint les
   obstacles là où le robot croit être : quand la position était fausse (robot
   soulevé, patinage), de vrais murs étaient peints au mauvais endroit, parfois hors
   de la carte. Il n'efface une marque que si un rayon du LiDAR repasse dessus :
   celles derrière un mur restaient jusqu'au redémarrage, et pouvaient fermer un
   passage. En simulation, la position est exacte : le problème n'existe pas.
   Remède : obstacles mémorisés effacés à chaque placement du robot, une fois qu'AMCL
   a pris la position, et seulement si Nav2 est actif (`repartiteur.py`, `placer_robot`).
   La carte enregistrée ne change pas. À vérifier sur le robot : message « Obstacles
   mémorisés effacés » dans le journal de la page.
10. **Carte orange qui tourne pendant une rotation** (2026-12-05 ; couche retirée de la
    page le 2026-12-27, la cause n'a pas été cherchée). En
    tournant sur place, les obstacles peints semblent tourner avec le robot. Pistes :
    décalage de temps entre le scan et la position (le LiDAR met 0,1 s par tour), ou
    entraxe des roues. Essai à faire : tourner vite puis lentement ; si l'écart
    grandit avec la vitesse, c'est le temps.
11. **Porte fermée sur la carte, ouverte en vrai** (passage ✔, localisation : compléter la carte, 2026-12-06).
    Point « chambre » derrière une porte fermée pendant la cartographie : le robot
    partait à gauche de couloir2 (chemin par le gris, `allow_unknown`). Le LiDAR
    voyait la porte ouverte mais n'effaçait pas le mur de la carte (la carte
    gardait le maximum des deux), et le chemin n'était recalculé que s'il devenait
    bloqué. Remède : `combination_method: 0` (le LiDAR remplace la carte, carte
    globale) et recalcul du chemin chaque seconde (arbre par défaut de Nav2).
    Limites : verre, objet bas ou marche peuvent effacer un vrai mur ; le robot peut
    de nouveau hésiter entre deux chemins presque égaux (raison de l'ancien arbre).
    Essayé ✔ : le robot passe par la porte. Mais dans la chambre, absente de la
    carte, AMCL l'a cru à la cuisine (rien à comparer). Remède : compléter la carte
    (docs/JOURNAL.md, section 5.6, « Porte ouverte et carte complétée »).

## Reste à faire

- Avertissement isolé à surveiller : gardien sans données LiDAR une fois.
- Gains processeur proposés par la relecture, à mesurer avant (réglages de la
  simulation) : AMCL 500 particules, `always_send_full_costmap: False`,
  `trajectory_point_step` 3, `wz_std` 0,3.
- ✔ SLAM Toolbox et rôle Manuel dans `robot.launch.py` (intégration du 2026-12-02).
- ✔ Heure de la position initiale : elle n'est plus donnée par la page. Le répartiteur
  publie le placement avec l'heure 0 (dernière position connue des repères).
