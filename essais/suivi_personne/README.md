# Essai : suivre une personne

But : une compétence « suivre » qui marche **n'importe où**, comme la conduite manuelle :
ni carte, ni placement, ni réglage selon le lieu. Elle contourne les obstacles pendant le
suivi. Revenir à la base n'en fait pas partie (rôle Service).

## Principe

| Question | Réponse | État |
|---|---|---|
| Où est une personne ? | Caméra (YOLO26n) pour la direction, LiDAR pour la distance | ✔ essais 1 et 2 |
| Est-ce la bonne ? | `identite/` : apparence (réseau OSNet) comparée à celle des autres | ✔ étape 5, sur enregistrements |
| Où aller ? | `competences/suivre.py` (décision de l'essai 3) : derrière elle, en visant où elle sera dans 0,5 s | ✔ essai 3, simulation |
| Par où passer ? | Nav2 **sans carte** : le LiDAR remplit un carré de 10 m qui suit le robot | ✔ essai 3, simulation |

Décision, 5 fois par seconde :

1. Passage libre entre le robot et la personne : tout droit, sans calcul de chemin.
2. Passage bloqué : le planificateur de Nav2 trouve un détour.
3. Personne cachée : aller où elle a disparu, puis faire un tour du côté où elle est partie.
4. Toujours rien : s'arrêter et dire « perdue ».

Dans tous les cas, le contrôleur de Nav2 (MPPI) évite ce que voit le LiDAR et
`collision_monitor` (Nav2 aussi) freine en dernier recours. Aucun évitement écrit à la main.

## Sources

- Comparaison de méthodes de suivi : un contrôleur prédictif (famille de MPPI) qui connaît
  la trajectoire prévue de la personne est le meilleur ; viser sa position est plus naturel
  que refaire son trajet. (https://arxiv.org/abs/2509.10796)
- Combiner suivi direct de près et planification : 3 pertes sur 75 essais ; mauvaise personne
  1 fois sur 75 avec reconnaissance de l'apparence, 7 sans. (https://arxiv.org/abs/2309.12479)
- Nav2 sans carte : `nav2_no_map_params.yaml`
  (https://github.com/ros-navigation/navigation2_tutorials).
- Caméra simple + LiDAR 2D : 5 à 13 cm d'erreur en roulant, mais personnes immobiles.
  (https://www.mdpi.com/1424-8220/26/21/7046)
- YOLO26n sur Pi 5 : environ 65 ms par image. (https://docs.ultralytics.com/guides/raspberry-pi)

Écartés :
- `opennav_following` (Nav2) : il coupe la détection de collision et va en ligne droite.
- `follow_point.xml` et `NavigateToPose` (premières versions, commits ddacee2 et b03817c) :
  carte et placement obligatoires, environ 2 m de retard.
- Refaire exactement le trajet de la personne : le robot hésite aux coins.

## Limites connues

1. **Vitesse** : 0,7 m/s au plus pendant le suivi (plafond des roues ; 0,5 m/s pour le
   Service), 0,67 m/s mesuré sur Argos (8b). Une personne marche à environ 1,3 m/s.
   L'essai 3, en simulation, est à 0,4 m/s.
2. **Passant qui coupe la route sans regarder : touché** (essai 3). Étape 9.
3. **Invisible pour le LiDAR** (16 cm du sol) : objet bas, marche, table, verre.
4. Cheville de 10 cm : 5 ou 6 points du LiDAR à 2 m, 3 ou 4 à 3 m. Suivre entre 1 et 2 m.
5. De près, la caméra ne voit que les jambes : lever la tête du robot (+20°).
6. Licence : YOLO est en AGPL, le dépôt en MIT. Accepté (2026-12-19) : le code reste ouvert.

## Étapes

| # | Étape | Réussi quand | État |
|---|---|---|---|
| 1 | Distance par le LiDAR | moins de 10 cm d'erreur entre 1 et 2 m | ✔ 2026-12-19 |
| 2 | Détection sur le Pi, Nav2 en marche | au moins 5 images/s, Nav2 tient 10 Hz | ✔ 2026-12-19, 256 x 448, 10 images/s |
| 3 | Suivre en évitant les obstacles, sans carte | aucun contact avec un obstacle fixe, personne rejointe | ✔ 2026-12-20, simulation |
| 4 | Enregistrer caméra + LiDAR, robot immobile : la personne s'éloigne, tourne, passe une porte, croise quelqu'un | fichiers rejouables sur le PC | ✔ 2026-12-20, 8 scènes |
| 5 | Garder la bonne personne (trajectoire + vêtements), sur ces enregistrements | jamais la mauvaise ; retrouvée après un croisement ; coût mesuré sur le Pi | ✔ 2026-12-20, une seule paire de personnes |
| 6 | Nœud « regard » : détection, position de la personne, coordination tête + corps (plus bas) | écart médian sous 4,5° en rejouant l'étape 4, puis corps en va-et-vient à 60 °/s | ✔ 2026-12-20 : 2,0° en rejeu ; avec une personne, 2,1° roues immobiles, 2,2° corps qui pivote |
| 7 | Compétence « suivre », sans ROS, et Nav2 sans carte démarré à la demande | tests verts ; suit sans placement | ✔ 2026-12-20, simulation (7a à 7e) |
| 8 | Essais sur le robot : salle vide, cartons, porte, couloir | comme l'essai 3 ; tête jamais en butée, corps sans à-coups ; Nav2 tient 10 Hz avec la détection | ✔ 2026-12-22, validé sur le campus de l'UQAM (8a à 8e avant) |
| 9 | Passants : suivre aussi les autres personnes et anticiper | aucun contact dans le cas « passant » | à faire |

### Étape 7 : le plan (2026-12-20, relu)

Constat sur Argos non placé : le contrôleur de Nav2 est déjà actif ; seul le planificateur
attend la carte, et il bloque ceux qui viennent après lui. Donc pas de deuxième groupe Nav2 :
- un gestionnaire **sans carte**, toujours actif : contrôleur, lisseur, anti-collision ;
- un gestionnaire **Service** : planificateur, et tout ce qui a besoin de la carte ;
- un seul nœud ajouté : un planificateur sans carte, pour le suivi.

| # | Quoi | Où | Réussi quand |
|---|---|---|---|
| 7a | Nav2 sans carte | `autonomie.launch.py`, `cycle_de_vie.py`, `config/nav2_suivi.yaml` | Service revérifié en entier ; planificateur du suivi actif sans placement ; calcul total mesuré avec `regard.py` |
| 7b | Nœud `regard` | nouveau paquet `argos_vision` | comme l'étape 6 ; presque rien consommé à l'arrêt |
| 7c | Décision et rôle | `competences/suivre.py`, `nav_libre.py`, `roles/suivi.py` | tests verts ; essai 3 refait avec le vrai code |
| 7d | Bouton « Suis-moi » et STOP | page web | tests de la page verts |
| 7e | Choisir sur la page la personne à suivre | `analyse.py`, `roles/suivi.py`, page | le robot ne roule pas avant le choix ; on peut changer de personne |

À respecter :
- après STOP, aucun chemin en retard ne fait repartir le robot (test) ;
- `regard` publie à chaque image, même sans personne ; silence de 0,5 s = arrêt ;
- le corps ne pivote pour aider la tête qu'à l'arrêt ; en route, Nav2 conduit seul ;
- essai 3 à refaire avec le vrai champ de vision : 66° de chaque côté, et non 87° ;
- ~~page ou Wi-Fi perdus : arrêt~~ : retiré le 2026-12-20, par décision de conception. La page
  n'est que l'interface, le robot est autonome une fois le rôle donné ; la personne est le
  signe de présence (il ne roule que vers elle et s'arrête quand il la perd) ;
- après un suivi, demander un placement avant un trajet du Service ;
- pas d'appel à Nav2 qui attend (BasicNavigator) dans le rôle : STOP doit rester immédiat ;
- le rôle démarre le planificateur du suivi en entrant et l'arrête en sortant (sinon il
  calculerait pour rien, même en veille) ;
- marge de la carte locale : 0,25 m pour le Service, 0,5 m à l'essai 3 ; à régler en entrant ;
- le rôle attend le premier message du regard jusqu'à 5 s (`cible.DEMARRAGE`), puis applique
  la règle des 0,5 s.

**7a, en simulation (2026-12-20) : réussi.**
- Robot non placé : contrôleur, lisseur et anti-collision actifs (avant : contrôleur seul) ;
  planificateur du suivi prêt en 0,4 s ; un chemin trouvé pour 12 buts sur 12, à 1,5 m tout
  autour ; un chemin suivi jusqu'au but.
- Service : 18 vérifications sur 18, comme avant le changement (placement, appel, base,
  patrouille, veille et réveil, cartographie, changement de carte).
- Le contour exact d'Argos arrive bien au planificateur du suivi.
- Changé aussi pour le Service : « rien en face » compte comme passage libre dans la carte
  locale (`inf_is_valid`, problème 7).

**7a, sur Argos (2026-12-20) : réussi.**
- Non placé : mêmes états qu'en simulation ; 12 chemins sur 12, en 9 ms (27 ms au pire avec
  la détection en marche). Après 5 min sans placement, Nav2 abandonne les trajets ; la
  conduite reste active.
- Recette avec la tête : verte (`essais/recettes/2026-12-20_1523.md`).

| Charge du Pi (4 cœurs) | Total | dont Nav2 | Mémoire utilisée |
|---|---|---|---|
| Repos, avant 7a (placé) | 0,63 | 0,42 | 919 Mo |
| Repos, après 7a (non placé) | 0,51 | 0,25 | 919 Mo |
| Planificateur du suivi, 2 chemins/s | 0,62 | 0,27 | 986 Mo |
| Le même + `regard.py` (10 images/s) | 1,87 | 0,39 | 1106 Mo |
| Trajet du Service + `regard.py` | 2,81 | 0,65 | 1124 Mo |

- Service en roulant : appel au couloir (2,8 m, 9 s) puis retour à la base (3,1 m, 13 s),
  détection en marche ; aucun retard signalé par le contrôleur. Veille en 1,4 s ; au réveil,
  la conduite reprend avant les trajets, comme prévu.
- Le suivi en roulant ajoutera surtout le planificateur (environ 0,1 cœur) : il resterait
  environ 1 cœur libre.

**7b, sur Argos, roues immobiles (2026-12-20) : réussi.** Paquet `src/argos_vision`, nœud
`regard`, lancé avec le robot ; mesure : `regard/mesurer.py` (active le nœud sans le rôle).
- Au repos : 0,02 s de calcul en 30 s, 76 Mo (ni caméra, ni abonnement, ni cv2 chargé).
- Sans personne : 10 images/s, au plus 0,12 s entre deux messages, premier message 0,5 s
  après l'activation, 0,8 cœur. Modèles absents : « panne » publiée, cause dans le journal.
- Avec une personne, 60 s (marche, cachée deux fois) : écart au centre **1,3°** médian,
  6,0° pour 95 % des images (étape 6 : 2,1° et 7,7°) ; 0,97 cœur ; réponse 94 ms ; retrouvée
  0,6 et 1,4 s après son retour ; de courts doutes (0,1 à 0,4 s) en marchant.
- Corrigé en route : la tourelle immobile ne republie son angle que toutes les 2 s (et non
  chaque seconde) ; le regard n'exige donc qu'un angle de moins de 3 s.

**7c, en simulation (2026-12-20) : réussi.** Rôle `Suivi` (commande « suivre », état SUIVI),
décision `competences/suivre.py` (celle de l'essai 3, plus le pivot à l'arrêt), Nav2 sans
carte piloté sans attendre par `competences/nav_libre.py`. Tests : `test/test_suivi.py`.
Essai : tout Argos en simulation, **non placé** ; `banc/faux_regard.py` joue la page et le
regard (personne virtuelle, champ de 66° de chaque côté, 5 m au plus).

| Cas | Résultat |
|---|---|
| `marche` : 4,5 m tout droit, arrêt, pas de côté de 1,2 m, STOP | 1,17 m derrière elle (médiane) ; corps tourné de 50° au pas de côté ; déjà arrêté au STOP |
| `cachee` : cachée 3 s en marchant | va où elle a disparu (2 chemins du planificateur), la cherche, la reprend : 1,45 m |
| `perdue` : cachée pour de bon | va, cherche 14 s, « personne perdue de vue », robot arrêté |
| `muet` : le regard se tait | freiné et arrêté en 1,0 s ; suivi fini 3 s après |

- Corrigé grâce à l'essai : le planificateur du suivi n'était jamais activé (un freinage
  rendait « périmée » la réponse qui l'activait). Il a son test.
- Après un suivi, pas de placement exigé : AMCL suit le mouvement si le robot était placé ;
  le journal rappelle de vérifier la position avant un trajet du Service.
- Pas simulé : la vraie reconnaissance (toujours juste ici), la personne vue par le LiDAR.

**7d, page web (2026-12-20) : réussi.** Onglet « Suivi » (`panneaux/suivi.js`) :
bouton « Suis-moi », grand STOP (Espace aussi), ce que voit le robot (distance, personnes),
au plus 2 messages du regard par seconde et seulement panneau affiché.
- La page n'est que l'interface : page fermée ou écran éteint, le suivi continue. Un premier
  essai exigeait un signe de présence de la page ; retiré (voir « À respecter »).
- Pendant un suivi, la tête ne se commande plus depuis Service (le regard la tient).
- Tests (`test_page.py`, vrai rôle Suivi, regard factice) : Suis-moi puis STOP, suivi qui
  continue page cachée puis s'arrête seul (regard muet), regard en panne, tête refusée depuis
  Service.
- En simulation, vraie page et vrai rosbridge (`banc/faux_regard.py page`) : STOP en roulant
  à 0,41 m/s, robot arrêté 0,4 s après. Aucune erreur dans la page.

**7e, choix de la personne (2026-12-20) : réussi en simulation.**
Avant, le robot prenait seul la personne la plus proche : on ne savait pas qui il avait
pris. Maintenant :
1. « Suis-moi » : le robot ne bouge pas (état `SUIVI choix`). La page montre l'image de la
   caméra et un cadre numéroté sur chaque personne vue ; la plus proche est proposée (cadre
   plein).
2. Toucher un cadre (commande `choisir <numéro>`), ou « C'est moi » pour la proposée : le
   regard apprend cette personne (2 s) et le robot la suit.
3. « Changer de personne » (commande `suivre` pendant un suivi) : il freine et redemande.
   STOP reste toujours là.
- Chemin de la désignation : page → répartiteur (rôle Suivi) → `/argos/regard/designer`
  (`choix`, ou le numéro) → nœud « regard ». Le regard publie le mode `choix` avec les cadres
  (`pistes`, en fraction de l'image) et le numéro proposé (`proposee`), format dans `cible.py`.
- Personne choisie en 60 s, sinon le suivi s'arrête. Un numéro qui n'est plus dans l'image
  est oublié après 2 s.
- L'image n'est envoyée que pendant le choix, panneau affiché (le nœud « camera » la sert
  déjà en JPEG : rien n'est réencodé). Ensuite, le suivi ne dépend plus de la page.
- Mode « essai » du regard (`mesurer.py`) : il prend toujours la plus proche, sans page.
- Tests : rôle (pas de roulage pendant le choix, choix refusé si déjà suivie, changer,
  60 s sans choix), regard (cadres, numéro, personne absente oubliée), page (cadres sur
  l'image, choisir la personne 2 la fait suivre, changer, STOP).
- Simulation (`banc/faux_regard.py`, qui choisit maintenant « 1 » lui-même) : marche
  1,16 m derrière, cachee 1,43 m, perdue fin seule, muet arrêté 1,0 s après le silence ;
  avec la vraie page : choix par « C'est moi », suivi à 1,42 m, STOP arrêté 0,44 s après.
  Service revérifié 18 sur 18.

### Étape 8 : sur Argos

Mesure : `banc/mesurer_suivi.py` sur le Pi (n'envoie rien, écoute seulement) ; chiffres dans
`~/argos_essais/suivi`, hors du dépôt.

**8a (2026-12-21), première sortie.** Choix sur la page : bon, rien ne roule avant. Nav2 un
ordre toutes les 100 ms avec la détection, aucune alerte ; 2,4 cœurs sur 4 (regard 1,1) ;
arrêt 0,36 s après la fin. La personne a reculé quand le robot approchait : il l'a suivie à
environ 1 m, sans à-coups visibles, puis l'a perdue dans un couloir sombre. Corrigé ensuite :
- pendant le choix, la tête restait à l'horizontale (la caméra ne voyait que les pieds) :
  elle regarde maintenant droit devant, levée vers le torse à 2 m (`visee.regard_de_choix`) ;
- quand la personne venait vers lui, il restait sur place : il recule maintenant, tourné
  vers elle, jusqu'à environ 1 m ; si derrière lui n'est pas libre, il s'écarte sur le côté ;
  coincé, il s'arrête et le signale (`suivre.py`, idée reprise du Following Server de Nav2,
  qui ne fait que reculer en ligne droite sans regarder les obstacles). MPPI roule déjà en
  arrière (`vx_min` -0,35) et le collision_monitor surveille à 360°. Simulation (cas
  `approche`, elle revient jusqu'à 0,3 m) : recul de 0,65 m, jamais à moins de 0,64 m
  d'elle, arrêt à 0,95 m. Le pas de côté n'est essayé que dans les tests.
- vitesse : 0,7 m/s pendant le suivi (plafond des roues, `base.yaml` ; 0,5 pour le Service),
  réglée au début du suivi et rendue à la fin, comme la marge (`nav_libre.py` : `vx_max` de
  MPPI et `max_velocity` du lisseur, paramètres dynamiques vérifiés dans le code de Jazzy et en
  simulation). En simulation, le robot reste vers 0,46 m/s : son but n'est qu'à 1 m environ
  devant lui, MPPI ralentit en approchant.
- À voir : la perte dans le noir (luminosité) ; le robot qui ne la retrouvait plus, sans doute
  appris sur ses pieds (à revoir avec la tête levée).

**8b (2026-12-21), salle éclairée.** Suivi de 114 s, fin « personne perdue ». Recul vu
(jamais sous 0,46 m), 0,67 m/s au plus, 2,4 cœurs (60 % du Pi, attendu : détection à
10 images/s ; Nav2 sans alerte). 17 pertes, presque toutes à moins de 1 m : la caméra n'y
détectait plus personne (34° de champ en hauteur, tête bridée à 35°). Une fois perdue, la
personne n'était plus reprise, même devant le robot. Corrigé ensuite :
- distance gardée 1,5 m (1 m avant), seuils qui en dépendent recalculés ; tête jusqu'à 45° ;
- recul par morceaux de 0,45 m : avec un chemin plus long, MPPI préférait la marche avant et
  faisait demi-tour (vu en simulation). Simulation `approche` : recul de 1,17 m sans tourner,
  jamais sous 0,86 m, fin à 1,47 m ; `marche` 1,69 m, `cachee` 1,82 m ;
- à mesurer : le regard publie la meilleure preuve de reconnaissance (`preuve`) ;
  `mesurer_suivi.py` dit si quelqu'un est vu sans être reconnu pendant une recherche.

**8c (2026-12-21), à 1,5 m.** Suivi 37 s (environ 2 m), perdue une fois au bout de 17 s,
jamais reprise : pendant la recherche, quelqu'un était vu 58 % du temps, mais la preuve de
reconnaissance restait négative (au mieux -0,03 ; en suivant : +0,23). Constat en essai :
pendant le choix, la tête restait à 23°, la personne n'était vue qu'à moitié.
Corrigé : pendant le choix, la tête se lève vers le haut du corps de la personne proposée
(son cadre coupé en haut : elle monte, jusqu'à 45°), avec le même calcul que pendant le
suivi (`visee.levee_vers`) : la personne est apprise et reconnue avec le même cadrage. Un
corps entier est impossible de près : 34° de champ en hauteur, il faudrait environ 3 m.

**8d (2026-12-21).** Même défaut : une fois perdue, la personne n'est jamais reprise (preuve
au mieux -0,06 en cherchant, +0,24 en suivant). Une détection douteuse (preuve -0,12, à
0,7 m) est devenue la « dernière position connue », à 1 m de la vraie. Hypothèse : l'album
des autres contient des images de la bonne personne. À mesurer avant de corriger : le regard
publie aussi les deux ressemblances (`bonne`, `autre`) ; `mesurer_suivi.py` donne leurs
médianes en suivant et en cherchant.

**8e (2026-12-21), croisements et rotations.** Suivi de 262 s, il suit dans les virages et
retrouve la personne après un tour complet, mais tard : dans la plupart des recherches,
quelqu'un est vu dès la première image, puis 2 à 15 s passent avant la reprise.
Ressemblances (médianes) : en suivant, 0,78 à l'album « toi » et 0,64 aux autres ; en
cherchant, environ 0,67 aux deux, sous le seuil de reprise (0,69). L'album des autres
n'est donc pas contaminé : c'est la ressemblance à la bonne qui chute (angle de vue,
flou de la rotation, pénombre). Lors d'un essai précédent, il a suivi une autre personne
passée devant ; une image qui ressemblait plus aux autres (0,85) qu'à la bonne (0,70)
avait été effacée par la moyenne.

Étude (sources : OCLReID de Ye et al. RA-L 2024, Koide et al. RAS 2020, TPT-Bench)
et ordre retenu :
1. caméra : elle ralentissait dans la pénombre (pose longue, flou en tournant) ; réglage
   `cadence_fixe` du nœud « camera » (à vérifier sur le robot) ;
2. veto : une seule image qui ressemble nettement plus aux autres fait lâcher la personne
   suivie. Sur les scènes enregistrées (`identite/juger.py`) : 0,6 s sur une mauvaise
   personne au lieu de 2,9 s, suivi inchangé. Essayé puis retiré : douter quand la
   distance saute plus vite qu'une personne ne marche (1,2 s au lieu de 0,6 s) ;
3. à venir : classeur « toi contre les autres » appris en marche (OCLReID, Apache-2.0),
   reprise après 5 images de suite, tour complet de la personne au départ. Il faut
   d'abord enregistrer des recherches avec rotation, en pénombre : aucune scène actuelle
   ne les contient.

**Validé (2026-12-22, campus de l'UQAM).** Lieu dégagé, éclairage uniforme, des gens autour :
le suivi a très bien fonctionné ; quand il perdait de vue la personne suivie, il ne
suivait personne d'autre jusqu'à la retrouver. Cartographie et Service aussi, fiables. Caméra à cadence
fixe : même luminosité qu'avant en lumière normale (86 contre 80 sur 255), 15 images/s.
Décision : le suivi est validé tel quel ; on n'y revient que si le terrain montre une
limite. Piste connue, prête si besoin : la reprise lente dans la pénombre (point 3
ci-dessus, commencer par enregistrer des recherches avec rotation).

**Jumeau en simulation (paquet `argos_simulation`).** Argos (mêmes dimensions, LiDAR, caméra
de la tête, vrais réglages Nav2) dans une maison Gazebo, avec un mannequin déplacé le long
de 4 parcours ; regard simulé (identité parfaite). Avec le déplacement d'Argos : 77 à 100 % du
temps entre 1 et 2,5 m, aucun contact. `follow_point` de Nav2 essayé puis abandonné
(12 à 66 %, le robot s'arrête une fois le but atteint).

### Coordination tête + corps (étapes 6 à 8)

Objectif : aussi fluide que le suivi de balle (`essais/suivi_corps/`), dont on reprend les
principes. La difficulté nouvelle : 10 images par seconde au lieu de 30, et environ 0,1 s de
retard au lieu de 0,03.

| Situation | Tête | Corps |
|---|---|---|
| Personne vue | vise sa position prédite, en continu, sans attendre l'image suivante | Nav2 |
| Le corps tourne | tourne d'autant dans l'autre sens, d'après l'odométrie | Nav2 |
| Détour autour d'un obstacle | continue de regarder la personne | suit le détour |
| Robot arrêté, personne qui tourne autour | la suit | pivote doucement avant que la tête arrive en butée (45°) |
| Personne proche | se lève | s'arrête |
| Personne cachée | regarde où elle a disparu, puis cherche de ce côté | y va ; ne tourne qu'ensuite |

- La tête et le corps utilisent la même position prédite : celle de `Cible` (`visee.py`),
  publiée par le nœud « regard » (étape 7b), que lit le rôle Suivi (étape 7c).
- Repère de la balle : 34 px d'écart médian pour un objet à 50-100 °/s, soit environ 4,5°.
- La fluidité se mesure : écart de la tête, butées, inversions de sens du corps. L'essai 3
  ne l'a pas fait, et la tête n'y était pas simulée.

Les anciennes étapes avec l'objet vert sont retirées : détection de la personne et
déplacement sont déjà validés sans lui.

## Essai 1 : distance par le LiDAR

`distance_personne.py` (sur le Pi, robot immobile), `--reel` = distance au
mètre ruban, du centre du LiDAR au devant des chevilles.

Résultats (2026-12-19, une personne, 10 s par mesure, environ 100 tours) :

| Mètre ruban | LiDAR | Erreur | Variation | Points (deux jambes) |
|---|---|---|---|---|
| 1 m | 1,025 m | +2,5 cm | 0,8 cm | 24 |
| 1,5 m | 1,579 m | +7,9 cm (pire 9,3) | 1,8 cm | 15 |
| 2 m | 2,087 m | +8,7 cm (pire 9,4) | 1,4 cm | 11 |
| 1,5 m, en marchant sur place | 1,534 m | +3,4 cm (pire 14,6) | 17,5 cm | 17 |

Les deux jambes sont vues dans tous les tours. En marchant, chaque jambe avance et recule
(1,46 à 1,76 m) : 92 % des tours restent sous 10 cm d'erreur. Lisser la distance sur
environ 1 s avant de la donner à Nav2. Pas encore essayé : une personne qui s'éloigne.
Immobile, l'erreur est toujours dans le même sens et stable : origine non établie
(LiDAR, ou mètre ruban arrêté aux orteils alors que le LiDAR voit le tibia, à 16 cm du
sol). Sans gravité pour suivre à 1 m.
Limite : le script prend l'objet étroit le plus proche ; un pied de table passerait pour
une jambe. C'est la caméra qui dira où regarder.

## Essai 2 : détection sur le Pi (2026-12-19)

Choix retenu après relecture critique : **YOLO26n** (le plus précis des petits modèles
comparés ; en secours NanoDet-Plus, licence libre) avec le moteur **NCNN**. Modèles
convertis au format de la caméra (16:9), en 384 x 640 et 192 x 320.

À mesurer : images/s et retard de la réponse, avec 1 à 4 cœurs, Nav2 en marche ; part des
images où la personne est vue à 1, 2 et 3 m, de face, de dos, de profil, jambes seules ;
fausses détections, pièce vide. Page du robot fermée : un seul programme tient la caméra.

Installation, hors du dépôt, dans `~/argos_ia` sur les deux machines :
- PC (Python 3.12, environnement `venv`) : `pip install ultralytics ncnn==1.0.20261020
  pnnx==20260526`, puis `yolo export model=yolo26n.pt format=ncnn imgsz=384,640`
  (renommer le dossier produit avant l'export suivant, qui l'écraserait).
  Garder cette version de `pnnx` : la suivante produit des modèles qui plantent
  (https://github.com/pnnx/pnnx/issues/293).
- Pi : `python3 -m venv --without-pip --system-site-packages ~/argos_ia/venv`, puis le
  paquet `ncnn` (aarch64, Python 3.12) téléchargé par le PC et décompressé dedans.
  OpenCV, NumPy et rclpy restent ceux du système. Dossiers des modèles dans
  `~/argos_ia/modeles`.

Script : `vitesse_detection.py` (usage en tête de fichier). Ses cadres sont ceux
d'Ultralytics à 1 px près en 384 x 640 (deux photos d'exemple). 256 x 448 ajouté ensuite.

### Vitesse (robot immobile, Nav2 à l'arrêt, aussi vite que possible)

| Modèle | 1 cœur | 2 cœurs | 3 cœurs | 4 cœurs |
|---|---|---|---|---|
| 384 x 640 | 9,1 images/s | 10,4 | 9,3 | 8,1 |
| 192 x 320 | 37,8 images/s | 43,2 | 40,0 | 33,8 |

Un seul cœur suffit : le deuxième apporte 14 %, les suivants ralentissent.

### Une personne, tête à +20°, 1 cœur, 10 images/s demandées, seuil 0,4

Part des images où elle est vue (confiance médiane) :

| Cas | 384 x 640 | 192 x 320 |
|---|---|---|
| 1 m, de face | 100 % (0,71) | 100 % (0,78) |
| 1 m, de dos | 100 % (0,64) | 100 % (0,77) |
| 1 m, de profil | 97 % (0,67) | 100 % (0,67) |
| 2 m, de dos | 100 % (0,90) | 100 % (0,85) |
| 3 m, de dos | 100 % (0,90) | 100 % (0,71) |

Hauteur de la tête, à 1 m de face : horizontale 29 % et 91 % ; +10° 100 % et 92 % ;
+20° et +30° 100 % partout.

### Pièce vide et coût

| Modèle | Fausses détections (30 s) | Retard, 95 % sous | Processeur |
|---|---|---|---|
| 384 x 640 (9,3 images/s) | 0 % des images | 149 ms | 1,04 cœur |
| 384 x 640 à 5 images/s | 0 % (15 s) | 147 ms | 0,56 cœur |
| **256 x 448** (10 images/s) | 0 % | 95 ms | 0,62 cœur |
| 192 x 320 (10 images/s) | **66 %** | 70 ms | 0,32 cœur |

192 x 320 écarté : il prend un objet immobile de la pièce pour une personne (confiance
jusqu'à 0,63, autant que de vraies détections : monter le seuil ne suffit pas).
**256 x 448 retenu** : à 1 m de profil, personne vue dans 100 % des images (0,77), retard
95 % sous 93 ms.

### Nav2 en marche (256 x 448, 1 cœur, trajets entre couloir2 et couloir4)

| | Sans détection (3 trajets) | Avec détection |
|---|---|---|
| Nav2 | 10,0 Hz | 10,0 Hz, plus long écart 122 ms |
| Détection | | 10,0 images/s, retard 95 % sous 102 ms |
| Processeur (détection), température | | 0,66 cœur, 64 °C au plus |

Les 7 trajets ont réussi. Pendant ces 45 s, une « personne » est vue dans 10 % des images
(confiance médiane 0,54, directions de -35° à +32°). Explication probable, non vérifiée :
une personne suivait le robot à distance, et deux étaient assises sur un canapé.

À retenir pour « suivre » : la caméra voit aussi des personnes que le LiDAR ne voit pas
(assises, jambes au-dessus de 16 cm). Ne suivre que quelqu'un vu par les deux : caméra,
et jambes du LiDAR dans la même direction.

Corrigé à l'étape 5 (`geometrie.py`, aujourd'hui dans `argos_vision`) : à 3 m, la caméra plaçait la personne à -4,4°,
le LiDAR à environ -1°. La focale supposée (871 px) était fausse : 1178 px, et 1,25° de
décalage. Erreur médiane maintenant : 0,6°. `vitesse_detection.py` garde l'ancienne valeur.

## Essai 3 : suivre en évitant les obstacles, sans carte (simulation, 2026-12-20)

Vrai Nav2, vrais réglages du robot (`nav2_robot.yaml`) plus `banc/suivi.yaml` (fichier de
l'époque, repris dans `config/nav2_suivi.yaml`). Personne à
0,4 m/s : deux jambes vues par le LiDAR, position bruitée et en retard, perdue derrière un
mur. **Supposé acquis : c'est toujours la bonne personne** (étape 5).

| Cas | Rejointe, banc 2D (3 essais) | Écart médian | Au plus près d'un obstacle | Gazebo (1 essai) |
|---|---|---|---|---|
| Ligne droite | 3 sur 3 | 1,4 m | | ✔ 1,4 m |
| Cartons à contourner | 3 sur 3 | 1,9 m | 18 cm | ✔ 2,1 m, à 8 cm |
| Porte, puis mur qui la cache | 3 sur 3 | 1,4 m | 8 cm | ✔ 1,5 m, à 8 cm |
| Couloir en L | 3 sur 3 | 1,7 m | 29 cm | ✔ 1,6 m, à 27 cm |
| Carton posé devant le robot en marche | 3 sur 3 | 2,9 m | 27 cm | ✔ 3,0 m, à 21 cm |
| Demi-tour de la personne | 3 sur 3 | 1,4 m | | ✔ 1,4 m |
| Passage de 30 cm (2 fois la largeur d'Argos) | 3 sur 3 | 1,9 m | 6 cm | ✘ arrêté à 30 cm, sans contact : le TurtleBot3 y est trop large (44 cm) |
| Passant qui coupe la route | 3 sur 3 | 1,4 m | **touché 3 fois sur 3**, à 0,4 m/s | **touché** |

Écart mesuré du centre du robot à la personne. À 0,8 m/s (9 essais), la personne prend de
l'avance (3 à 5 m) et n'est rejointe que lorsqu'elle s'arrête, toujours sans contact.

Le banc 2D calcule les mouvements du robot, sans glissement ni inertie. Gazebo le confirme
avec un autre robot, le TurtleBot3. À ce stade, rien n'avait encore roulé sur Argos
(voir étape 8).

Réglages comparés (3 essais par cas) : marge douce de 0,5 m retenue (avec 0,25 m, il suit
de plus près, mais passe à 6 cm des cartons au lieu de 18) ; 3 cm ajoutés au contour du
robot écartés (il ne passe plus dans le passage étroit).

Le banc 2D et sa version Gazebo avec le TurtleBot3 (`suiveur.py`, `banc/banc.py`,
`banc/serie.sh`, `banc/bilan.py`, `banc/gazebo.launch.py`, `banc/suivi.yaml`) ont été
retirés le 2026-12-26, remplacés par le jumeau d'Argos (`ros2 run argos_simulation essai
<parcours>`) ; ils restent dans l'historique git (dernière version : commit 19d3b40).

Relancer le vrai rôle Suivi (7c), PC Ubuntu, `export ROS_DOMAIN_ID=42` : simulation
d'Argos lancée (`ros2 launch argos_mission argos.launch.py`), puis
`python3 essais/suivi_personne/banc/faux_regard.py marche` (ou `cachee`, `perdue`, `muet` ;
`page` : « Suis-moi » et STOP depuis la vraie page).

## Étape 4 : enregistrer de vraies personnes

Script : `enregistrer.py` (usage en tête de fichier), sur le Pi. Le robot ne roule pas. La
tête se lève : ça enregistre ; elle se baisse : fini. Le script dit « BON » ou « À REFAIRE ».

Deux personnes : A est suivie, B est l'autre. Robot au sol, au moins 5 m libres devant lui,
une porte visible. Une minute par scène (environ 100 Mo).

| Scène | Ce qu'on fait | Ce qu'elle apprend |
|---|---|---|
| `seul` | A s'éloigne jusqu'à 5 m, revient, deux fois, à son allure normale | distance en marchant, portée réelle |
| `tourne` | A marche en travers, de profil, s'arrête, fait demi-tour, s'accroupit | changements d'allure et de forme |
| `porte` | A sort par la porte, reste cachée 5 s, revient ; trois fois | la retrouver |
| `croisement` | A reste devant ; B passe entre A et le robot, quatre fois | ne pas sauter sur B |
| `ensemble` | A et B marchent côte à côte, échangent leurs places | séparer deux personnes proches |
| `remplacement` | A sort ; B reste seul 10 s devant le robot ; A revient | ne pas suivre B à la place de A |
| `semblables` | comme `croisement`, A et B en vêtements de même couleur | le cas le plus dur |

Enregistré le 2026-12-20 dans une chambre (environ 3 m libres, au lieu de 5), porte sur un
couloir : 15 images/s et 10 tours de LiDAR par seconde dans toutes les scènes. En plus des
sept scènes, `derriere` : B passe derrière A (couloir sombre, A trop près). Dans `seul`,
A n'a pas la même tenue que dans les autres. Pas encore enregistré : dehors, en plein
soleil, dans un grand espace vide.

Les fichiers restent hors du dépôt, qui est public : on y voit des personnes.

## Étape 5 : garder la bonne personne (2026-12-20)

Sur les 8 scènes, 10 images par seconde, avec le détecteur du robot. Au départ, on montre au
robot la bonne personne (A). Dossier `identite/` : `extraire.py` (détections, une fois),
`juger.py` (la comparaison). La méthode, `bonne_personne.py`, est dans `argos_vision`.

| Méthode | A suivie quand elle est visible | Temps sur la mauvaise personne | dont en se croyant sûr |
|---|---|---|---|
| Position seule | 58 à 100 % | 103,5 s | 103,5 s |
| Couleurs des vêtements | 93 à 100 % | 7,8 s | 5,6 s |
| **OSNet x0,25 (retenu)** | 80 à 100 % | **2,9 s**, 1,1 s d'affilée au plus | **0,1 s** |
| OSNet x1,0 (plus gros) | 80 à 100 % | 3,3 s | 0,7 s |

- Scène `semblables` (mêmes habits) : 91 %, aucune erreur.
- Coût sur le Pi : 5,4 ms par personne et par image, un cœur (NCNN).
- Pendant un doute, la méthode le dit (`sure`) : la tête regarde, le robot n'avance pas.
- 80 % : scène `seul`. Parti des jambes vues de très près, le robot ne reconnaît plus le corps
  entier au loin ; il s'arrête, sans erreur. Démarrer « suis-moi » à 1,5 m ou plus.
- Réglages : en faisant varier chacun, l'erreur reste entre 2,9 et 3,4 s, sauf si la marge
  entre A et les autres est trop petite (6 s).

Ce qui a compté, dans l'ordre : comparer aux autres personnes et pas seulement à A ;
n'apprendre A qu'avec 1 s de retard (sinon, quand B sort de derrière A, le robot apprend B :
23 s d'erreur) ; comparer à la même distance, donnée par le LiDAR.

**Limites** : une seule paire de personnes, une seule pièce, et les réglages ont été choisis
sur ces mêmes scènes. À refaire avec d'autres personnes, dehors, et robot en mouvement.

OSNet : code et poids sous licence MIT (https://huggingface.co/kaiyangzhou/osnet, fichier
`osnet_x0_25_msmt17_combineall`), mais appris sur MSMT17, données prévues pour la recherche.
Le modèle publié par Arm pour le Pi 5 ne convient pas : il reconnaît des objets, pas des
personnes. Conversion sur le PC : PyTorch, puis ONNX, puis `pnnx` ; écart nul en pratique
(0,9999). Fichiers dans `~/argos_ia/modeles/osnet_x0_25`.

## Étape 6 : le regard (2026-12-20)

Dossier `regard/` : `rejouer.py` (essai sur les scènes enregistrées, tête simulée), et les
mesures sur Argos. Le code du regard (`visee.py`, `flux.py`, le nœud) est passé dans
`src/argos_vision` à l'étape 7b ; les chiffres ci-dessous viennent du nœud d'essai d'alors.

| Rejeu, 398 s de marche | Écart médian | 95 % sous |
|---|---|---|
| Corps immobile | 0,6° | 3,2° |
| Corps à 60 °/s, en visant là où l'image montre la personne | 14,1° | 19,9° |
| **Corps à 60 °/s, direction prédite et corps compensé** | **2,0°** | **8,2°** |

Personne cachée : dans les 22 disparitions enregistrées, elle revient à moins de 13° de
l'endroit où elle a disparu. La tête surveille donc cet endroit, puis, après 2 s, cherche
de ±22° autour, du côté où la personne partait, sans qu'il sorte de l'image.

Mesures sur Argos, tête seule (`retard_image.py`, `etalonner_tete.py`) :
- l'image reçue montre l'angle annoncé 40 ms plus tôt, détection en marche (20 à 35 ms
  sans elle) : aucune file d'images en attente ;
- 1° annoncé = **0,855°** réel (0,93 supposé) : la tête couvre ±38°, pas ±45° ;
- environ 0,12 s de l'ordre au mouvement.
- `regard.py`, personne devant : 10 images/s, réponse en 71 ms, 0,79 cœur.

### Avec une personne, 60 s, tête seule

| | Essai 1 | Essai 2 (après corrections) |
|---|---|---|
| Debout et visible : suivie | 99 % des images, jusqu'à la cachette | **99 %** |
| Écart au centre, médian / 95 % sous | 1,7° / 7,8° | 2,1° / 7,7° |
| Retrouvée après s'être cachée | non | **2 fois sur 2, environ 0,6 s après son retour** |
| En butée | 32 % du temps | 3 % |

La simulation, rejouée sur la marche de l'essai 1, donne 1,6° / 7,8° : on peut régler dessus.
Corrigé entre les deux essais :
- pistes suivies par rapport au sol : la tête qui tourne vite faisait perdre la piste ;
- personne coupée par le bord : on estime son vrai milieu ;
- on ne prédit que la moitié de sa marche : la tête dépassait aux demi-tours ;
- personne visible mais pas reconnue : la tête se tourne vers elle pour vérifier.

Essai 2, de 44 à 52 s : personne basse (accroupie ou penchée) à 1 m, pas reconnue, et la tête
se levait trop. La hauteur suit maintenant le haut de la personne ; **pas encore réessayé**.
Accroupie, elle n'est pas reconnue : la tête la regarde, le robot n'avancerait pas.

Un objet à 3,5 m est parfois détecté comme une personne : toujours refusé par l'empreinte.

### Avec une personne, corps qui pivote

`retard_corps.py` (pièce immobile) : l'image montre le cap des roues 15 ms plus tôt, à 40 comme
à 60 °/s ; 1° compté par les roues = 1,00° réel.

`regard.py --pivot 40`, 40 s, personne immobile puis en marche, à environ 1,6 m. Le corps a
dépassé la consigne : ±27° et jusqu'à 76 °/s.

- Personne reconnue dans 100 % des images. Immobile, elle est située au même endroit à 1,1°
  près (écart type) malgré la rotation.
- Tant que la tête peut l'atteindre (74 % du temps) : écart **2,2°** médian, 8,4° (95 %).
- Le reste du temps, la personne était au-delà des 38° de la tête : en butée. **Le corps doit
  donc tourner avant** (étapes 7 et 8), la tête ne suffit pas.
- Retard régulier de 55 ms pendant les rotations : corrigé ensuite (`AVANCE_CORPS`). En rejeu,
  l'écart médian passe de 3,6 à 2,0°, mais pas celui des demi-tours brusques (95 % : 8°).
  Pas encore réessayé. Nav2 limite le corps à 29 °/s : bien moins dur que cet essai.

## Problèmes rencontrés

1. **Une surface plate prise pour une jambe** (à 38 cm devant le robot).
   Causes : coupée aux bords de la zone regardée (±20°), elle paraissait étroite ; et
   quelques points sans réponse (`inf`), dans un tour sur deux, la coupaient en deux.
   Solution : découper les objets sur ±90° et garder ceux dont le milieu est devant ;
   tolérer un trou de 3 cm dans un même objet (pas un nombre de points : l'écart entre
   deux points grandit avec la distance).
2. **Mesure qui varie de 13 cm à 1 m** (médiane 1,095 m). La personne bougeait sans doute
   encore après avoir écrit « prêt » : même place, mesure suivante à 1,025 m, stable.
   Solution : attendre 10 s avant de mesurer.
3. **Installer `python3-venv` sur le Pi aurait mis à jour le Python du système** (11
   paquets, vu en simulant avec `apt-get install -s`). Solution : environnement créé
   sans pip, `ncnn` copié depuis le PC.
4. **À 3 m, le script de l'essai 1 annonçait 2,63 m.** Il avait pris un objet étroit plus
   proche, à 17° sur la droite ; les jambes étaient bien à 3,00 m, presque en face.
   Solution : ne chercher les jambes que dans la direction donnée par la caméra.
5. **La simulation a envoyé des commandes au vrai robot** (même réseau, même domaine
   ROS). Le robot en veille s'est réveillé, s'est cru en (0, 0) et a chargé un serveur de
   Nav2 de la simulation ; il n'a pas roulé. Solution : `argos.launch.py` met la
   simulation dans le domaine 42 (le robot est sur 0), vérifié : aucun nœud visible sur le
   domaine 0. Autres terminaux : `export ROS_DOMAIN_ID=42` ; les bancs (`faux_regard.py`,
   `argos_simulation essai`, et `banc.py` à l'époque) refusent de démarrer sinon.
   Programme du robot relancé ensuite.
6. **Messages de ROS perdus sur le PC**, erreur « open_and_lock_file failed ». Le serveur
   de la page d'une simulation mal arrêtée tenait des verrous de la mémoire partagée.
   Solution : arrêter aussi `serveur_page.py`, puis `fastdds shm clean`.
7. **Dans un espace vide, le robot calait puis suivait à 4 m** (Gazebo, essai 3). Nav2
   n'efface pas un obstacle quand le LiDAR ne voit rien derrière (`inf_is_valid: false` par
   défaut) : la personne laissait une traînée d'obstacles fantômes devant le robot.
   Solution : `inf_is_valid: true` dans `suivi.yaml` (aujourd'hui `config/nav2_suivi.yaml`),
   comme l'exemple officiel sans carte.
   Écart ramené de 4,0 à 1,4 m. `nav2_params.yaml` (Service) a le même défaut, non corrigé :
   sans effet près des murs, à tester dans un grand espace.
8. **L'angle de la tête n'arrivait que 4 fois par seconde** au lieu de 20, avec jusqu'à 0,2 s
   de retard. `liaison_tourelle.py` attendait 256 octets avant de lire. Solution : lire ce
   qui est arrivé ; test ajouté, il échoue avec l'ancien code. Même défaut, plus petit (50 ms),
   pour les compteurs des roues (`carte_yahboom.py`) : corrigé aussi.
