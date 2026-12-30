# Essais : tête et corps ensemble

But : que la tourelle (tête) et les deux roues (corps) forment un seul système qui
cherche, suit et rejoint un objet vert, de façon fluide. Essai hors du projet ROS,
comme `essais/tourelle/`. Il a servi de base au nœud « regard » (`argos_vision`) et au
rôle Suivi, qui suivent une personne (`essais/suivi_personne/`).

## Principe

- La tête est rapide (30 corrections par seconde, recentrage en 0,3 s), le corps est
  lent (0,2 à 0,3 s pour changer de vitesse) : la tête vise, le corps suit la tête.
- La direction de l'objet est estimée par rapport au sol : angle de la tourelle +
  effet des mouvements du corps, mesuré par les encodeurs 175 fois par seconde. Dès
  que le corps pivote, la tourelle contre-tourne, sans attendre l'image.
- Le corps est commandé en continu, avec une accélération limitée : pas de seuils
  de départ et d'arrêt.

## Fichiers

Sur le Pi, garder la même disposition que le dépôt (`essais/tourelle/` à côté de
`essais/suivi_corps/`) : les scripts importent `suivi_fluide.py`. Arrêter
`pont_moteurs` avant (un seul programme à la fois sur la carte moteurs).

- `base.py` : liaison avec les roues ; seul, aller-retour en rotation, consigne contre mesure.
- `mesure_retard.py` : retard entre la caméra et les encodeurs.
- `etalonnage.py` : distance de l'objet d'après sa taille (le robot recule de 25 cm, ses
  encodeurs servent de mètre ruban). `etalonnage_gain.py` : rotation de la tête par degré
  de rotation du corps, selon la distance.
- `tete_corps.py` : programme principal. `--essai pivot --comparer` (va-et-vient du corps,
  avec puis sans compensation), `--essai suivi --duree 60`, `--essai rejoindre`,
  `--essai vitesses` ; `--journal fichier.csv` (une ligne par image), `--flux` (port 8081).
- `analyse.py` (journal de pivot : erreur de gain et de retard), `bilan_suivi.py` (écart
  selon la vitesse de l'objet, agitation, butées), `journaux/` (CSV bruts du Pi).
- `rejouer_estimateur.py`, `simuler_corps.py` : rejouent un journal sur le PC pour
  comparer des réglages sans refaire l'essai (problèmes 4 et 5).

## Mesures (2026-11-14, objet vert à 30 cm, carrelage)

- `base.py`, rotation à ±86 °/s : les roues suivent après 0,25 s, dépassement au
  départ (123 °/s pendant 0,1 s), puis ±10 °/s autour de la consigne ; arrêt et
  inversion en 0,15 s. 175 relevés de lacet par seconde.
- Retard caméra par rapport aux encodeurs : **0,03 s** (4 mesures, 0,025 à 0,04).
  Pour la tourelle c'est 0,08 s : l'ESP32 annonce une position que le servo n'a pas
  encore atteinte. Le lacet prédit le glissement du décor à 0,8 px près par image.
- Distance = **11,0 / rayon** (m, px), droite ajustée à 1,4 cm près sur 198 relevés.
- Un degré de rotation du corps fait glisser l'objet de **8,18 + 0,067 x rayon**
  pixels (10,5 px à 31 cm, 9,5 px à 54 cm) : la caméra est en avant de l'axe des
  roues, elle se déplace de côté quand le corps pivote.
- Compensation, corps en va-et-vient (inversion chaque seconde), objet immobile :

  | Rotation du corps | Écart médian | 9 fois sur 10 sous | Sans compensation (médian / 9 sur 10) |
  |---|---|---|---|
  | 30 °/s | 5 px | 23 px | |
  | 60 °/s | 14 px | 35 px | 46 px / 122 px |
  | 90 °/s | 40 px | 68 px | |

  Objet vu sur 239 images sur 239 dans tous les cas. 100 px = 13° environ.

- Alignement, objet à 24° sur le côté (35 cm) : corps aligné à 5° près en 0,4 s, aucune
  inversion, puis objet à 0 px du centre.
- Suivi en rotation, objet déplacé à la main autour du robot (40 à 50 cm, 30 à 40 °/s en
  médiane, pointes à 100 °/s, changements de sens fréquents) :

  | | Essai 1 | Essai 2 | Essai 3 (objet au bout d'un fil) |
  |---|---|---|---|
  | Changement | départ | nouvel estimateur de vitesse | nouvelle loi du corps, images douteuses ignorées |
  | Écart médian, objet à 20-50 °/s | 49 px | 30 px | 24 px |
  | Écart médian, objet à 50-100 °/s | 97 px | 39 px | 34 px |
  | Retard équivalent de la tête | 253 ms | 90 ms | 64 ms |
  | Tourelle en butée | 4,5 % | 4,8 % | 0 % |
  | Inversions du corps par 10 s | 6,7 | 12,3 | 6,8 |
  | Agitation de l'ordre au corps | 144 °/s² | 295 °/s² | 187 °/s² |

  Objet jamais perdu plus de 0,2 s dans les trois essais, une fois vu.
- Rejoindre et suivre (`--essai rejoindre`, 40 s, objet au bout d'un fil) : vu sur 1191
  images sur 1213, plus longue perte 0,07 s ; 8 px du centre en médiane (9 fois sur 10 sous
  37 px) ; 4,4 m roulés dont un demi-tour de 200° ; 6 inversions avant/arrière. À 0,25 m/s
  le robot se laisse distancer (objet à 0,97 m pour 0,40 m visés) ; à 0,15 m/s en arrière,
  il recule trop lentement (objet venu à 0,16 m).
- Vitesses (`--essai vitesses --couples ...`), objet immobile, le robot recule seul jusqu'à
  1,0 m puis revient à 0,40 m ; dépassement mesuré par les encodeurs :

  | Avant / arrière demandés | Vitesse atteinte | Dépassement | Arrêt à | Écart image (médian / 9 sur 10) | Images perdues |
  |---|---|---|---|---|---|
  | 0,25 / 0,15 m/s | 0,29 / 0,18 | 0 cm / 3 cm | 0,42 m | 3 px / 6 px | 0 |
  | 0,35 / 0,25 m/s | 0,39 / 0,28 | 0 cm / 3 cm | 0,42 m | 3 px / 6 px | 0 |
  | 0,50 / 0,35 m/s | 0,52 / 0,38 | 0 cm / 0 cm | 0,42 m | 3 px / 9 px | 0 |
  | 0,70 / 0,50 m/s | 0,54 / 0,50 | 0 cm / 2 cm | 0,42 m | 4 px / 10 px | 0 |

  Rien ne se dégrade en ligne droite. Sur 60 cm, le robot n'a pas le temps de dépasser
  0,54 m/s (accélération 0,6 m/s², freinage 0,4 m/s²) : 0,70 m/s n'est pas validé.
  Retenu : 0,50 m/s en avant, puis aussi en arrière (`VITESSE_SUIVI`, `VITESSE_RECUL`,
  problème 6).
- Essai complet (`--essai rejoindre --duree 60`, 0,50 m/s, recherche active, objet
  promené, approché, caché, 2026-11-15) : 5,8 m roulés ; objet à 9 px du centre en
  médiane tant qu'il est vu ; recul jusqu'à 0,49 m/s quand l'objet approche (objet
  à moins de 30 cm pendant 8,3 s, au plus près 12 cm) ; première perte : retrouvé
  en 11,5 s (6 s de tête, puis 4 s de tour du corps) ; seconde perte : 6 s de tête,
  un tour complet en 9,4 s, puis arrêt « perdu ».

## Limite connue

Le robot suit la plus grande tache verte compacte : un autre objet vert dans la pièce peut
être pris pour la cible (vu dans une chambre) ; pendant une recherche, il faut 3 images de
suite pour dire « retrouvé ». Essai clos : le suivi d'une personne
(`essais/suivi_personne/`) a remplacé l'objet vert. Jamais faits : la recherche répétée
(critère : retrouvé 9 fois sur 10 en moins de 15 s ; une seule mesure, 11,5 s), et
l'alignement revérifié avec un objet à 40° sur le côté (critère : ±5° en moins de 3 s).

## Problèmes rencontrés

1. **La compensation était 10 % trop forte** (27 px d'écart médian à 60 °/s, quel que soit
   le réglage de l'avance). Diagnostic (`analyse.py`) : un objet immobile ne doit pas bouger
   par rapport au sol ; le reste se sépare en erreur de gain (proportionnelle à la rotation)
   et de retard (proportionnelle à la vitesse) : retard -3 ms, gain +10 %. Cause : premier
   étalonnage tourelle immobile, objet aux bords de l'image, où l'objectif déforme.
   Solution : `etalonnage_gain.py` mesure le gain pendant que la tête suit. Leçon :
   étalonner dans les conditions d'utilisation.
2. **La tourelle arrivait en butée** (médiane 21 px, mais 9 fois sur 10 sous 107 px
   seulement ; cible à sa limite de 150° sur 33 % des images, 8 px hors butée). Cause :
   va-et-vient du corps de 0 à +36° au lieu de ±18° (erreur de phase du script). Solution :
   va-et-vient centré ; sur le robot, le corps ramène la tourelle vers son centre.
3. **Objet non détecté sur les premières images.** La caméra règle sa luminosité pendant
   environ 0,5 s après son ouverture : attendre 1 s avant de mesurer.
4. **La tête traînait derrière un objet rapide** (essai 1 : 97 px à 50-100 °/s, soit 0,25 s
   de retard ; correct à l'œil, c'est le journal qui l'a montré). Cause : l'estimateur de
   `suivi_fluide.py` remet la vitesse à zéro dès que l'objet bouge de plus de 2° entre deux
   images ; réglé pour 31 °/s, il ne prédit plus rien quand l'objet accélère. Méthode :
   `rejouer_estimateur.py` rejoue l'enregistrement et compare des variantes sans refaire
   l'essai (erreur de prédiction : 49 px avant, 58 px sans vitesse, 26 px retenu).
   Solution : confiance dans la mesure qui grandit avec la surprise.
5. **Le corps tressautait** (essai 2 : 12 inversions par 10 s, objet presque immobile).
   Causes : la main cachait une partie de l'objet (rayon vu de 25, puis 8, puis 16 px,
   centre décalé), et le corps recevait la vitesse estimée de l'objet, bruitée par ces
   images. Méthode : `simuler_corps.py`, modèle du corps rejoué sur les enregistrements ;
   il retrouve les essais réels (4,4 % de butée contre 4,8 %, 70 inversions contre 68),
   donc il peut comparer 14 lois de commande. Solution : images douteuses ignorées (objet
   à moins de 60 % de sa taille habituelle) ; le corps réagit à l'angle de la tourelle et
   à sa variation. Prévu : butée 0,1 %, agitation -33 % ; mesuré (essai 3) : butée 0 %,
   agitation -37 %. Leçon : enregistrer chaque essai, un rejeu remplace dix essais.
6. **Le robot ne reculait pas assez devant un objet qui fonce sur lui** (0,50 / 0,35 m/s,
   8,1 m roulés : objet venu à 7 cm, perdu à 35 s, tourelle en butée à 45°). Cause : à 6 s,
   recul déjà au maximum (0,33 m/s) ; à 35 s, objet à 11 cm et de côté, et la règle « de
   côté, pivoter avant d'avancer » freinait aussi le recul. Solution : recul non freiné de
   côté, gain de recul doublé (2,5), recul à 0,50 m/s (2 cm de dépassement en ligne
   droite) ; pas revérifié avec l'objet en mouvement. À moins de 15 cm, un objet rapide
   sortira toujours du champ : la recherche prend le relais.

## À retenir pour le robot

- Carte moteurs : régulateur réglé sur `$MPID:0.8,0.6,0.5#` (voir
  `essais/moteurs/README.md`, problème 7). Sans ce réglage, rien de ceci n'est fluide.
- Les constantes (distance, gain) valent pour cet objet vert et cette position de
  la tourelle : à refaire si l'un des deux change.
