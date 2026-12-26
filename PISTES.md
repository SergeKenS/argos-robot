# Pistes pour la suite

Idées discutées depuis le 2026-11-15, mises à jour le 2026-12-26. **Rien n'est
décidé**, sauf ce qui est marqué fait. Le plan en vigueur reste la feuille de route
de `ETAPES.md` et l'architecture de `ARCHITECTURE.md`.

## Cas d'usage

Ce qui distingue Argos des autres robots Nav2, c'est sa tête. Ces cas d'usage
s'en servent. Du plus simple au plus ambitieux :

| # | Cas d'usage | Ce que fait le robot | S'appuie sur |
|---|---|---|---|
| 1 | « Suis-moi », puis « retourne à ta base » | Suit une personne, puis revient seul | **Fait** : rôle Suivi, validé le 2026-12-22 (`essais/suivi_personne/`), puis commande « base » du rôle Service |
| 2 | Ronde qui regarde | À chaque point de patrouille, la tête balaie la pièce ; la page signale ce qui a changé (porte ouverte, objet au sol, personne présente) | Patrouille + tête |
| 3 | « Trouve l'objet » | Visite les pièces une à une, cherche avec la tête, revient dire où il est | Recherche de l'objet perdu, étendue au bâtiment |
| 4 | Regard qui anticipe | La tête regarde vers où le robot va tourner, ou vers la personne qui lui parle | Tête seule ; coût faible, fort effet en démonstration |
| 5 | Objectifs écrits en phrases | « Va voir si la chambre 102 est libre » devient des étapes : aller, regarder, répondre | Interprète de texte (plus bas) |

Ordre conseillé : 2 ensuite (il réutilise presque tout l'existant), 4 comme
finition, puis 3 et 5.

Ces cas combinent plusieurs comportements : c'est la raison du découpage en
organes, compétences et rôles décrit dans `ARCHITECTURE.md`.

## Interprète de texte

On écrit une phrase, le robot la traduit en commandes qui existent déjà.

```
texte tapé dans la page ─> interprète ─> commandes existantes ─> répartiteur ─> robot
                               ^
                               └─ état actuel du robot + commandes permises
```

- **Un champ de texte sur la page**, à côté des boutons. Pas de voix.
- **L'interprète** est un nœud à part. Il reçoit la phrase, l'état du robot et la
  liste des commandes permises à cet instant. Il répond par une ou plusieurs
  commandes existantes (`appel chambre_101`, `patrouille`, `veille`...).
- **Ce n'est pas un état du robot.** C'est un utilisateur de plus, comme une
  personne devant les boutons. Il ne peut rien faire de plus qu'un bouton.
- **Le répartiteur ne change pas** : il refuse déjà ce que l'état courant n'autorise
  pas.
- **La page affiche ce qui a été compris** (« Compris : appel chambre_101 »), et le
  refus s'il y en a un.
- **Une phrase qui demande plusieurs choses** : les commandes sont envoyées l'une
  après l'autre, chacune attend la fin de la précédente.
- **Tests sans robot** : phrase donnée, commande attendue.

Deux choix à faire le moment venu :

1. **Où tourne le modèle d'IA.** En ligne : comprend très bien, peu de code, mais
   demande Internet et se paie à l'usage. Sur le Pi : marche sans réseau, mais un
   petit modèle comprend moins bien et charge le processeur (à mesurer).
2. **Confirmer ou non** avant un déplacement. Conseil : confirmer au début.

Ce qui augmente la difficulté : un modèle d'IA peut mal comprendre. D'où la liste
fermée de commandes, l'affichage de ce qui est compris et la confirmation.

## Passages étroits : capteurs de proximité

Constat en essai : le robot s'arrête quand le passage se resserre, même s'il reste
deux fois plus large que lui. Un robot autonome doit pouvoir s'y faufiler.

Idée : des capteurs de proximité branchés sur un ESP32, pour que le robot continue
d'avancer là où le LiDAR juge l'espace trop juste. La puissance de calcul du robot
doit servir à le rendre fiable et adapté à son environnement.

## Vision plus rapide

Aujourd'hui : YOLO26n et OSNet avec ncnn sur le processeur du Pi, 10 images/s.
Si le suivi ou de nouvelles fonctions (reconnaître des objets) demandent plus :
- un accélérateur (Hailo, OAK-D) ;
- image réduite (ex. 320 x 320), quantification INT8 ;
- détection espacée, avec un traceur OpenCV entre deux détections.
Chaque optimisation est mesurée une par une sur le Pi (`outils/mesure_processeur.py`).
