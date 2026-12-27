"""Compétence « suivre » : où aller pour suivre une personne, sans carte. Sans ROS.

Reprend la décision de l'essai 3 (essais/suivi_personne/README.md : 8 cas sur 8 en
simulation, banc 2D et Gazebo ; code du banc dans l'historique git, commit 19d3b40), avec
la position que publie le nœud « regard » (/argos/regard/cible, déjà filtrée : la tête et
le corps suivent la même). Tout est dans le repère des roues (odom) : ni carte ni placement.

decider() renvoie :
  ('droit', points)            passage libre : chemin à donner au contrôleur de Nav2
  ('reculer', points)          elle vient trop près : chemin vers une place libre à PLACE
                               d'elle (derrière le robot, sinon sur le côté), le robot
                               restant tourné vers elle (MPPI roule en arrière)
  ('planifier', cible, garde)  passage bloqué ou personne cachée : demander un chemin au
                               planificateur du suivi, puis le couper avec couper()
  ('chercher', sens)           arrivé là où elle a disparu : tourner sur place (+1 à gauche)
  ('pivoter', sens)            à l'arrêt, elle part sur le côté : le corps tourne pour aider
                               la tête (jamais en route : là, Nav2 conduit seul)
  ('arreter', raison)          assez près, doute sur la personne, perdue, ou coincé
  None                         rien à changer
"""
import math

import numpy as np

# Format du message du regard : mêmes valeurs que argos_vision/cible.py (vérifié par
# test_suivi.py ; argos_mission ne dépend pas d'argos_vision, absent en simulation).
SUIT, CHERCHE, CHARGEMENT, PANNE, CHOIX = 'suit', 'cherche', 'chargement', 'panne', 'choix'
TOPIC_DESIGNER, RECOMMENCER = '/argos/regard/designer', 'choix'
SILENCE = 0.5           # s sans message du regard : arrêt
DEMARRAGE = 5.0         # s au plus avant son premier message

# Réglages de l'essai 3 (suiveur.py, historique git au commit 19d3b40), sauf la distance.
# Distance gardée (centre du robot à la personne) : 1,5 m depuis l'essai 8b (1 m avant) ; à
# 1 m, la caméra ne voyait plus assez de la personne pour la détecter.
DISTANCE = 1.5
TROP_PRES = DISTANCE - 0.2  # m : en dessous, on s'arrête toujours
REPARTIR = 0.3          # m : à l'arrêt, on ne repart que si elle est à DISTANCE + 0,3
IMMOBILE = 0.15         # m/s : en dessous, la personne est considérée arrêtée
AVANCE = 0.5            # s : on vise où elle sera (compense les retards)
CACHEE = 0.8            # s sans la voir : on va où elle a disparu
GARDE_CACHEE = 0.15     # m : distance gardée à cet endroit
RECHERCHE = 14.0        # s : un tour complet à 0,5 rad/s, puis « perdue »
OUBLI = 3.0             # s sans la voir : sa vitesse d'avant ne vaut plus rien
DEMI_PASSAGE = 0.16     # m : demi-largeur à trouver libre pour aller tout droit
PAS = 0.05              # m entre deux points du chemin
# Nouveau (étape 7c) : à l'arrêt, le corps se tourne vers elle quand elle s'écarte. La tête
# voit à ±66° du corps (38° de tête + 28° d'image) : on tourne avant d'y arriver.
PIVOT_DEBUT = math.radians(35)
PIVOT_FIN = math.radians(10)
# Nouveau (étape 8) : elle vient vers le robot. Comme le Following Server de Nav2, le robot
# revient à DISTANCE d'elle, en reculant ; et si derrière lui n'est pas libre, il s'écarte
# sur le côté. Le collision_monitor (LiDAR à 360°) surveille aussi la marche arrière.
RECULER = DISTANCE - 0.5     # m : plus près, le robot recule ou s'écarte
ASSEZ_LOIN = DISTANCE - 0.1  # m : un recul commencé continue jusque-là (pas de va-et-vient)
PLACE_LIBRE = 0.25      # m : aucun point du LiDAR si près de la place visée
# Place visée à PLACE m d'elle : Nav2 s'arrête jusqu'à 0,25 m avant (xy_goal_tolerance), le
# robot finit donc au-delà d'ASSEZ_LOIN.
PLACE = DISTANCE + 0.15
COTES = (0, 30, -30, 60, -60, 90, -90)  # ° : places essayées autour d'elle, dans cet ordre
# Chemin de recul limité à RECUL_MAX m (refait à chaque décision) : à moins de 0,5 m du but,
# MPPI ne préfère plus la marche avant (threshold_to_consider) et recule ; plus loin, il
# faisait demi-tour (essai en simulation, distance de 1,5 m).
RECUL_MAX = 0.45


def ecart_angle(robot, x, y):
    """Angle (rad, gauche +) de (x, y) vu du robot (x, y, cap), entre -pi et pi."""
    return math.remainder(math.atan2(y - robot[1], x - robot[0]) - robot[2], 2 * math.pi)


class Suivre:
    """Décisions successives d'un suivi (garde la recherche et le pivot en cours)."""

    def __init__(self):
        self.recherche = None       # (début, sens) de la recherche en cours
        self.pivot = None           # sens du pivot en cours (+1 gauche), ou None
        self.recul = False          # un recul est en cours

    def decider(self, t, cible, robot, points, en_route):
        """Décision à l'heure t (même horloge que cible['t']).

        cible : dernier message du regard (dict), ou None ; robot : (x, y, cap) en odom ;
        points : points du LiDAR en odom (n x 2) ; en_route : un chemin est suivi.
        """
        if cible is None or 'x' not in cible:
            return None
        x, y = cible['x'], cible['y']
        age = cible.get('age', 0.0) + max(0.0, t - cible['t'])
        vx, vy = (cible.get('vx', 0.0), cible.get('vy', 0.0)) if age < OUBLI else (0.0, 0.0)
        distance = math.dist(robot[:2], (x, y))
        # Elle vient vers lui : on regarde où elle sera dans AVANCE s (réagir avant).
        bientot = (x + vx * AVANCE, y + vy * AVANCE)
        proche = min(distance, math.dist(robot[:2], bientot))
        if cible['mode'] == SUIT and age < CACHEE and (
                proche < RECULER or self.recul and proche < ASSEZ_LOIN):
            self.pivot = self.recherche = None
            return self.s_ecarter(robot, bientot if proche < distance else (x, y), points)
        self.recul = False
        if cible['mode'] == SUIT:
            self.recherche = None
            if not cible.get('sure'):
                self.pivot = None
                return 'arreter', 'doute'           # la regarder, sans avancer vers elle
        vitesse = math.hypot(vx, vy)
        cachee = age > CACHEE
        if cachee and (self.recherche or distance < 0.5):
            self.pivot = None
            if self.recherche is None:
                ecart = math.atan2(vy, vx) - robot[2]
                self.recherche = (t, 1 if math.sin(ecart) >= 0 else -1)
            if t - self.recherche[0] > RECHERCHE:
                return 'arreter', 'perdue'
            return 'chercher', self.recherche[1]
        if not cachee:
            arretee = vitesse < IMMOBILE
            if distance < TROP_PRES or (arretee and distance < DISTANCE + 0.1):
                return self.a_l_arret(robot, x, y, en_route, ('arreter', 'assez près'))
            if arretee and not en_route and distance < DISTANCE + REPARTIR:
                return self.a_l_arret(robot, x, y, en_route, None)
        self.pivot = None
        devant = AVANCE + min(age, 1.0) if vitesse > 0.12 else 0.0
        but = (float(x + vx * devant), float(y + vy * devant))
        if cachee:
            return 'planifier', but, GARDE_CACHEE
        if not passage_libre(robot, but, points, (x, y)):
            return 'planifier', but, DISTANCE
        return 'droit', couper([robot[:2], but], but, DISTANCE)

    def s_ecarter(self, robot, personne, points):
        """Trop près : une place libre à PLACE d'elle, derrière le robot ou sur le côté."""
        derriere = math.atan2(robot[1] - personne[1], robot[0] - personne[0])
        for degres in COTES:
            a = derriere + math.radians(degres)
            place = (personne[0] + PLACE * math.cos(a), personne[1] + PLACE * math.sin(a))
            if place_libre(robot, place, points, personne):
                self.recul = True
                return 'reculer', face_a(robot[:2], vers(robot[:2], place, RECUL_MAX),
                                         personne)
        self.recul = False
        return 'arreter', 'coincé'

    def a_l_arret(self, robot, x, y, en_route, sinon):
        """Assez près : s'arrêter ; une fois arrêté, pivoter si elle s'écarte sur le côté."""
        if en_route:
            self.pivot = None
            return 'arreter', 'assez près'
        ecart = ecart_angle(robot, x, y)
        if self.pivot is not None and abs(ecart) < PIVOT_FIN:
            self.pivot = None
            return 'arreter', 'face à elle'
        if self.pivot is None and abs(ecart) > PIVOT_DEBUT:
            self.pivot = 1 if ecart > 0 else -1
        return ('pivoter', self.pivot) if self.pivot is not None else sinon


def passage_libre(robot, cible, points, personne):
    """Vrai si le LiDAR ne voit rien sur la ligne droite (la personne elle-même exclue)."""
    longueur = math.dist(robot[:2], cible)
    if points is None or len(points) == 0 or longueur < PAS:
        return True
    ux, uy = (cible[0] - robot[0]) / longueur, (cible[1] - robot[1]) / longueur
    dx, dy = points[:, 0] - robot[0], points[:, 1] - robot[1]
    le_long, de_cote = dx * ux + dy * uy, np.abs(dy * ux - dx * uy)
    autre = np.hypot(points[:, 0] - personne[0], points[:, 1] - personne[1]) > 0.35
    return not np.any((le_long > 0.1) & (le_long < longueur) & (de_cote < DEMI_PASSAGE) & autre)


def place_libre(robot, place, points, personne):
    """Vrai si le robot peut aller en ligne droite à cette place, libre elle aussi."""
    if not passage_libre(robot, place, points, personne):
        return False
    if points is None or len(points) == 0:
        return True
    pres = np.hypot(points[:, 0] - place[0], points[:, 1] - place[1]) < PLACE_LIBRE
    autre = np.hypot(points[:, 0] - personne[0], points[:, 1] - personne[1]) > 0.35
    return not np.any(pres & autre)


def vers(depart, place, longueur):
    """Le point à « longueur » m au plus de depart, en direction de place."""
    d = math.dist(depart, place)
    if d <= longueur:
        return place
    return (depart[0] + (place[0] - depart[0]) * longueur / d,
            depart[1] + (place[1] - depart[1]) * longueur / d)


def face_a(depart, place, personne):
    """Chemin en ligne droite tous les 5 cm, chaque point tourné vers la personne."""
    n = max(2, int(math.dist(depart, place) / PAS))
    chemin = [(depart[0] + (place[0] - depart[0]) * j / n,
               depart[1] + (place[1] - depart[1]) * j / n) for j in range(n + 1)]
    return [(x, y, math.atan2(personne[1] - y, personne[0] - x)) for x, y in chemin]


def couper(points, cible, garde):
    """Chemin en points (x, y, cap) tous les 5 cm, arrêté à « garde » mètres de la cible."""
    fin = []
    for a, b in zip(points, points[1:]):
        n = max(1, int(math.dist(a, b) / PAS))
        fin += [(a[0] + (b[0] - a[0]) * j / n, a[1] + (b[1] - a[1]) * j / n) for j in range(n)]
    while len(fin) > 3 and math.dist(fin[-1], cible) < garde:
        fin.pop()
    if len(fin) < 4:
        return []                   # déjà arrivé
    suivants = fin[1:] + [cible]
    return [(x, y, math.atan2(sy - y, sx - x)) for (x, y), (sx, sy) in zip(fin, suivants)]
