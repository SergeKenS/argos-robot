"""Suivre une personne, sans carte : la décision, sans ROS (futur cœur de la compétence).

Entrées : positions mesurées de la personne (caméra + LiDAR), position du robot et points
du LiDAR, tous dans le repère odom (celui des roues : ni carte ni placement).
Sortie de decider() :
  ('droit', points)            le passage est libre : chemin à donner au contrôleur de Nav2
  ('planifier', cible, garde)  passage bloqué ou personne cachée : demander un chemin au
                               planificateur de Nav2, puis le couper avec couper()
  ('chercher', sens)           arrivé là où elle a disparu : tourner (+1 à gauche)
  ('arreter', raison)          assez près, ou « perdue »
  None                         rien à changer
Essais et résultats : README.md, essai 3.
"""
import math

import numpy as np

DISTANCE = 1.0          # m : distance gardée (centre du robot à la personne)
TROP_PRES = 0.8         # m : en dessous, on s'arrête toujours
REPARTIR = 0.3          # m : à l'arrêt, on ne repart que si elle est à DISTANCE + 0,3
IMMOBILE = 0.15         # m/s : en dessous, la personne est considérée arrêtée
AVANCE = 0.5            # s : on vise où elle sera (compense les retards)
CACHEE = 0.8            # s sans la voir : on va où elle a disparu
GARDE_CACHEE = 0.15     # m : distance gardée à cet endroit
RECHERCHE = 14.0        # s : un tour complet à 0,5 rad/s, puis « perdue »
OUBLI = 3.0             # s sans la voir : sa vitesse d'avant ne vaut plus rien
DEMI_PASSAGE = 0.16     # m : demi-largeur à trouver libre pour aller tout droit
PAS = 0.05              # m entre deux points du chemin


class Personne:
    """Position et vitesse de la personne (filtre de Kalman, vitesse constante)."""

    ACCELERATION = 0.6      # m/s² : changements d'allure attendus
    ERREUR = 0.06           # m : erreur d'une mesure (essai 1 : moins de 10 cm)

    def __init__(self, t, x, y):
        self.t = t
        self.etat = np.array([x, y, 0.0, 0.0])
        self.doute = np.diag([0.01, 0.01, 0.5, 0.5])

    def mesurer(self, t, x, y):
        dt, self.t = max(0.0, t - self.t), t
        f = np.eye(4)
        f[0, 2] = f[1, 3] = dt
        g = np.array([[dt * dt / 2, 0], [0, dt * dt / 2], [dt, 0], [0, dt]])
        self.etat = f @ self.etat
        self.doute = f @ self.doute @ f.T + self.ACCELERATION ** 2 * g @ g.T
        h = np.eye(2, 4)
        k = self.doute @ h.T @ np.linalg.inv(h @ self.doute @ h.T + np.eye(2) * self.ERREUR ** 2)
        self.etat = self.etat + k @ (np.array([x, y]) - h @ self.etat)
        self.doute = (np.eye(4) - k @ h) @ self.doute


class Suiveur:
    def __init__(self):
        self.personne = None
        self.recherche = None       # (début, sens) de la recherche en cours

    def mesurer(self, t, x, y):
        """Nouvelle position de la bonne personne (repère odom)."""
        if self.personne is None or t - self.personne.t > OUBLI:
            self.personne = Personne(t, x, y)
        else:
            self.personne.mesurer(t, x, y)
        self.recherche = None

    def decider(self, t, robot, points, en_route):
        """Reçoit robot (x, y, cap), points du LiDAR (n x 2) et « un trajet est en cours »."""
        if self.personne is None:
            return None
        x, y, vx, vy = self.personne.etat
        age, vitesse = t - self.personne.t, math.hypot(vx, vy)
        distance = math.dist(robot[:2], (x, y))
        cachee = age > CACHEE
        if cachee and (self.recherche or distance < 0.5):
            if self.recherche is None:
                ecart = math.atan2(vy, vx) - robot[2]
                self.recherche = (t, 1 if math.sin(ecart) >= 0 else -1)
            if t - self.recherche[0] > RECHERCHE:
                return 'arreter', 'perdue'
            return 'chercher', self.recherche[1]
        if not cachee:
            arretee = vitesse < IMMOBILE
            if distance < TROP_PRES or (arretee and distance < DISTANCE + 0.1):
                return 'arreter', 'assez près'
            if arretee and not en_route and distance < DISTANCE + REPARTIR:
                return None
        devant = AVANCE + min(age, 1.0) if vitesse > 0.12 else 0.0
        cible = (float(x + vx * devant), float(y + vy * devant))
        if cachee:
            return 'planifier', cible, GARDE_CACHEE
        if not passage_libre(robot, cible, points, (x, y)):
            return 'planifier', cible, DISTANCE
        return 'droit', couper([robot[:2], cible], cible, DISTANCE)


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
