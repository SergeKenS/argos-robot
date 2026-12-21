"""Ce que la caméra d'Argos verrait de la personne simulée. Sans ROS.

La caméra n'est pas simulée (trop coûteux, et l'IA de détection non plus) : on décide si la
personne est vue à partir de la vérité de Gazebo, avec les limites du vrai regard :
  - champ : la tête tourne de 38° de chaque côté, l'image couvre encore 28° (VUE = 66°,
    même valeur que essais/suivi_personne/banc/faux_regard.py) ;
  - portée : 5 m (au-delà, la détection n'est plus fiable, essais 1 et 2) ;
  - murs et meubles : la ligne robot-personne ne doit traverser aucune case occupée de la
    carte (maps/maison_sim.pgm, faite au LiDAR : un meuble bas cache donc aussi).
"""
import math
import os

import numpy as np
from PIL import Image
import yaml

VUE = math.radians(66)
PORTEE = 5.0
PAS = 0.025             # m entre deux points testés sur la ligne de vue


class Plan:
    """Carte d'occupation (fichier YAML de map_server et son image)."""

    def __init__(self, fichier_yaml):
        with open(fichier_yaml) as f:
            infos = yaml.safe_load(f)
        image = os.path.join(os.path.dirname(os.path.abspath(fichier_yaml)), infos['image'])
        pixels = np.array(Image.open(image).convert('L'))
        # Mode trinary, negate 0 : noir (0) = occupé ; seuil d'occupation de la carte.
        self.occupe = pixels < (1.0 - infos['occupied_thresh']) * 255
        self.resolution = infos['resolution']
        self.origine = infos['origin'][:2]

    def case_occupee(self, x, y):
        colonne = int((x - self.origine[0]) / self.resolution)
        ligne = self.occupe.shape[0] - 1 - int((y - self.origine[1]) / self.resolution)
        if not (0 <= ligne < self.occupe.shape[0] and 0 <= colonne < self.occupe.shape[1]):
            return True                             # hors de la carte : rien n'est vu
        return bool(self.occupe[ligne, colonne])

    def ligne_libre(self, a, b):
        """Vrai si aucun obstacle de la carte entre a et b (x, y)."""
        n = max(1, int(math.dist(a, b) / PAS))
        return not any(self.case_occupee(a[0] + (b[0] - a[0]) * i / n,
                                         a[1] + (b[1] - a[1]) * i / n) for i in range(1, n))


def angle_vu(robot, personne):
    """Angle (rad, gauche +) de la personne vue du robot (x, y, cap)."""
    return math.remainder(math.atan2(personne[1] - robot[1], personne[0] - robot[0])
                          - robot[2], 2 * math.pi)


def visible(plan, robot, personne):
    """Vrai si la caméra du robot (x, y, cap) voit la personne (x, y)."""
    return (math.dist(robot[:2], personne) < PORTEE
            and abs(angle_vu(robot, personne)) < VUE
            and plan.ligne_libre(robot[:2], personne))
