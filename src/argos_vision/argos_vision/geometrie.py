"""Caméra et LiDAR : direction d'un cadre, et distance de la personne dans cette direction.

Repris de essais/suivi_personne/identite/geometrie.py (étape 5).

Calage fait sur les scènes « seul », « tourne » et « porte » (830 images, les deux jambes
vues par le LiDAR) : 0,6° d'erreur médiane, 9 fois sur 10 sous 2,3°.
"""
import math

import numpy as np

LARGEUR, HAUTEUR = 1280, 720       # px : images du nœud « camera »
FOCALE = 1178.0                  # px pour 1280 de large (871 supposé à l'essai 2 : faux)
DECALAGE = math.radians(1.25)    # la caméra regarde un peu à gauche du LiDAR
CAMERA_X, CAMERA_Y = -0.10, 0.014          # m : valeurs ajustées, pas mesurées
LIDAR_X, LIDAR_CAP = -0.023, math.pi       # robot.launch.py


def direction(x, y, tangage):
    """Direction (rad, gauche +) d'un pixel, tête levée de « tangage » (rad)."""
    gauche, haut = (LARGEUR / 2 - x) / FOCALE, (HAUTEUR / 2 - y) / FOCALE
    return math.atan2(gauche, math.cos(tangage) - haut * math.sin(tangage)) + DECALAGE


def distance(cadre, scan, tangage=math.radians(20), cap=0.0):
    """Distance (m) de la personne : points proches dans le milieu du cadre, ou None."""
    x1, _, x2, y2 = cadre
    bords = [direction(x1 + p * (x2 - x1), y2, tangage) + cap for p in (0.8, 0.2)]
    _, angles, portees = scan
    ok = np.isfinite(portees) & (portees > 0.15)
    x = LIDAR_X + portees[ok] * np.cos(angles[ok] + LIDAR_CAP) - CAMERA_X
    y = portees[ok] * np.sin(angles[ok] + LIDAR_CAP) - CAMERA_Y
    a = np.arctan2(y, x)
    d = np.sort(np.hypot(x, y)[(a > bords[0]) & (a < bords[1])])
    return float(d[min(len(d) - 1, 2)]) if len(d) >= 3 else None
