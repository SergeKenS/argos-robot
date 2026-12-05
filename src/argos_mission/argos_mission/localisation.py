"""Le robot sait-il vraiment où il est ? Le LiDAR comparé à la carte.

À la position estimée par AMCL, on pose les points du LiDAR sur la carte : s'il est
bien placé, ils tombent sur les murs. Mesuré le 2026-12-05 (essais/navigation/
README.md, problème 8) : 91 % des points sur les murs à la vraie place, environ 50 %
quand AMCL se croyait à 6 m de là.

Sans import ROS : se teste seul (test/test_localisation.py).
"""
import math

PORTEE_MAX = 8.0      # m : points plus loin ignorés (trop imprécis)
POINTS_MIN = 30       # moins de points utilisables : on ne juge pas


def composer(a, b):
    """Pose b (x, y, cap) exprimée dans le repère de la pose a → dans le repère de a."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def inverser(p):
    """Pose inverse : composer(p, inverser(p)) = (0, 0, 0)."""
    c, s = math.cos(p[2]), math.sin(p[2])
    return (-(c * p[0] + s * p[1]), -(-s * p[0] + c * p[1]), -p[2])


def pose_actuelle(amcl, odom_amcl, odom):
    """Position sur la carte maintenant : celle d'AMCL, plus le chemin fait depuis.

    AMCL ne publie qu'après un certain déplacement ; entre deux, l'odométrie dit de
    combien le robot a bougé. amcl : dernière pose AMCL ; odom_amcl : odométrie à ce
    moment-là ; odom : odométrie maintenant. Toutes en (x, y, cap).
    """
    return composer(amcl, composer(inverser(odom_amcl), odom))


class Murs:
    """Cases de la carte « sur un mur » : occupées, ou voisines d'une case occupée.

    La tolérance d'une case absorbe la largeur des murs dessinés et le bruit du LiDAR.
    Calculé une fois par carte.
    """

    def __init__(self, largeur, hauteur, resolution, origine_x, origine_y, donnees):
        """donnees : cases de l'OccupancyGrid (ligne par ligne, -1 inconnu, 0 à 100)."""
        self.largeur, self.hauteur = largeur, hauteur
        self.resolution = resolution
        self.origine_x, self.origine_y = origine_x, origine_y
        self.mur = bytearray(largeur * hauteur)
        for k, valeur in enumerate(donnees):
            if valeur >= 50:
                colonne, ligne = k % largeur, k // largeur
                for dl in (-1, 0, 1):
                    for dc in (-1, 0, 1):
                        c, li = colonne + dc, ligne + dl
                        if 0 <= c < largeur and 0 <= li < hauteur:
                            self.mur[li * largeur + c] = 1

    def touche(self, x, y):
        """Vrai si le point (m, repère de la carte) tombe sur un mur."""
        colonne = int((x - self.origine_x) / self.resolution)
        ligne = int((y - self.origine_y) / self.resolution)
        if not (0 <= colonne < self.largeur and 0 <= ligne < self.hauteur):
            return False
        return bool(self.mur[ligne * self.largeur + colonne])


def accord(murs, pose, lidar, distances, angle_min, pas_angle):
    """Part des points du LiDAR qui tombent sur un mur (0 à 1), None si trop peu de points.

    pose : (x, y, cap) du robot sur la carte ; lidar : (x, y, cap) du LiDAR sur le
    robot (base_link → laser) ; distances : mesures du scan, dans l'ordre des angles.
    """
    x, y, cap = pose
    lx, ly, lcap = lidar
    # Position du LiDAR sur la carte.
    px = x + lx * math.cos(cap) - ly * math.sin(cap)
    py = y + lx * math.sin(cap) + ly * math.cos(cap)
    touches = utiles = 0
    for i, d in enumerate(distances):
        if not (0.05 < d < PORTEE_MAX):          # inf, nan, trop près ou trop loin
            continue
        angle = cap + lcap + angle_min + i * pas_angle
        utiles += 1
        touches += murs.touche(px + d * math.cos(angle), py + d * math.sin(angle))
    return touches / utiles if utiles >= POINTS_MIN else None
