"""Où la tête doit regarder, sans ROS (étape 6 ; repris de essais/suivi_personne/regard).

Reprend ce qui marche avec la balle (essais/suivi_corps) : la direction est estimée par
rapport au SOL, la tête vise la direction prédite et contre-tourne dès que le corps pivote,
sans attendre l'image suivante. Ce qui change : 10 images/s au lieu de 30, et la position
(direction par la caméra, distance par le LiDAR) au lieu de la direction seule. Le corps
utilisera la même position : la tête et les roues ne peuvent pas se contredire.

Repère « sol » = odom (celui des roues). Angles en radians, gauche +, sauf la sortie de
viser() : degrés de la tourelle, comme /argos/tete/viser.
"""
import bisect
import math

from argos_vision.geometrie import (CAMERA_X, CAMERA_Y, DECALAGE, direction, FOCALE, HAUTEUR,
                                    LARGEUR)
import numpy as np

ERREUR_ANGLE = math.radians(1.2)    # d'une direction (calage : 0,6° médian, 2,3° au pire dixième)
ERREUR_DISTANCE = 0.12              # m : les jambes avancent et reculent (essai 1)
SANS_DISTANCE = 0.6                 # m : erreur supposée quand le LiDAR ne la voit pas
ERREUR_TEMPS = 0.02                 # s : tête en mouvement, l'angle de l'image est moins sûr
ACCELERATION = 2.5                  # m/s² : réglé par rejouer.py
# Part de sa marche que l'on prédit : à 1, la tête dépasse quand la personne fait demi-tour.
CONFIANCE_MARCHE = 0.5
VITESSE_MAX = 2.0                   # m/s : au-delà, c'est une erreur de mesure
AVANCE = 0.12                       # s entre l'ordre et la tête en place (mesuré sur Argos)
AVANCE_CORPS = 0.175                # s : idem, plus le retard de l'odométrie (essai pivot40)
SERVO_PAR_DEGRE = 1 / 0.855         # degrés annoncés pour un degré réel (etalonner_tete.py)
BUTEE = 45.0                        # ° de servo de chaque côté
OUBLI = 2.0                         # s sans la voir : on repart de la nouvelle mesure
EXTRAPOLER = 0.8                    # s sans la voir : au-delà, on ne prolonge plus sa marche
# Personne cachée. Dans les 22 disparitions enregistrées, elle revient à moins de 13° de
# l'endroit où elle a disparu : la tête le surveille, puis cherche autour en commençant par
# le côté où elle partait, sans que cet endroit sorte de l'image (27° de chaque côté).
PATIENCE = 2.0                      # s sans la voir avant de chercher
RECHERCHE = 14.0                    # s sans la voir : la tête ne bouge plus (batterie)
BALAYAGE = math.radians(22)         # de chaque côté
PERIODE = 5.0                       # s par aller-retour (28°/s au plus : image nette)
VERIFIER = 0.5                      # s : durée d'un coup d'œil demandé par examiner()
HAUTEUR_VISEE = 0.85                # m au-dessus de la caméra : le torse, personne debout
SOUS_LE_SOMMET = 0.30               # m : accroupie ou penchée, on vise sous sa tête
DEBOUT = 1.5                        # m au-dessus de la caméra : sommet supposé, s'il est coupé
# Hauteur de la tête (°), au plus bas et au plus haut : 45 = limite de la tourelle (35
# avant l'essai 8b : de près, la caméra ne voyait plus la personne).
LEVEE = (5.0, 45.0)
CHOIX = 2.0                         # m : pendant le choix, la tête vise le torse à cette distance


class Historique:
    """Valeurs datées ; donne la valeur à une heure passée (interpolée) ou un peu future."""

    def __init__(self, duree=2.0):
        self.duree, self.heures, self.valeurs = duree, [], []

    def ajouter(self, t, valeur):
        if self.heures and t <= self.heures[-1]:
            return
        self.heures.append(t)
        self.valeurs.append(np.array(valeur, dtype=float))
        while t - self.heures[0] > self.duree:
            self.heures.pop(0)
            self.valeurs.pop(0)

    def a(self, t):
        i = bisect.bisect(self.heures, t)
        if i == 0 or i == len(self.heures):
            return self.valeurs[min(i, len(self.heures) - 1)]
        a, b = self.heures[i - 1], self.heures[i]
        p = (t - a) / (b - a)
        return (1 - p) * self.valeurs[i - 1] + p * self.valeurs[i]


class Cible:
    """Position et vitesse de la personne sur le sol (Kalman, vitesse constante).

    La caméra donne une direction précise, le LiDAR une distance qui tremble (jambes) :
    l'erreur d'une mesure est donc étroite de côté et longue en profondeur.
    """

    def __init__(self, acceleration=ACCELERATION):
        self.acceleration = acceleration
        self.t = None

    def mesurer(self, t, camera, cap, distance, flou=0.0):
        """Personne vue de « camera » (x, y) dans la direction « cap » (au sol).

        flou : erreur de direction (rad) ajoutée par le mouvement de la tête.
        """
        erreur, biais = ERREUR_DISTANCE, math.hypot(ERREUR_ANGLE, flou)
        if distance is None:
            distance = 2.0 if self.t is None else max(0.5, math.dist(self.etat[:2], camera))
            erreur = SANS_DISTANCE
        u = np.array([math.cos(cap), math.sin(cap)])
        mesure = camera + distance * u
        n = np.array([-u[1], u[0]])
        bruit = erreur ** 2 * np.outer(u, u) + (distance * biais) ** 2 * np.outer(n, n)
        if self.t is None or t - self.t > OUBLI:
            self.etat = np.array([*mesure, 0.0, 0.0])
            self.doute = np.diag([0.05, 0.05, 0.5, 0.5])
            self.t = t
            return
        dt, self.t = max(0.0, t - self.t), t
        f = np.eye(4)
        f[0, 2] = f[1, 3] = dt
        g = np.array([[dt * dt / 2, 0], [0, dt * dt / 2], [dt, 0], [0, dt]])
        self.etat = f @ self.etat
        self.doute = f @ self.doute @ f.T + self.acceleration ** 2 * g @ g.T
        k = self.doute[:, :2] @ np.linalg.inv(self.doute[:2, :2] + bruit)
        self.etat = self.etat + k @ (mesure - self.etat[:2])
        self.doute = self.doute - k @ self.doute[:2]
        vitesse = math.hypot(*self.etat[2:])
        if vitesse > VITESSE_MAX:
            self.etat[2:] *= VITESSE_MAX / vitesse

    def position(self, t):
        """Position prédite à l'heure t (elle s'arrête EXTRAPOLER s après la dernière vue)."""
        duree = min(max(0.0, t - self.t), EXTRAPOLER)
        return self.etat[:2] + self.etat[2:] * duree * CONFIANCE_MARCHE


def place_camera(robot):
    """Position de la caméra sur le sol, pour un robot en (x, y, cap)."""
    x, y, cap = robot
    c, s = math.cos(cap), math.sin(cap)
    return np.array([x + c * CAMERA_X - s * CAMERA_Y, y + s * CAMERA_X + c * CAMERA_Y])


def levee_vers(sommet_vu, distance):
    """Levée (°) de la tête : le haut du corps, sous le sommet de la personne (m au-dessus
    de la caméra ; DEBOUT si le cadre est coupé en haut), vu à « distance » m. La même
    pendant le choix et le suivi : la personne est apprise et reconnue avec le même cadrage.
    La caméra ne voit que 34° en hauteur : un corps entier demanderait environ 3 m."""
    hauteur = min(HAUTEUR_VISEE, sommet_vu - SOUS_LE_SOMMET)
    return borner(math.degrees(math.atan2(hauteur, distance)), *LEVEE)


def regard_de_choix(levee=None):
    """Angles (gauche, haut) pendant le choix de la personne : droit devant (toutes les
    personnes restent dans l'image), levée vers la personne proposée (levee, °), ou vers le
    torse d'un adulte à CHOIX m tant que personne n'est vu."""
    gauche = math.degrees(-DECALAGE) * SERVO_PAR_DEGRE
    return gauche, levee_vers(DEBOUT, CHOIX) if levee is None else levee


def borner(valeur, bas, haut):
    return max(bas, min(haut, valeur))


def milieu(cadre, distance, tangage):
    """Direction (rad) du milieu de la personne, même coupée par le bord de l'image.

    Coupée à gauche ou à droite, on ne voit qu'une partie d'elle : le milieu du cadre n'est
    pas le sien. On repart du bord visible et de sa largeur habituelle (mesurée : 0,5 m).
    """
    x1, y1, x2, y2 = cadre
    x, demi = (x1 + x2) / 2, 0.25 * FOCALE / max(0.8, distance or 2.0)
    if x1 <= 3 and x2 < LARGEUR - 3:
        x = min(x, x2 - demi)
    elif x2 >= LARGEUR - 3 and x1 > 3:
        x = max(x, x1 + demi)
    return direction(x, (y1 + y2) / 2, tangage)


def sommet(cadre, distance, tangage):
    """Hauteur (m) du haut de la personne au-dessus de la caméra ; DEBOUT s'il est coupé."""
    if cadre[1] <= 3:
        return DEBOUT
    angle = tangage + math.atan2(HAUTEUR / 2 - cadre[1], FOCALE)
    return borner((distance or 2.0) * math.tan(angle), 0.0, DEBOUT)


def au_sol(cadre, cap, tangage):
    """Le même cadre dans une image qui ne tournerait pas (cap au sol et hauteur, rad).

    Quand la tête tourne vite, une personne immobile saute dans l'image : sans cela, sa
    piste se perd et il faut la reconnaître à nouveau.
    """
    dx, dy = cap * FOCALE, tangage * FOCALE
    return cadre[0] - dx, cadre[1] - dy, cadre[2] - dx, cadre[3] - dy


class Visee:
    """La tête : où regarder maintenant, d'après la position prédite de la personne."""

    def __init__(self, acceleration=ACCELERATION, avance=AVANCE, avance_corps=AVANCE_CORPS):
        self.cible = Cible(acceleration)
        self.avance, self.avance_corps = avance, avance_corps
        self.levee, self.sommet = None, DEBOUT
        self.coup_oeil = None       # (heure, position au sol) d'une personne à vérifier

    def voir(self, t, robot, tete, dans_image, distance, vitesse=0.0, haut=DEBOUT):
        """Bonne personne vue dans l'image prise à l'heure t.

        robot (x, y, cap) et tete (rad, angle réel gauche-droite) : à l'heure de l'image.
        dans_image : direction donnée par milieu(), tête supposée de face.
        vitesse (rad/s) : celle de la caméra, tête et corps ensemble.
        haut : hauteur donnée par sommet().
        """
        self.sommet += 0.3 * (haut - self.sommet)
        self.coup_oeil = None
        self.cible.mesurer(t, place_camera(robot), robot[2] + tete + dans_image, distance,
                           abs(vitesse) * ERREUR_TEMPS)

    def examiner(self, t, robot, tete, dans_image, distance, haut=DEBOUT):
        """Une personne est visible sans être reconnue : la tête se tourne vers elle.

        De face et entière, elle se reconnaît mieux. Le corps, lui, n'en sait rien.
        """
        self.sommet += 0.3 * (haut - self.sommet)
        cap = robot[2] + tete + dans_image
        self.coup_oeil = (t, place_camera(robot)
                          + (distance or 2.0) * np.array([math.cos(cap), math.sin(cap)]))

    def viser(self, t, robot, vitesse):
        """Angles (gauche, haut) à demander à la tourelle maintenant, ou None.

        robot : sa position maintenant ; vitesse (m/s, rad/s) : celle des roues.
        """
        if self.cible.t is None:
            return None
        x, y, cap = robot
        d = vitesse[0] * self.avance_corps
        futur = (x + d * math.cos(cap), y + d * math.sin(cap),
                 cap + vitesse[1] * self.avance_corps)
        camera = place_camera(futur)
        if self.coup_oeil is not None and t - self.coup_oeil[0] < VERIFIER:
            dx, dy = self.coup_oeil[1] - camera
            balayage = 0.0
        else:
            dx, dy = self.cible.position(t + self.avance) - camera
            balayage = self.balayer(t, dx, dy)
        angle = math.atan2(dy, dx) - futur[2] - DECALAGE + balayage
        angle = math.degrees(math.atan2(math.sin(angle), math.cos(angle))) * SERVO_PAR_DEGRE
        levee = levee_vers(self.sommet, math.hypot(dx, dy))
        # La hauteur ne suit pas chaque pas : elle ne bouge que si l'écart le mérite.
        if self.levee is None or abs(levee - self.levee) > 3.0:
            self.levee = levee
        return borner(angle, -BUTEE, BUTEE), self.levee

    def balayer(self, t, dx, dy):
        """Angle (rad) ajouté pour chercher une personne cachée ; 0 tant qu'on la voit."""
        duree = t - self.cible.t - PATIENCE
        if not 0 < duree < RECHERCHE - PATIENCE:
            return 0.0
        _, _, vx, vy = self.cible.etat
        cote = 1 if dx * vy - dy * vx >= 0 else -1          # elle partait vers la gauche ?
        return cote * BALAYAGE * math.sin(2 * math.pi * duree / PERIODE)
