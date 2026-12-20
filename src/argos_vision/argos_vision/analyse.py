"""Une image : les personnes, la bonne, où regarder, et le message de la cible. Sans ROS.

Repris de la boucle de essais/suivi_personne/regard/regard.py (étape 6). La personne
désignée est la plus proche quand le suivi commence (« suis-moi », devant le robot).

Deux fils : traiter() dans celui de la détection (10 images/s), viser() dans celui de ROS
(20 fois par seconde : la tête n'attend pas l'image suivante). Un verrou protège la visée.
"""
import math
import threading

from argos_vision import cible
from argos_vision.bonne_personne import BonnePersonne
from argos_vision.geometrie import DECALAGE, distance, HAUTEUR, LARGEUR
from argos_vision.visee import au_sol, Historique, milieu, SERVO_PAR_DEGRE, sommet, Visee
import cv2
import numpy as np

# Réglages propres à l'empreinte OSNet x0,25, choisis à l'étape 5
# (identite/juger.py) : garder, reprendre, marge, rupture.
REGLAGES_OSNET = (0.60, 0.69, 0.03, 0.68)
PETIT = 8                   # px : un cadre plus étroit ou plus bas est ignoré

# Retards mesurés sur Argos (étape 6) : l'image reçue montre la tête telle qu'elle était
# 0,040 s plus tôt (retard_image.py), et le corps 0,015 s plus tôt (retard_corps.py).
RETARD_TETE = 0.040
RETARD_CORPS = 0.015
# Données plus vieilles que cela à l'heure d'une image : capteur muet, pas d'analyse (le
# regard se tait et le rôle s'arrête). Tête immobile : la tourelle ne republie son angle que
# toutes les 2 s environ (mesuré sur Argos, 2026-12-20) ; il reste juste tant qu'elle ne
# bouge pas, et une tourelle muette est signalée à part (/argos/tete/etat).
FRAICHEUR = {'roues': 0.5, 'scan': 0.5, 'tete': 3.0}


class Capteurs:
    """Roues, tête et LiDAR datés : leur état à l'heure d'une image, ou maintenant."""

    def __init__(self):
        self.verrou = threading.Lock()
        self.roues, self.tete = Historique(), Historique()
        self.vitesse, self.scans = (0.0, 0.0), []

    def ajouter_tete(self, t, gauche, haut):
        """Angles annoncés par la tourelle (°), reçus à l'heure t."""
        with self.verrou:
            self.tete.ajouter(t, [gauche, haut])

    def ajouter_roues(self, t, x, y, cap, avance, rotation):
        """Odométrie : position (m, rad) et vitesses (m/s, rad/s) à l'heure t."""
        with self.verrou:
            if self.roues.valeurs:          # cap continu : pas de saut à ±180°
                avant = self.roues.valeurs[-1][2]
                cap = avant + math.remainder(cap - avant, 2 * math.pi)
            self.roues.ajouter(t, [x, y, cap])
            self.vitesse = (avance, rotation)

    def ajouter_scan(self, t, angles, portees):
        """Un tour de LiDAR (angles en rad, portées en m) à l'heure t ; 5 gardés."""
        with self.verrou:
            self.scans = self.scans[-4:] + [(t, angles, portees)]

    def a_l_heure(self, recue):
        """(robot, tête, scan, vitesse de la caméra en rad/s) à l'heure de l'image, ou None.

        None si un capteur n'a rien dit depuis trop longtemps (FRAICHEUR).
        """
        with self.verrou:
            if not (self.roues.heures and self.tete.heures and self.scans):
                return None
            scan = min(self.scans, key=lambda s: abs(s[0] - recue))
            if (recue - self.roues.heures[-1] > FRAICHEUR['roues']
                    or abs(recue - scan[0]) > FRAICHEUR['scan']
                    or recue - self.tete.heures[-1] > FRAICHEUR['tete']):
                return None
            t = recue - RETARD_TETE
            tete = self.tete.a(t)
            tourne = (self.tete.a(t + 0.03) - self.tete.a(t - 0.03))[0] / 0.06
            vitesse = math.radians(tourne / SERVO_PAR_DEGRE) + self.vitesse[1]
            return tuple(self.roues.a(recue - RETARD_CORPS)), tete, scan, vitesse

    def maintenant(self, t):
        """(robot prolongé jusqu'à t, vitesses des roues), ou None sans odométrie fraîche."""
        with self.verrou:
            if not self.roues.heures or t - self.roues.heures[-1] > FRAICHEUR['roues']:
                return None
            age = max(0.0, t - self.roues.heures[-1])
            x, y, cap = self.roues.valeurs[-1]
            v, w = self.vitesse
            robot = (x + v * age * math.cos(cap), y + v * age * math.sin(cap), cap + w * age)
            return robot, self.vitesse


class Analyse:
    """Un suivi : désigne la personne, la garde d'image en image, dit où regarder."""

    def __init__(self, detecteur, empreinte, cadence):
        self.detecteur, self.empreinte = detecteur, empreinte
        self.periode = 1 / cadence
        self.visee, self.bonne = Visee(), BonnePersonne(*REGLAGES_OSNET)
        self.designee = False
        self.verrou = threading.Lock()

    def personnes(self, jpeg, scan, tete):
        """Personnes vues : liste de (cadre, empreinte, distance ou None)."""
        image, vus = None, []
        levee, cap = math.radians(tete[1]), math.radians(tete[0] / SERVO_PAR_DEGRE)
        for x, y, la, h, _ in self.detecteur.chercher(jpeg):
            cadre = (max(0, int(x)), max(0, int(y)),
                     min(LARGEUR, int(x + la)), min(HAUTEUR, int(y + h)))
            if cadre[2] - cadre[0] > PETIT and cadre[3] - cadre[1] > PETIT:
                if image is None:                       # décodée seulement s'il y a quelqu'un
                    image = cv2.imdecode(jpeg, cv2.IMREAD_COLOR)
                vus.append((cadre, self.empreinte.calculer(image, cadre),
                            distance(cadre, scan, levee, cap)))
        return vus

    def traiter(self, heure, jpeg, robot, tete, scan, vitesse):
        """Analyse l'image prise à l'heure « heure » ; renvoie le message de la cible.

        jpeg : octets (numpy uint8). robot (x, y, cap), tete (° annoncés : gauche, haut),
        scan, vitesse de la caméra (rad/s) : à l'heure de l'image (Capteurs.a_l_heure).
        """
        angle_tete, levee = math.radians(tete[0] / SERVO_PAR_DEGRE), math.radians(tete[1])
        vus = self.personnes(jpeg, scan, tete)
        qui = None
        if not self.designee:                           # « suis-moi » : la plus proche
            proches = [(v[2], i) for i, v in enumerate(vus) if v[2] is not None]
            qui = min(proches)[1] if proches else None
            self.designee = qui is not None
        stables = [(au_sol(c, robot[2] + angle_tete, levee), e, d) for c, e, d in vus]
        i = self.bonne.choisir(heure, stables, qui)
        champs = {'personnes': len(vus)}
        if i is not None:
            cadre, _, d = vus[i]
            angle = milieu(cadre, d, levee)
            with self.verrou:
                self.visee.voir(heure, robot, angle_tete, angle, d, vitesse,
                                sommet(cadre, d, levee))
            champs.update(distance=d, ecart=math.degrees(angle - DECALAGE),
                          sure=bool(self.bonne.sure))
        else:
            j = self.bonne.a_examiner(self.periode)
            if j is not None:                           # la regarder de face pour vérifier
                cadre, _, d = vus[j]
                with self.verrou:
                    self.visee.examiner(heure, robot, angle_tete, milieu(cadre, d, levee), d,
                                        sommet(cadre, d, levee))
        suivie = self.visee.cible
        if suivie.t is not None:
            x, y, vx, vy = (float(v) for v in suivie.etat)
            champs.update(x=x, y=y, vx=vx, vy=vy, age=max(0.0, heure - suivie.t))
        return cible.ecrire(heure, cible.SUIT if i is not None else cible.CHERCHE, **champs)

    def viser(self, t, robot, vitesse):
        """Angles (gauche, haut) à demander à la tourelle maintenant, ou None."""
        with self.verrou:
            return self.visee.viser(t, robot, vitesse)


def octets(jpeg):
    """Image JPEG reçue (bytes) en tableau numpy, comme l'attendent cv2 et le détecteur."""
    return np.frombuffer(jpeg, np.uint8)
