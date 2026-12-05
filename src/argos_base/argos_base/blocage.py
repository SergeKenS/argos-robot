"""Détecte un robot coincé : roues bloquées, ou roues qui patinent.

Cas visé : obstacle plus bas que le LiDAR (seuil, câble), que Nav2 ne voit pas.
  - Roues BLOQUÉES : on leur demande d'avancer (ou de tourner), les encodeurs ne
    bougent pas. Les moteurs forcent : chaleur, batterie.
  - Roues qui PATINENT : les encodeurs comptent un déplacement, mais le LiDAR voit
    toujours la même chose. Le robot n'a pas bougé ; sa position estimée dérive.
Pas d'IMU sur le robot : le LiDAR sert de témoin du mouvement réel.

Coût : quelques additions par tour de boucle ; deux scans comparés au plus toutes les
0,5 s, et seulement quand les roues ont tourné (robot immobile : rien).
Sans import ROS : se teste seul (test/test_blocage.py).
"""
import math
from collections import deque

INTERVALLE_SCANS = 0.5   # s entre deux scans gardés
PORTEE_UTILE = 6.0       # m : au-delà, mesures trop bruitées pour comparer
POINTS_MIN = 50          # moins de points comparables : on ne juge pas


def ecart_scans(a, b):
    """Écart moyen (m) entre deux scans, faisceau par faisceau ; inf si incomparables.

    a, b : listes de distances (inf ou nan = rien vu). Nombres de faisceaux
    différents : on apparie par angle (même proportion du tour).
    """
    if not a or not b:
        return math.inf
    total, nombre = 0.0, 0
    for i, da in enumerate(a):
        db = b[min(len(b) - 1, round(i * len(b) / len(a)))]
        if 0.05 < da < PORTEE_UTILE and 0.05 < db < PORTEE_UTILE:
            total += abs(da - db)
            nombre += 1
    return total / nombre if nombre >= POINTS_MIN else math.inf


def deplacement(depart, arrivee):
    """Déplacement net entre deux poses (x, y, theta) : (distance m, |rotation| rad)."""
    rotation = arrivee[2] - depart[2]
    rotation = abs(math.atan2(math.sin(rotation), math.cos(rotation)))
    return math.hypot(arrivee[0] - depart[0], arrivee[1] - depart[1]), rotation


class Surveillance:
    """Compare l'ordre donné aux roues, ce que disent les encodeurs, et le LiDAR."""

    def __init__(self, fenetre_blocage=1.5, ordre_min=0.08, mesure_max=0.02,
                 rotation_ordre_min=0.6, rotation_mesure_max=0.1,
                 fenetre_patinage=2.0, parcours_min=0.20, rotation_patinage_min=0.6,
                 ecart_max=0.06):
        """Seuils. ecart_max mesuré sur le robot (2026-12-05, 3 trajets) : en roulant,
        deux scans à 2 s d'écart diffèrent d'au moins 24,5 cm ; robot immobile, de
        0,2 cm (rien ne bouge) à quelques cm (quelqu'un passe). 6 cm entre les deux.

        Bloquées : sur fenetre_blocage s, l'ordre fait plus de ordre_min m (ou
        rotation_ordre_min rad) et les encodeurs moins de mesure_max m (et moins
        de rotation_mesure_max rad).
        Patinage : sur fenetre_patinage s, les encodeurs donnent un déplacement NET de
        plus de parcours_min m (ou rotation_patinage_min rad) et les scans diffèrent
        de moins de ecart_max m. Net : un aller-retour ne compte pas (le LiDAR verrait
        à juste titre la même chose au retour).
        """
        self.fenetre_blocage = fenetre_blocage
        self.ordre_min = ordre_min
        self.mesure_max = mesure_max
        self.rotation_ordre_min = rotation_ordre_min
        self.rotation_mesure_max = rotation_mesure_max
        self.fenetre_patinage = fenetre_patinage
        self.parcours_min = parcours_min
        self.rotation_patinage_min = rotation_patinage_min
        self.ecart_max = ecart_max
        self.oublier()

    def oublier(self):
        """Repart de zéro (après un arrêt pour blocage : pas de vieille preuve)."""
        self.echantillons = deque()   # (heure, ordre m, ordre rad, mesure m, mesure rad)
        self.scans = deque()          # (heure, pose (x, y, theta) des encodeurs, distances)
        self.debut = None             # heure du premier échantillon

    def mouvement(self, heure, duree, ordre, mesure):
        """À chaque tour de boucle : ordre (v, w) envoyé aux roues, mesure (v, w) des encodeurs."""
        if self.debut is None:
            self.debut = heure
        self.echantillons.append((heure, abs(ordre[0]) * duree, abs(ordre[1]) * duree,
                                  abs(mesure[0]) * duree, abs(mesure[1]) * duree))
        while self.echantillons and heure - self.echantillons[0][0] > self.fenetre_blocage:
            self.echantillons.popleft()

    def bloquees(self):
        """Vrai si les roues n'obéissent plus depuis fenetre_blocage s."""
        if not self.echantillons or (self.echantillons[-1][0] - self.debut
                                     < self.fenetre_blocage):
            return False                          # pas encore assez d'historique
        ordre = sum(e[1] for e in self.echantillons)
        ordre_rotation = sum(e[2] for e in self.echantillons)
        mesure = sum(e[3] for e in self.echantillons)
        mesure_rotation = sum(e[4] for e in self.echantillons)
        immobile = mesure < self.mesure_max and mesure_rotation < self.rotation_mesure_max
        demande = ordre > self.ordre_min or ordre_rotation > self.rotation_ordre_min
        return demande and immobile

    def veut_scan(self, heure, pose):
        """Vrai s'il faut donner le prochain scan : 0,5 s écoulée, et roues qui ont bougé.

        pose : (x, y, theta) d'après les encodeurs (odométrie).
        """
        if not self.scans:
            return True
        if heure - self.scans[-1][0] < INTERVALLE_SCANS:
            return False
        return deplacement(self.scans[-1][1], pose) != (0.0, 0.0)   # immobile : rien à comparer

    def scan(self, heure, pose, distances):
        """Garde un scan (liste des distances), avec la pose des encodeurs au même moment."""
        self.scans.append((heure, tuple(pose), list(distances)))
        while len(self.scans) > 2 and heure - self.scans[1][0] >= self.fenetre_patinage:
            self.scans.popleft()

    def pose_avant_patinage(self):
        """Pose des encodeurs au plus ancien scan gardé : là où le robot est resté.

        Après un patinage, le LiDAR montre que le robot n'a pas bougé depuis ce scan :
        l'odométrie y est ramenée, sinon la position estimée garde la fausse avance.
        """
        return self.scans[0][1] if self.scans else None

    def patinent(self):
        """Vrai si les encodeurs ont bougé mais que le LiDAR voit la même chose."""
        if len(self.scans) < 2:
            return False
        dernier, ancien = self.scans[-1], self.scans[0]
        if dernier[0] - ancien[0] < self.fenetre_patinage:
            return False
        parcours, rotation = deplacement(ancien[1], dernier[1])
        if parcours < self.parcours_min and rotation < self.rotation_patinage_min:
            return False                          # roues presque immobiles : rien à dire
        return ecart_scans(ancien[2], dernier[2]) < self.ecart_max
