"""Rôle Manuel : on conduit le corps depuis la page.

La tête, elle, se commande dans tous les modes (nœud tourelle, topics /argos/tete/*) :
ce rôle ne s'en sert que pour « aligner ».

Entrée : « manuel » (bouton « Prendre les commandes ») ; sortie : « repos » ou un
autre rôle. État publié : « MANUEL » (libre) ou « MANUEL lidar ».

Deux façons de conduire (choix gardé, libre au départ) :
  « manuel libre » : ordres envoyés tels quels aux roues ;
  « manuel lidar » : l'avance ralentit devant un mur vu par le LiDAR, jusqu'à
                     l'arrêt (freinage.py). Rotations sur place libres. LiDAR muet :
                     l'avance est bloquée (repasser en libre pour conduire à vue).

Conduite, reçue de la page (/argos/manuel/corps) et relayée aussitôt, bornée à
AVANCE_MAX et ROTATION_MAX. Comportement validé au banc d'essai (essais/appli/) :
  - la page répète ses ordres tant qu'une direction est tenue ; quand elle se tait,
    les roues passent en roue libre (pont_moteurs, après 0,3 s) ;
  - un ordre 0 (STOP) ou de sens opposé les freine.
« aligner » : le corps tourne vers où regarde la tête, et la tête tourne en sens
inverse : le regard reste fixe. Pendant ce temps, seul STOP (ordre 0) est écouté :
il annule l'alignement. Sécurité : l'alignement s'arrête aussi si l'odométrie se
tait (cap inconnu) ou s'il dure trop (roue bloquée).
"""
import math

from argos_mission import freinage
from argos_mission.roles import Role

AVANCE_MAX = 0.70        # m/s : vitesse maximale des roues (pont_moteurs, mesurée)
ROTATION_MAX = 2.0       # rad/s
ROTATION_ALIGNER = 1.0   # rad/s au plus pendant « aligner »
GAIN_ALIGNER = 2.5       # rad/s demandés par radian qu'il reste à tourner
TOLERANCE_ALIGNER = math.radians(1.5)


def tics_max(angle):
    """Durée maximale d'un alignement, en tics de 0,1 s : 2 s + l'angle à 0,3 rad/s."""
    return int((2.0 + abs(angle) / 0.3) / 0.1)


def borner(valeur, limite):
    return max(-limite, min(limite, valeur))


class Manuel(Role):
    """Conduite du corps depuis la page, et alignement du corps sur la tête."""

    nom = 'Manuel'
    commandes = ('manuel', 'aligner')
    entrees = ('manuel',)

    def __init__(self, robot):
        """Au départ : pas d'alignement en cours, conduite libre."""
        super().__init__(robot)
        self.lidar = False        # vrai : freinage LiDAR (« manuel lidar »)
        self.lidar_muet = False   # déjà signalé : on ne le répète pas à chaque ordre
        self.alignement = None   # (cap de départ, angle à tourner en rad, hauteur de la tête)
        self.tics = 0            # tics restants avant d'abandonner l'alignement

    def entrer(self):
        self.robot.annuler()     # Nav2 lâche les roues
        self.alignement = None
        self.robot.arreter_roues()
        return True

    def commande(self, mots):
        if mots[0] == 'manuel':
            # « manuel » seul : déjà entré, la façon de conduire ne change pas.
            if mots[1:] in (['libre'], ['lidar']):
                self.lidar = mots[1] == 'lidar'
            elif len(mots) > 1:
                self.robot.signaler('avertissement', 'Manuel : « libre » ou « lidar ».')
            return
        angles, cap = self.robot.angles_tete(), self.robot.cap_corps()
        if angles is None or cap is None:
            self.robot.signaler('avertissement',
                                'Aligner impossible : angle de la tête ou cap du corps inconnu.')
            return
        self.alignement = (cap, math.radians(angles[0]), angles[1])
        self.tics = tics_max(math.radians(angles[0]))
        self.robot.signaler('info', f'Alignement du corps : {angles[0]:+.0f}°.')

    def conduite(self, avance, rotation):
        if self.alignement is None:
            avance = borner(avance, AVANCE_MAX)
            if self.lidar and avance != 0:
                avance = self.freiner(avance)
            self.robot.conduire(avance, borner(rotation, ROTATION_MAX))
        elif avance == 0 and rotation == 0:
            self.arreter_alignement('Alignement annulé (STOP).')

    def freiner(self, avance):
        """Avance permise devant le mur le plus proche dans le sens de la marche."""
        distance = self.robot.obstacle(avance > 0)
        if distance is None:
            if not self.lidar_muet:
                self.robot.signaler('avertissement', 'LiDAR muet : avance bloquée. '
                                    'Repasser SANS LIDAR pour conduire à vue.')
            self.lidar_muet = True
            return 0.0
        self.lidar_muet = False
        return freinage.limiter(avance, distance)

    def arreter_alignement(self, texte, niveau='info'):
        self.alignement = None
        self.robot.arreter_roues()
        self.robot.signaler(niveau, texte)

    def tic(self):
        """Alignement en cours : tourne le corps, garde le regard fixe."""
        if self.alignement is None:
            return
        depart, angle, hauteur = self.alignement
        cap = self.robot.cap_corps()
        self.tics -= 1
        if cap is None:
            self.arreter_alignement('Alignement arrêté : odométrie muette.', 'erreur')
            return
        if self.tics < 0:
            self.arreter_alignement('Alignement arrêté : trop long (roue bloquée ?).', 'erreur')
            return
        tourne = math.atan2(math.sin(cap - depart), math.cos(cap - depart))
        reste = angle - tourne
        if abs(reste) < TOLERANCE_ALIGNER:
            self.alignement = None
            self.robot.viser_tete(0.0, hauteur)
            self.robot.arreter_roues()
            self.robot.signaler('info', 'Corps aligné sur la tête.')
            return
        # La tête compense ce que le corps a déjà tourné : le regard ne bouge pas.
        self.robot.viser_tete(math.degrees(reste), hauteur)
        self.robot.conduire(0.0, borner(GAIN_ALIGNER * reste, ROTATION_ALIGNER))

    def sortir(self):
        self.alignement = None
        self.robot.arreter_roues()

    def etat(self):
        return 'MANUEL lidar' if self.lidar else 'MANUEL'
