"""Parcours de la personne simulée dans la maison (repère du monde Gazebo). Sans ROS.

Le jumeau d'Argos apparaît en (3,5 ; 0), tourné vers -x (argos.launch.py, DEPART_MAISON) ;
la personne part 1,5 m devant lui, en (2,0 ; 0). Carte : maps/maison_sim.pgm.

Chaque parcours : une vitesse de marche et des étapes (point, pause en s une fois arrivée).
La première étape est le départ : sa pause laisse le temps de choisir la personne.

  tour_du_bloc  fait le tour du bloc central : quatre virages, le bloc la cache à chacun
  porte         passe l'ouverture ouest puis tourne derrière le mur : cachée au virage,
                comme dans le couloir de l'essai 8d
  approche      revient vers le robot par pas, jusqu'à le pousser vers un meuble : il
                doit reculer, puis reculer autant qu'il peut
  demi_tour     s'éloigne, puis revient et passe à côté du robot : il doit se retourner
"""
import math

DEPART_ROBOT = (3.5, 0.0, math.pi)      # x, y, cap : = DEPART_MAISON de argos.launch.py
CHOIX = 4.0                             # s au départ : la fausse page choisit la personne

PARCOURS = {
    'tour_du_bloc': (0.6, [((2.0, 0.0), CHOIX), ((-1.7, 0.0), 0.0), ((-1.7, -3.8), 0.0),
                           ((2.6, -3.8), 0.0), ((2.6, 0.3), 6.0)]),
    'porte': (0.6, [((2.0, 0.0), CHOIX), ((-1.6, 0.0), 0.0), ((-3.2, -1.0), 0.0),
                    ((-3.2, -4.0), 0.0), ((-6.0, -4.0), 6.0)]),
    # Fin : la personne en (7,0 ; -0,8), le meuble est à 1,35 m derrière elle : le robot
    # ne peut pas reculer jusqu'à 1,5 m d'elle.
    'approche': (0.6, [((2.0, 0.0), CHOIX), ((3.1, -0.4), 4.0), ((4.3, -0.7), 4.0),
                       ((5.5, -0.8), 4.0), ((7.0, -0.8), 8.0)]),
    'demi_tour': (0.6, [((2.0, 0.0), CHOIX), ((-1.0, 0.5), 3.0), ((5.5, 0.6), 6.0)]),
}


class Marche:
    """Position de la personne à chaque instant d'un parcours."""

    def __init__(self, vitesse, etapes):
        """etapes : [((x, y), pause), ...] ; la personne va d'un point au suivant."""
        self.horaire = []           # (heure de départ, de, vers, heure d'arrivée)
        t = 0.0
        for ((a, pause), (b, _)) in zip(etapes, etapes[1:]):
            t += pause
            duree = math.dist(a, b) / vitesse
            self.horaire.append((t, a, b, t + duree))
            t += duree
        self.fin = t + etapes[-1][1]
        self.depart, self.arrivee = etapes[0][0], etapes[-1][0]

    def etat(self, t):
        """(x, y, vx, vy, cap) au temps t (s depuis le début) ; cap : sens de la marche."""
        cap = None
        for debut, a, b, fin in self.horaire:
            cap = math.atan2(b[1] - a[1], b[0] - a[0])
            if t < debut:                           # pause avant ce tronçon
                return (*a, 0.0, 0.0, cap)
            if t < fin:
                r = (t - debut) / (fin - debut)
                vx, vy = (b[0] - a[0]) / (fin - debut), (b[1] - a[1]) / (fin - debut)
                return a[0] + r * (b[0] - a[0]), a[1] + r * (b[1] - a[1]), vx, vy, cap
        return (*self.arrivee, 0.0, 0.0, cap or 0.0)


def marche(nom):
    """La Marche du parcours « nom »."""
    vitesse, etapes = PARCOURS[nom]
    return Marche(vitesse, etapes)
