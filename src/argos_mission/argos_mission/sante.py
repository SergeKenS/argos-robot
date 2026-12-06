"""Santé du robot, pour la page : publiée une fois par seconde, si quelqu'un écoute.

Créée par le répartiteur, comme les rôles : elle reçoit le répartiteur, LIT son
état (rôle, commande en cours, tête, LiDAR, odométrie, position AMCL...) et
n'écrit que le sien (état de la navigation, mesure de localisation).

Publié : /argos/sante (JSON) : rôle, commande en cours, navigation, placé, roues,
LiDAR, tête, veille, file, localisation, processeur, température.
Demandé : bt_navigator/get_state (état de la navigation), sans attendre la réponse.
"""
import json
import math

from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from argos_mission import localisation
from argos_mission.processeur import Processeur

# État de la navigation demandé au plus toutes les PERIODE_NAVIGATION s.
PERIODE_NAVIGATION = 5.0
# Sans nouvelle de la tête depuis ce temps (s), elle est « absente » (le nœud
# tourelle publie son état au moins toutes les 5 s).
TETE_ABSENTE = 12.0
# Sans scan depuis ce temps (s), le LiDAR est déclaré muet (il tourne à 10 Hz).
LIDAR_MUET = 1.0
# Localisation (LiDAR comparé à la carte, localisation.py) : calculée au plus toutes
# les PERIODE_LOCALISATION s, robot à l'arrêt (vitesses sous ces seuils).
PERIODE_LOCALISATION = 5.0
ARRET_LINEAIRE = 0.01            # m/s
ARRET_ANGULAIRE = 0.02           # rad/s


class Sante:
    """Témoins de la page : ce qui marche, ce qui manque, ce qui occupe le robot."""

    def __init__(self, robot):
        self.robot = robot
        self.pub = robot.create_publisher(String, '/argos/sante', 1)
        self.client_navigation = robot.create_client(GetState, 'bt_navigator/get_state')
        self.processeur = Processeur()   # charge et température du Pi
        self.navigation = None           # 'active', 'inactive', 'absente', ou None (inconnu)
        self.heure_navigation = 0.0
        self.murs = None                 # (carte, localisation.Murs) : calculé une fois par carte
        self.localisation = None         # % des points du LiDAR sur les murs (None : inconnu)
        self.heure_localisation = 0.0

    def tic(self, maintenant):
        """Appelée chaque seconde par la minuterie du répartiteur."""
        # Personne n'écoute : rien à calculer (sobriété).
        if self.pub.get_subscription_count() == 0:
            return
        if maintenant - self.heure_navigation >= PERIODE_NAVIGATION:
            self.heure_navigation = maintenant
            self.demander_etat_navigation()
        self.mesurer_localisation(maintenant)
        self.publier(maintenant)

    def demander_etat_navigation(self):
        """Demande à bt_navigator son état de cycle de vie, sans attendre la réponse.

        Le serveur NavigateToPose existe dès que bt_navigator est configuré, même
        inactif (démarrage avorté) : seul l'état dit si une destination sera acceptée.
        """
        if not self.client_navigation.service_is_ready():
            self.navigation = 'absente'
            return

        def recevoir(futur):
            reponse = futur.result()
            if reponse is not None:
                actif = reponse.current_state.id == State.PRIMARY_STATE_ACTIVE
                self.navigation = 'active' if actif else 'inactive'
        self.client_navigation.call_async(GetState.Request()).add_done_callback(recevoir)

    def mesurer_localisation(self, maintenant):
        """Part des points du LiDAR sur les murs de la carte, en % (localisation.py).

        Robot à l'arrêt seulement (le scan et la position datent alors du même instant),
        au plus toutes les PERIODE_LOCALISATION s ; sinon on garde la dernière valeur.
        """
        r = self.robot
        if not r.place or (r.etat_publie or '').startswith('CARTOGRAPHIE'):
            self.localisation = None
            return
        if r.endormi:
            return                      # LiDAR arrêté : on garde la dernière mesure
        if (maintenant - self.heure_localisation < PERIODE_LOCALISATION
                or r.vitesse_corps[0] > ARRET_LINEAIRE
                or r.vitesse_corps[1] > ARRET_ANGULAIRE
                or None in (r.pose_robot, r.scan_brut, r.message_carte, r.odom, r.odom_amcl)):
            return
        self.heure_localisation = maintenant
        try:
            carte = r.message_carte
            if self.murs is None or self.murs[0] is not carte:
                i = carte.info
                self.murs = (carte, localisation.Murs(
                    i.width, i.height, i.resolution, i.origin.position.x,
                    i.origin.position.y, carte.data))
            q = r.pose_robot.orientation
            amcl = (r.pose_robot.position.x, r.pose_robot.position.y,
                    math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            pose = localisation.pose_actuelle(amcl, r.odom_amcl, r.odom)
            scan = deserialize_message(r.scan_brut, LaserScan)
            part = localisation.accord(self.murs[1], pose, r.lidar, scan.ranges,
                                       scan.angle_min, scan.angle_increment)
        except (AttributeError, TypeError, ValueError):
            part = None                 # message incomplet (robot factice) : inconnu
        self.localisation = None if part is None else round(100 * part)

    def publier(self, maintenant):
        r = self.robot
        if r.heure_etat_tete is None or maintenant - r.heure_etat_tete > TETE_ABSENTE:
            tete = 'absente'
        else:
            tete = r.etat_tete
        occupe = None
        if r.commande_en_cours is not None:
            texte, debut = r.commande_en_cours
            occupe = {'texte': texte, 'depuis': round(maintenant - debut, 1)}
        sante = {
            'role': r.etat_publie,
            'occupe': occupe,              # commande en cours de traitement, depuis quand (s)
            'navigation': self.navigation,
            'place': r.place,
            'roues': r.cap_corps() is not None,
            'lidar': r.heure_scan is not None and maintenant - r.heure_scan < LIDAR_MUET,
            'tete': tete,
            'veille': r.endormi,          # navigation et LiDAR arrêtés exprès
            'file': len(r.file),
            'localisation': self.localisation,             # % des points du LiDAR sur les murs
            'processeur': self.processeur.charge(),        # % du Pi entier, None hors Linux
            'temperature': self.processeur.temperature(),  # °C
        }
        self.pub.publish(String(data=json.dumps(sante, ensure_ascii=False)))
