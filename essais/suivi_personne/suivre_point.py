"""Essai 3 : Nav2 sait-il suivre une cible qui bouge, en restant à environ 1 m ?

SIMULATION SEULEMENT. Une fausse personne marche le long d'un chemin libre de la carte,
s'arrête, repart, sort de la vue de la caméra, fait demi-tour vers le robot. La classe
Suiveur décide des buts (comme le fera le rôle Suivi) : un but à 1 m de la personne,
renvoyé quand elle bouge, toujours avec l'arbre de navigation du robot. Entre deux
suivis, le robot revient à « base » (0, 0) avec ce même arbre.

Sur le PC Ubuntu, simulation lancée, robot placé :
  python3 suivre_point.py                # dix suivis (PARCOURS)
  python3 suivre_point.py --nombre 1     # un seul

La simulation doit être isolée du vrai robot (README.md, problème 5) :
  export ROS_DOMAIN_ID=42      # celui du robot : 0

Première méthode (follow_point.xml et /goal_update) : version du commit ddacee2.
"""
import argparse
from collections import deque
import math
import os
import random
import signal
import statistics
import subprocess
import sys
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav2_simple_commander.robot_navigator import BasicNavigator
from nav_msgs.msg import Odometry
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

# L'arbre du robot (ARBRE_NAVIGATION du répartiteur), jamais un autre : en changer finit
# par bloquer Nav2 (README.md, essai 3).
ARBRE = os.path.join(get_package_share_directory('nav2_bt_navigator'), 'behavior_trees',
                     'navigate_to_pose_w_replanning_and_recovery.xml')
MONDE = 'warehouse'
PERIODE = 0.1            # s : une détection de la personne (caméra + LiDAR : 10 par seconde)
BRUIT = 0.05             # m : erreur de mesure simulée (essai 1 : moins de 10 cm)
AVANCE = 1.5             # m : la personne part devant le robot

# Le suivi (distances en m, durées en s)
DISTANCE = 1.0           # but : à 1 m de la personne
TROP_PRES = 1.2          # en dessous : on annule le trajet
REPARTIR = 1.5           # à l'arrêt, on ne repart qu'au-delà (Nav2 s'arrête à 25 cm près)
DEPLACEMENT = 0.3        # but renvoyé s'il a bougé de plus
ENTRE_BUTS = 0.5         # jamais plus de 2 buts par seconde (Nav2 recalcule 1 fois/s)
LISSAGE = 1.0            # moyenne des positions de la dernière seconde
MUETTE = 1.0             # sans mesure depuis : plus aucun nouveau but
PERDUE = 3.0             # sans mesure depuis : on s'arrête
DETOUR = 2.0             # Nav2 fait un grand détour depuis : on annule
PAUSE = 1.0              # après une annulation pour secours ou détour
ESSAIS = 3               # annulations de suite avant de déclarer l'échec
DELAI_NAV2 = 1.0         # attente maximale d'une réponse de Nav2

# Dix suivis : où va la personne (x, y), et sa vitesse (m/s). Tous partent de « base ».
PARCOURS = [((-7.23, -12.95), 0.4), ((13.31, 6.7), 0.4), ((-12.78, -12.65), 0.4),
            ((-7.23, -12.95), 0.8), ((13.31, 6.7), 0.4), ((-7.23, -12.95), 0.4),
            ((13.31, 6.7), 0.8), ((-12.78, -12.65), 0.4), ((-7.23, -12.95), 0.4),
            ((13.31, 6.7), 0.4)]
JAMBES = """<sdf version="1.9"><model name="personne"><static>true</static><link name="l">
<visual name="g"><pose>0 0.12 0.4 0 0 0</pose><geometry><cylinder><radius>0.05</radius>
<length>0.8</length></cylinder></geometry></visual>
<visual name="d"><pose>0 -0.12 0.4 0 0 0</pose><geometry><cylinder><radius>0.05</radius>
<length>0.8</length></cylinder></geometry></visual></link></model></sdf>"""


class Marcheur:
    """La fausse personne : une position le long d'un chemin (liste de points x, y)."""

    def __init__(self, chemin):
        self.chemin = chemin
        self.cumul = [0.0]       # distance parcourue à chaque point du chemin
        for a, b in zip(chemin, chemin[1:]):
            self.cumul.append(self.cumul[-1] + math.dist(a, b))
        self.s = 0.0             # où elle en est (m depuis le début du chemin)

    @property
    def longueur(self):
        return self.cumul[-1]

    def avancer(self, metres):
        self.s = min(max(self.s + metres, 0.0), self.longueur)

    def position(self):
        for i in range(1, len(self.chemin)):
            if self.cumul[i] >= self.s:
                troncon = self.cumul[i] - self.cumul[i - 1]
                r = (self.s - self.cumul[i - 1]) / troncon if troncon else 0.0
                (x1, y1), (x2, y2) = self.chemin[i - 1], self.chemin[i]
                return x1 + r * (x2 - x1), y1 + r * (y2 - y1)
        return self.chemin[-1]


class Suiveur:
    """Décide des buts, sans ROS : le futur cœur du rôle Suivi.

    decider() renvoie ('but', x, y, cap), ('annuler', raison) ou None.
    """

    def __init__(self):
        self.mesures = deque()       # (instant, x, y) de la dernière seconde
        self.vue = None              # instant de la dernière mesure
        self.pres = 0                # mesures de suite à moins de TROP_PRES
        self.envoye = None           # (instant, x, y) du dernier but
        self.detour = None           # depuis quand Nav2 fait un grand détour
        self.pause = 0.0             # pas de but avant cet instant
        self.annulations = 0         # de suite, pour secours ou détour
        self.echec = False

    def mesurer(self, t, robot, personne):
        """Nouvelle position de la personne, dans le repère de la carte."""
        self.vue = t
        self.mesures.append((t, *personne))
        self.pres = self.pres + 1 if math.dist(robot, personne) < TROP_PRES else 0

    def decider(self, t, robot, en_route, secours, reste):
        """Indiquer à chaque tour : trajet en cours, manœuvres de secours, chemin restant (m)."""
        while self.mesures and t - self.mesures[0][0] > LISSAGE:
            self.mesures.popleft()
        if en_route:
            if self.pres >= 2:
                self.annulations = 0
                return 'annuler', 'trop près'
            if self.vue is None or t - self.vue > PERDUE:
                return 'annuler', 'personne perdue'
            if secours or self.grand_detour(t, robot, reste):
                self.detour = None
                self.pause = t + PAUSE
                self.annulations += 1
                self.echec = self.annulations >= ESSAIS
                return 'annuler', 'secours' if secours else 'grand détour'
            if t - self.pause > 10.0:        # 10 s sans ennui : on oublie les précédents
                self.annulations = 0
        if self.echec or t < self.pause or not self.mesures or t - self.vue > MUETTE:
            return None
        x = statistics.fmean(m[1] for m in self.mesures)
        y = statistics.fmean(m[2] for m in self.mesures)
        d = math.dist(robot, (x, y))
        if d < (TROP_PRES if en_route else REPARTIR):
            return None
        cap = math.atan2(y - robot[1], x - robot[0])
        but = x - DISTANCE * math.cos(cap), y - DISTANCE * math.sin(cap)
        if self.envoye and t - self.envoye[0] < ENTRE_BUTS:
            return None
        if en_route and math.dist(but, self.envoye[1:]) < DEPLACEMENT:
            return None
        self.envoye = (t, *but)
        return 'but', *but, cap

    def grand_detour(self, t, robot, reste):
        """Vrai si le chemin de Nav2 est bien plus long que la ligne droite depuis DETOUR."""
        if reste is None or reste <= 2 * math.dist(robot, self.envoye[1:]) + 1.0:
            self.detour = None
            return False
        self.detour = self.detour or t
        return t - self.detour > DETOUR


class Essai:
    def __init__(self):
        self.nav = BasicNavigator()
        self.nav.set_parameters([Parameter('use_sim_time', value=True)])
        self.tf = Buffer()
        self.ecoute = TransformListener(self.tf, self.nav)
        # Le répartiteur ne connaît pas cet essai : sans commande, il mettrait Nav2 en veille.
        self.eveil = self.nav.create_publisher(String, '/argos/commande', 10)
        self.scan = None
        self.nav.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m),
                                     qos_profile_sensor_data)
        self.vitesses = (0.0, 0.0)          # roues : avance, rotation
        self.nav.create_subscription(Odometry, '/odom', self.lire_odom, qos_profile_sensor_data)
        self.bilan = {'préemptions': 0, 'refus': 0, 'sans réponse': 0, 'abandons': 0,
                      'annulations': {}, 'réponse la plus longue (ms)': 0}
        self.pret = None                    # personne trop près depuis (pour le temps d'arrêt)
        self.arrets = []                    # s entre « trop près » et le robot immobile
        self.annulation = False             # annulation déjà demandée
        self.total_arrets, self.metres = 0, 0.0
        self.creer_corps()

    def creer_corps(self):
        """Deux jambes dans Gazebo, déplacées par un service relié à ROS."""
        sdf = JAMBES.replace('\n', ' ').replace('"', '\\"')
        subprocess.run(['gz', 'service', '-s', f'/world/{MONDE}/create', '--reqtype',
                        'gz.msgs.EntityFactory', '--reptype', 'gz.msgs.Boolean',
                        '--timeout', '3000', '--req',
                        f'sdf: "{sdf}", pose: {{position: {{x: 0, y: 0, z: -5}}}}'], check=True)
        service = f'/world/{MONDE}/set_pose'
        self.pont = subprocess.Popen(
            ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
             f'{service}@ros_gz_interfaces/srv/SetEntityPose'], start_new_session=True)
        self.corps = self.nav.create_client(SetEntityPose, service)
        if not self.corps.wait_for_service(timeout_sec=15):
            raise SystemExit('Gazebo ne répond pas : corps impossible à déplacer.')

    def lire_odom(self, m):
        self.vitesses = (abs(m.twist.twist.linear.x), abs(m.twist.twist.angular.z))

    def maintenant(self):
        return self.nav.get_clock().now().nanoseconds / 1e9

    def robot(self):
        """Position (x, y) du robot sur la carte, ou None."""
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time()).transform.translation
            return t.x, t.y
        except TransformException:
            return None

    def visible(self, personne):
        """Vrai si le LiDAR voit quelque chose à moins de 60 cm de la personne.

        Large : la position d'AMCL peut s'écarter de celle de Gazebo de 30 cm et plus.
        """
        try:
            t = self.tf.lookup_transform('map', self.scan.header.frame_id, Time()).transform
        except (TransformException, AttributeError):
            return False
        cap = 2 * math.atan2(t.rotation.z, t.rotation.w)
        for i, d in enumerate(self.scan.ranges):
            if self.scan.range_min < d < self.scan.range_max:
                a = cap + self.scan.angle_min + i * self.scan.angle_increment
                point = (t.translation.x + d * math.cos(a), t.translation.y + d * math.sin(a))
                if math.dist(point, personne) < 0.6:
                    return True
        return False

    def pose(self, x, y, cap=0.0):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self.nav.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(cap / 2), math.cos(cap / 2)
        return p

    def attendre(self, secondes):
        """Attend en temps simulé, en laissant ROS travailler."""
        fin = self.nav.get_clock().now().nanoseconds + secondes * 1e9
        while self.nav.get_clock().now().nanoseconds < fin:
            rclpy.spin_once(self.nav, timeout_sec=0.02)

    def placer(self, x, y, z=0.0):
        """Déplace les jambes ; tournées face au robot."""
        rx, ry = self.robot() or (x, y)
        demande = SetEntityPose.Request()
        demande.entity.name, demande.entity.type = 'personne', demande.entity.MODEL
        demande.pose = self.pose(x, y, math.atan2(y - ry, x - rx)).pose
        demande.pose.position.z = z
        self.corps.call_async(demande)

    def attendre_nav2(self, futur):
        """Attend une réponse de Nav2, DELAI_NAV2 au plus (goToPose attendrait sans fin)."""
        debut = time.monotonic()
        rclpy.spin_until_future_complete(self.nav, futur, timeout_sec=DELAI_NAV2)
        duree = round(1000 * (time.monotonic() - debut))
        self.bilan['réponse la plus longue (ms)'] = max(
            duree, self.bilan['réponse la plus longue (ms)'])
        if not futur.done():
            self.bilan['sans réponse'] += 1
            print('  !! Nav2 ne répond pas', flush=True)
        return futur.done()

    def envoyer(self, x, y, cap):
        """Comme BasicNavigator.goToPose, avec une attente bornée."""
        but = NavigateToPose.Goal(pose=self.pose(x, y, cap), behavior_tree=ARBRE)
        self.nav.feedback = None
        futur = self.nav.nav_to_pose_client.send_goal_async(but, self.nav._feedbackCallback)
        if not self.attendre_nav2(futur):
            return False
        if not futur.result().accepted:
            self.bilan['refus'] += 1
            return False
        self.nav.goal_handle = futur.result()
        self.nav.result_future = self.nav.goal_handle.get_result_async()
        return True

    def annuler(self, raison):
        self.bilan['annulations'][raison] = self.bilan['annulations'].get(raison, 0) + 1
        self.attendre_nav2(self.nav.goal_handle.cancel_goal_async())

    def en_route(self):
        """Vrai si un trajet est en cours ; compte les abandons de Nav2."""
        futur = self.nav.result_future
        if futur is None:
            return False
        if not futur.done():
            return True
        if futur.result().status == GoalStatus.STATUS_ABORTED:
            self.bilan['abandons'] += 1
            print('  !! abandon de Nav2', flush=True)
        self.nav.result_future = None
        return False

    def suivre(self, suiveur, personne, vue):
        """Un tour du suivi : mesurer, décider, agir."""
        robot, t = self.robot(), self.maintenant()
        if vue:
            suiveur.mesurer(t, robot, [c + random.gauss(0, BRUIT) for c in personne])
        en_route = self.en_route()
        if en_route and self.annulation:        # annulation demandée : attendre l'arrêt
            return                              # (un but envoyé maintenant serait annulé aussi)
        retour = self.nav.feedback if en_route else None
        action = suiveur.decider(t, robot, en_route,
                                 retour.number_of_recoveries if retour else 0,
                                 retour.distance_remaining if retour else None)
        if action is None:
            return
        if action[0] == 'annuler':
            self.annulation = True
            self.annuler(action[1])
            if action[1] != 'trop près':
                print(f'  annulé : {action[1]}', flush=True)
            return
        self.annulation = False
        if self.envoyer(*action[1:]) and en_route:
            self.bilan['préemptions'] += 1

    def phase(self, nom, suiveur, marcheur, vitesse, duree, vue=True):
        """Fait marcher la personne, suit, imprime les distances ; renvoie (arrêts, pire)."""
        self.eveil.publish(String(data='repos'))     # compte comme une activité
        distances, vues, arrets, pire = [], [], 0, 0.0
        immobile = None                              # robot immobile et loin depuis
        debut = precedent = self.maintenant()
        while (t := self.maintenant()) - debut < duree and not suiveur.echec:
            marcheur.avancer(vitesse * (t - precedent))
            precedent = t
            personne = marcheur.position()
            self.placer(*personne)
            self.suivre(suiveur, personne, vue)
            self.attendre(PERIODE)
            d, t = math.dist(self.robot(), personne), self.maintenant()
            distances.append(d)
            vues.append(self.visible(personne))
            arrete = self.vitesses[0] < 0.02 and self.vitesses[1] < 0.05
            if d > REPARTIR and arrete:
                immobile = immobile or t
                if pire <= 0.3 < t - immobile:
                    arrets += 1
                pire = max(pire, t - immobile)
            else:
                immobile = None
            if d >= TROP_PRES:
                self.pret = None
            elif self.pret is None:
                self.pret = t
            elif arrete and self.pret > 0:
                self.arrets.append(t - self.pret)
                self.pret = -1.0                     # compté, jusqu'à ce qu'elle s'éloigne
        if not distances:
            return 0, 0.0
        print(f'{nom:28s} médiane {statistics.median(distances):.2f} m, '
              f'de {min(distances):.2f} à {max(distances):.2f}, fin {distances[-1]:.2f} ; '
              f'immobile et loin : {pire:.1f} s ; '
              f'vue par le LiDAR : {100 * sum(vues) / len(vues):.0f} %', flush=True)
        return arrets, pire

    def suivi(self, vers, vitesse):
        """Un suivi complet. Renvoie False s'il a échoué."""
        # La personne marche sur un chemin libre, calculé par Nav2 (robot à l'arrêt).
        chemin = self.nav.getPath(self.pose(*self.robot()), self.pose(*vers), use_start=True)
        self.nav.result_future = None        # celui de getPath : pas un trajet
        if chemin is None:
            print('Pas de chemin libre vers cette destination.')
            return False
        marcheur = Marcheur([(p.pose.position.x, p.pose.position.y) for p in chemin.poses])
        marcheur.avancer(AVANCE)
        suiveur, self.annulation = Suiveur(), False
        marche = (min(marcheur.longueur, 22.0) - AVANCE - 5 * vitesse) / vitesse     # s
        print(f'chemin de {marcheur.longueur:.1f} m ; personne à {vitesse} m/s')
        for nom, v, duree, vue in (
                ('elle marche', vitesse, marche / 2, True),
                ('elle s\'arrête', 0.0, 10, True),
                ('elle repart', vitesse, marche / 4, True),
                ('non vue pendant 5 s', vitesse, 5, False),
                ('revue, elle marche', vitesse, marche / 4, True),
                ('demi-tour vers le robot', -0.4, 2, True),
                ('elle reste là', 0.0, 8, True)):
            arrets, pire = self.phase(nom, suiveur, marcheur, v, duree, vue)
            if v > 0 and vue:
                self.total_arrets += arrets
                self.metres += v * duree
        if suiveur.echec:
            print('  !! ECHEC du suivi : secours ou détour 3 fois de suite', flush=True)
        return not suiveur.echec

    def rentrer(self):
        """Retour à « base », jugé par la distance. Renvoie True si le robot y est."""
        if self.en_route():
            self.annuler('fin du suivi')
        self.attendre(1.0)
        self.en_route()
        self.placer(0.0, 0.0, -5.0)                  # la personne disparaît
        if not self.envoyer(0.0, 0.0, 0.0):
            return False
        debut = self.maintenant()
        while self.en_route() and self.maintenant() - debut < 240:
            self.eveil.publish(String(data='repos'))
            self.attendre(1.0)
        ecart = math.dist(self.robot(), (0.0, 0.0))
        print(f'retour à base : {self.maintenant() - debut:.0f} s, écart {ecart:.2f} m',
              flush=True)
        return ecart < 0.4

    def fermer(self):
        if self.nav.result_future and not self.nav.result_future.done():
            self.annuler('fin')
        os.killpg(self.pont.pid, signal.SIGTERM)     # ros2 run et le pont lui-même
        subprocess.run(['gz', 'service', '-s', f'/world/{MONDE}/remove', '--reqtype',
                        'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean', '--timeout',
                        '3000', '--req', 'name: "personne", type: MODEL'], check=False)


def main():
    options = argparse.ArgumentParser(description='Suivre une cible mobile avec Nav2')
    options.add_argument('--nombre', type=int, default=len(PARCOURS), help='suivis à faire')
    o = options.parse_args()
    if os.environ.get('ROS_DOMAIN_ID', '0') == '0':
        sys.exit('Refus : simulation non isolée du vrai robot (voir en tête de fichier).')

    rclpy.init()
    essai = Essai()
    limite = time.monotonic() + 15
    while essai.robot() is None and time.monotonic() < limite:
        rclpy.spin_once(essai.nav, timeout_sec=0.1)
    if essai.robot() is None:
        sys.exit('Position du robot inconnue : le placer sur la carte.')

    reussis = retours = 0
    try:
        for i, (vers, vitesse) in enumerate(PARCOURS[:o.nombre], 1):
            print(f'##### suivi {i} vers {vers}', flush=True)
            reussis += essai.suivi(vers, vitesse)
            retours += essai.rentrer()
    finally:
        essai.fermer()
        print(f'##### {reussis} suivis et {retours} retours réussis sur {o.nombre} ; '
              f'{essai.total_arrets} arrêts en {essai.metres:.0f} m de marche')
        print(f'arrêt du robot après « trop près » : '
              f'{[round(a, 1) for a in essai.arrets]} s')
        print(essai.bilan)


if __name__ == '__main__':
    main()
