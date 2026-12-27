"""Essai du rôle Suivi en simulation (étapes 7c et 7e) : faux regard + fausse page, vrai reste.

Tout Argos tourne en simulation lancée (ros2 launch argos_mission argos.launch.py : Gazebo,
Nav2, répartiteur), SANS placement.
Ce script joue :
  - la page : commande « suivre », puis « choisir 1 » (la personne), STOP (« repos ») ;
  - le regard : une personne virtuelle marche devant le robot ; il la montre à choisir
    (numéro 1) jusqu'à la désignation (/argos/regard/designer), puis publie où elle est
    (/argos/regard/cible, format d'argos_vision/cible.py) tant que l'état est SUIVI.
La personne n'existe pas dans Gazebo (le LiDAR ne la voit pas) : son chemin est choisi
dans l'espace libre que voit le LiDAR au départ.

Cas :
  marche     elle marche tout droit, s'arrête, fait un pas de côté, s'arrête ; puis STOP
  cachee     elle disparaît 3 s en marchant, puis réapparaît ; puis STOP
  approche   elle revient vers le robot jusqu'à 0,3 m de son départ : il doit reculer
  perdue     elle disparaît pour de bon : le suivi doit finir seul, robot arrêté
  muet       le regard se tait en pleine marche : robot freiné, puis fin du suivi
  page       la vraie page (http://<PC>:8080/#suivi) fait « Suis-moi », choisit et STOP

  ROS_DOMAIN_ID=42 python3 faux_regard.py marche
"""
import json
import math
import os
from pathlib import Path
import sys
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path as Chemin
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'src' / 'argos_vision'))
from argos_vision import cible  # noqa: E402

ALLURE = 0.4            # m/s : la personne marche
CADENCE = 10.0          # messages du regard par seconde (comme le vrai)
PORTEE = 5.0            # m : au-delà, la caméra ne la reconnaît plus (essais 1 et 2)
VUE = math.radians(66)  # vrai champ : 38° de tête + 28° d'image (README, étape 7)
ARRETE = (0.02, 0.05)   # m/s, rad/s : en dessous, le robot est arrêté
CHOIX = 1.0             # s après « suivre » : la fausse page choisit la personne


class FauxRegard(Node):
    def __init__(self, cas):
        """Écoute le robot ; publie comme la page et le regard."""
        super().__init__('faux_regard')
        self.cas = cas
        dernier = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.etat, self.journal, self.pose, self.vitesse, self.scan = None, [], None, None, None
        self.create_subscription(String, '/argos/etat', self.recevoir_etat, dernier)
        self.create_subscription(String, '/argos/journal', self.recevoir_journal, 50)
        self.create_subscription(Odometry, 'odom', self.recevoir_odom, 10)
        self.create_subscription(LaserScan, 'scan', self.recevoir_scan, qos_profile_sensor_data)
        # Chemins du planificateur du suivi (publiés par Nav2 à chaque calcul).
        self.chemins = 0
        self.create_subscription(Chemin, '/suivi/plan', self.compter_chemin, 10)
        # Désignation de la personne (le répartiteur la relaie depuis la page).
        self.choisie = False
        self.create_subscription(String, cible.TOPIC_DESIGNER, self.recevoir_designation, 10)
        self.pub_commande = self.create_publisher(String, '/argos/commande', 10)
        self.pub_cible = self.create_publisher(String, cible.TOPIC, 10)
        self.pub_roues = self.create_publisher(Twist, 'cmd_vel', 10)    # mise en place
        self.chemin, self.muet = None, False
        self.cachee = None              # (début, fin) : elle n'est pas vue
        self.debut = self.vue_t = None
        self.mesures = []               # (t, distance robot-personne, v, w, état)

    def recevoir_etat(self, m):
        self.etat = m.data

    def recevoir_journal(self, m):
        texte = json.loads(m.data)['texte']
        self.journal.append(texte)
        print(f'  journal : {texte}')

    def recevoir_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pose = (p.x, p.y, 2 * math.atan2(q.z, q.w))
        self.vitesse = (m.twist.twist.linear.x, m.twist.twist.angular.z)

    def recevoir_designation(self, m):
        self.choisie = m.data.strip().isdigit()     # « choix » : à rechoisir
        print(f'  désignation : {m.data}')

    def compter_chemin(self, _m):
        self.chemins += 1

    def recevoir_scan(self, m):
        self.scan = m

    def libre(self, direction):
        """Distance libre (m) vue par le LiDAR dans la direction donnée (rad, gauche +)."""
        d = np.array(self.scan.ranges)
        a = self.scan.angle_min + np.arange(len(d)) * self.scan.angle_increment
        ecart = np.abs(np.remainder(a - direction + math.pi, 2 * math.pi) - math.pi)
        cone = d[(ecart < math.radians(12)) & np.isfinite(d)]
        return float(cone.min()) if len(cone) else 9.0

    def orienter(self):
        """Simulation seulement : tourne le robot vers un espace libre (au REPOS)."""
        ordre, fin = Twist(), time.time() + 30.0
        ordre.angular.z = 0.6
        while self.libre(0.0) < 3.5 + 0.8 and time.time() < fin:
            self.pub_roues.publish(ordre)
            self.attendre(0.1)
        self.pub_roues.publish(Twist())
        self.attendre(1.5)

    def preparer(self):
        """Chemin de la personne en odom : devant, puis un pas de côté (là où c'est libre)."""
        x, y, cap = self.pose
        devant = min(4.5, self.libre(0.0) - 0.8)
        if self.cas == 'approche' and self.libre(math.pi) < 2.0:
            raise SystemExit(f'Pas assez de place derrière ({self.libre(math.pi):.1f} m).')
        if devant < 2.0:
            raise SystemExit(f'Pas assez de place devant le robot ({devant + 0.8:.1f} m).')
        cote = 1 if self.libre(math.pi / 2) > self.libre(-math.pi / 2) else -1
        c, s = math.cos(cap), math.sin(cap)

        def point(avant, gauche):
            return (x + c * avant - s * gauche, y + s * avant + c * gauche)
        # (point, heure d'arrivée) ; elle attend 2 s au départ, 6 s aux arrêts.
        etapes = [(point(1.5, 0), 2.0), (point(1.5 + devant, 0), None)]
        if self.cas == 'approche':          # elle s'arrête puis revient vers le robot
            etapes = [(point(1.5, 0), 3.0), (point(0.3, 0), None), (point(0.3, 0), 8.0)]
        if self.cas == 'marche':
            etapes += [(point(1.5 + devant, 0), 6.0), (point(1.5 + devant, 1.2 * cote), None),
                       (point(1.5 + devant, 1.2 * cote), 6.0)]
        self.chemin = []
        t = 0.0
        for (p, attente), precedent in zip(etapes, [None] + etapes):
            if precedent is not None and attente is None:
                t += math.dist(p, precedent[0]) / ALLURE
            elif attente:
                t += attente
            self.chemin.append((t, p))
        print(f'Personne : {devant:.1f} m tout droit'
              + (f', puis 1,2 m à {"gauche" if cote > 0 else "droite"}'
                 if self.cas == 'marche' else '') + f' ; fin à {t:.0f} s.')
        return t

    def personne(self, t):
        """(x, y, vx, vy) au temps t (s depuis le début du suivi)."""
        for (t1, a), (t2, b) in zip(self.chemin, self.chemin[1:]):
            if t <= t2:
                r = 0.0 if t2 == t1 else max(0.0, (t - t1) / (t2 - t1))
                v = (0.0, 0.0) if t2 == t1 or a == b or t < t1 else (
                    (b[0] - a[0]) / (t2 - t1), (b[1] - a[1]) / (t2 - t1))
                return a[0] + r * (b[0] - a[0]), a[1] + r * (b[1] - a[1]), v[0], v[1]
        return (*self.chemin[-1][1], 0.0, 0.0)

    def publier(self, t):
        """Un message du regard, comme le vrai (vue, champ, portée)."""
        maintenant = time.time()
        if self.etat is None or not self.etat.startswith('SUIVI') or self.muet:
            return
        if t < 0.5:
            self.pub_cible.publish(String(data=cible.ecrire(maintenant, cible.CHARGEMENT)))
            return
        x, y, vx, vy = self.personne(t)
        rx, ry, cap = self.pose
        angle = math.remainder(math.atan2(y - ry, x - rx) - cap, 2 * math.pi)
        cachee = self.cachee is not None and self.cachee[0] <= t < self.cachee[1]
        visible = not cachee and math.dist((x, y), (rx, ry)) < PORTEE and abs(angle) < VUE
        if not self.choisie:
            # Le choix : un cadre (approché) sur la personne, si elle est en vue.
            d = math.dist((x, y), (rx, ry))
            cx, large = 0.5 - angle / VUE, min(0.4, 0.3 / max(d, 0.5))
            cadre = [1, cx - large / 2, 0.15, cx + large / 2, 0.95, round(d, 2)]
            pistes = [cadre] if visible else []
            texte = cible.ecrire(maintenant, cible.CHOIX, personnes=len(pistes), pistes=pistes,
                                 proposee=1 if visible else None)
        elif visible:
            self.vue_t, self.vue = maintenant, (x, y, vx, vy)
            texte = cible.ecrire(maintenant, cible.SUIT, sure=True, x=x, y=y, vx=vx, vy=vy,
                                 age=0.0, personnes=1)
        elif self.vue_t is None:
            texte = cible.ecrire(maintenant, cible.CHERCHE, personnes=0)
        else:
            x, y, vx, vy = self.vue
            texte = cible.ecrire(maintenant, cible.CHERCHE, x=x, y=y, vx=vx, vy=vy,
                                 age=maintenant - self.vue_t, personnes=0)
        self.pub_cible.publish(String(data=texte))

    def attendre(self, duree, t0=None):
        """Fait tourner ROS duree s ; publie et mesure si le suivi a commencé (t0)."""
        fin, prochain = time.time() + duree, 0.0
        while time.time() < fin:
            rclpy.spin_once(self, timeout_sec=0.02)
            maintenant = time.time()
            if maintenant < prochain:
                continue
            prochain = maintenant + 1 / CADENCE
            if t0 is not None:
                t = maintenant - t0
                self.publier(t)
                x, y, _, _ = self.personne(t)
                self.mesures.append((t, math.dist((x, y), self.pose[:2]), *self.vitesse,
                                     self.etat))
                # Recul : de combien le robot est passé derrière son point de départ.
                dx, dy = self.pose[0] - self.depart[0], self.pose[1] - self.depart[1]
                avance = dx * math.cos(self.cap_depart) + dy * math.sin(self.cap_depart)
                self.recul = max(self.recul, -avance)

    def commande(self, texte):
        self.pub_commande.publish(String(data=texte))

    def arrete_depuis(self, debut):
        """Temps (s) après debut où le robot s'est arrêté pour de bon, ou None."""
        roule = [t for t, _, v, w, _ in self.mesures
                 if t >= debut and (abs(v) > ARRETE[0] or abs(w) > ARRETE[1])]
        return (roule[-1] - debut + 0.1) if roule else 0.0

    def essayer(self):
        fin = time.time() + 15.0                    # découverte DDS parfois lente
        while (self.pose is None or self.scan is None or self.etat is None) and (
                time.time() < fin):
            self.attendre(0.5)
        if self.pose is None or self.scan is None:
            raise SystemExit('Ni odométrie ni LiDAR : la simulation tourne-t-elle ?')
        if self.etat != 'REPOS':
            raise SystemExit(f'Le robot doit être au REPOS (état : {self.etat}).')
        self.orienter()
        duree = self.preparer()
        self.cap_depart, self.depart, self.recul = self.pose[2], self.pose[:2], 0.0
        if self.cas == 'cachee':
            self.cachee = (4.5, 7.5)
        if self.cas == 'page':
            return self.avec_la_page()
        self.commande('suivre')
        t0 = time.time()
        self.attendre(CHOIX, t0)
        self.commande('choisir 1')                  # la personne montrée
        if self.cas == 'muet':
            self.attendre(6.0, t0)
            self.muet = True
            print('Regard muet.')
            self.attendre(6.0, t0)
            return self.bilan(CHOIX + 6.0)       # muet 6 s après le choix
        if self.cas == 'perdue':
            self.cachee = (4.5, 1e9)
            self.attendre(30.0, t0)
            return self.bilan(None)
        self.attendre(duree + 3.0, t0)
        print('STOP.')
        stop = time.time() - t0
        self.commande('repos')
        self.attendre(4.0, t0)
        return self.bilan(stop)

    def avec_la_page(self):
        """La vraie page envoie « Suis-moi », choisit la personne et STOP ; ici, le regard seul."""
        print('En attente de « Suis-moi » sur la page...', flush=True)
        fin = time.time() + 90.0
        while not (self.etat or '').startswith('SUIVI') and time.time() < fin:
            self.attendre(0.1)
        t0 = time.time()
        while (self.etat or '').startswith('SUIVI') and time.time() < t0 + 90.0:
            self.attendre(0.2, t0)
        fin = time.time() - t0                      # STOP, ou fin du suivi par le robot
        self.attendre(4.0, t0)
        return self.bilan(fin)

    def bilan(self, arret):
        m = self.mesures
        suivi = [d for t, d, _, _, e in m if e == 'SUIVI' and t > 4.0]
        fin_suivi = next((t for t, _, _, _, e in m
                          if t > 1 and not (e or '').startswith('SUIVI')), None)
        resultat = {
            'cas': self.cas,
            'distance_mediane': round(float(np.median(suivi)), 2) if suivi else None,
            'distance_min': round(min(suivi), 2) if suivi else None,
            'distance_fin': round(m[-1][1], 2),
            'fin_du_suivi': round(fin_suivi, 1) if fin_suivi else None,
            'etat_final': self.etat,
            'vitesse_max': round(max(abs(v) for _, _, v, _, _ in m), 2),
            'chemins_calcules': self.chemins,
            'recul_max': round(self.recul, 2),
            'corps_tourne': round(math.degrees(math.remainder(
                self.pose[2] - self.cap_depart, 2 * math.pi))),
        }
        if arret is not None:
            resultat['arret_apres'] = round(self.arrete_depuis(arret), 2)
        resultat['roule_a_la_fin'] = any(abs(v) > ARRETE[0] or abs(w) > ARRETE[1]
                                         for t, _, v, w, _ in m if t > m[-1][0] - 2.0)
        return resultat


def main():
    cas = sys.argv[1] if len(sys.argv) > 1 else 'marche'
    if os.environ.get('ROS_DOMAIN_ID') != '42':
        raise SystemExit('ROS_DOMAIN_ID=42 obligatoire : jamais le domaine du vrai robot.')
    rclpy.init()
    noeud = FauxRegard(cas)
    try:
        print(json.dumps(noeud.essayer(), ensure_ascii=False))
    finally:
        noeud.commande('repos')
        noeud.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
