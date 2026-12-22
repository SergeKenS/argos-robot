"""Mesure le vrai nœud « regard » (argos_vision) sur Argos, comme l'essai de l'étape 6.

Active le regard sans le rôle Suivi (paramètre « essai »), écoute ce qu'il publie, la tête
et les roues, puis affiche le bilan. Aucune image n'est enregistrée ; un journal de chiffres
est écrit dans ~/argos_essais/regard (hors du dépôt). La personne suivie est la plus proche
au départ : se placer devant le robot avant de lancer.

Sur le Pi, programme du robot en marche (le nœud « regard » en fait partie) :
  source /opt/ros/jazzy/setup.bash && source ~/Documents/Projet/argos_ws/install/setup.bash
  python3 mesurer.py --duree 60 --cas "marche de côté"
  python3 mesurer.py --duree 60 --pivot 40      LES ROUES TOURNENT (va-et-vient, pivot.py)
"""
import argparse
import csv
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import threading
import time

from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry
import numpy as np
from pivot import Pivot
import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'src' / 'argos_vision'))
from argos_vision import cible  # noqa: E402
from argos_vision.visee import BUTEE  # noqa: E402

JOURNAUX = os.path.expanduser('~/argos_essais/regard')
PROCESSUS = 'lib/argos_vision/regar[d]'


class Mesure:
    """Note tout ce que publient le regard, la tête et les roues, avec l'heure d'arrivée."""

    def __init__(self, noeud):
        self.noeud = noeud
        self.cibles, self.tete, self.caps, self.ordres = [], [], [], []
        dernier = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        noeud.create_subscription(String, cible.TOPIC, self.recevoir_cible, 10)
        noeud.create_subscription(Vector3, '/argos/tete/angles', self.recevoir_tete, dernier)
        noeud.create_subscription(Vector3, '/argos/tete/viser',
                                  lambda m: self.ordres.append(time.time()), 10)
        noeud.create_subscription(Odometry, '/odom', self.recevoir_odom, 10)
        self.reglage = noeud.create_client(SetParameters, '/regard/set_parameters')

    def recevoir_cible(self, m):
        message = cible.lire(m.data)
        if message is not None:
            self.cibles.append((time.time(), message))

    def recevoir_tete(self, m):
        self.tete.append((time.time(), m.x))

    def recevoir_odom(self, m):
        q = m.pose.pose.orientation
        self.caps.append((time.time(), math.degrees(2 * math.atan2(q.z, q.w))))

    def essai(self, actif):
        """Active ou arrête le regard (paramètre « essai » du nœud)."""
        if not self.reglage.wait_for_service(timeout_sec=5.0):
            raise SystemExit('Nœud « regard » introuvable : robot lancé ? (robot.launch.py)')
        valeur = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=actif)
        self.reglage.call_async(SetParameters.Request(
            parameters=[Parameter(name='essai', value=valeur)]))


def processeur():
    """Temps de calcul consommé par le nœud « regard » jusqu'ici (s), ou None."""
    try:
        pid = subprocess.check_output(['pgrep', '-f', PROCESSUS], text=True).split()[0]
        with open(f'/proc/{pid}/stat') as f:
            champs = f.read().rsplit(')', 1)[1].split()
        return (int(champs[11]) + int(champs[12])) / os.sysconf('SC_CLK_TCK')
    except (subprocess.CalledProcessError, IndexError, OSError):
        return None


def bilan(m, debut, duree, calcul):
    analyses = [(r, c) for r, c in m.cibles if c['mode'] in (cible.SUIT, cible.CHERCHE)]
    chargement = [r for r, c in m.cibles if c['mode'] == cible.CHARGEMENT]
    if any(c['mode'] == cible.PANNE for _, c in m.cibles):
        print('PANNE : voir le journal de la page (modèles ou ncnn absents).')
    if not analyses:
        print('Aucune image analysée : caméra, LiDAR ou roues muets ?')
        return
    premiere = analyses[0][0] - debut
    reponse = next((r for r, _ in m.cibles if r >= debut), debut) - debut
    retards = np.array([r - c['t'] for r, c in analyses])
    print(f'premier message {reponse:.2f} s après l\'activation (au plus '
          f'{cible.DEMARRAGE:.0f}) ; première image analysée après {premiere:.1f} s '
          f'({len(chargement)} messages « chargement »)')
    texte = '' if calcul is None else f' ; processeur {calcul / duree:.2f} cœur'
    cadence = (len(analyses) - 1) / (analyses[-1][0] - analyses[0][0])
    print(f'{len(analyses)} images, {cadence:.1f}/s{texte} ; retard de la '
          f'réponse {1000 * np.median(retards):.0f} ms, 95 % sous '
          f'{1000 * np.percentile(retards, 95):.0f}')
    # Silence = trou entre deux messages, quels qu'ils soient, après le premier
    silences = np.diff([r for r, _ in m.cibles if r >= debut])
    print(f'plus long silence du regard : {1000 * silences.max():.0f} ms '
          f'(le rôle s\'arrête au-delà de {1000 * cible.SILENCE:.0f})')
    if len(m.caps) > 2:
        t, cap = np.array(m.caps).T
        tourne = np.gradient(np.unwrap(np.radians(cap)), t)
        print(f'corps : {np.degrees(np.percentile(np.abs(tourne), 98)):.0f} °/s au plus')
    quelquun = [c for _, c in analyses if c.get('personnes')]
    suivies = [c for _, c in analyses if c['mode'] == cible.SUIT]
    print(f'quelqu\'un dans {100 * len(quelquun) / len(analyses):.0f} % des images')
    if not suivies:
        print('Personne de désigné : se placer devant le robot.')
        return
    e = np.abs([c['ecart'] for c in suivies])
    sures = sum(1 for c in suivies if c.get('sure'))
    print(f'bonne personne dans {100 * len(suivies) / len(analyses):.0f} % des images '
          f'(sûre dans {100 * sures / len(suivies):.0f} %) ; écart au centre '
          f'{np.median(e):.1f}° (médian), 95 % sous {np.percentile(e, 95):.1f}°')
    angles = np.array([a for t, a in m.tete if t >= debut])
    if len(angles):
        ordres = np.diff(m.ordres) if len(m.ordres) > 1 else np.array([0.0])
        print(f'tête de {angles.min():+.0f} à {angles.max():+.0f}°, en butée '
              f'{100 * np.mean(np.abs(angles) > BUTEE - 1):.0f} % des annonces ; ordres '
              f'toutes les {1000 * np.median(ordres):.0f} ms (pire {1000 * ordres.max():.0f})')


def main():
    options = argparse.ArgumentParser(description='Mesure le nœud « regard »')
    options.add_argument('--duree', type=float, default=60.0, help='durée (s)')
    options.add_argument('--pivot', type=float, default=0.0,
                         help='LES ROUES TOURNENT : va-et-vient à cette vitesse (°/s)')
    options.add_argument('--cas', default='essai', help='ce qui est essayé')
    o = options.parse_args()
    rclpy.init()
    noeud = rclpy.create_node('mesure_regard')
    m = Mesure(noeud)
    pivot = Pivot(noeud, o.pivot) if o.pivot else None

    def tourner():
        try:
            rclpy.spin(noeud)
        except ExternalShutdownException:
            pass
    fil = threading.Thread(target=tourner, daemon=True)
    fil.start()
    try:
        time.sleep(1.0)                                 # le temps de trouver les autres nœuds
        calcul, debut = processeur(), time.time()
        m.essai(True)
        print('Regard activé : il suit la personne la plus proche.', flush=True)
        if pivot is not None:                           # 6 s : modèles chargés, personne vue
            threading.Timer(6.0, pivot.demarrer).start()
        time.sleep(o.duree)
        fin = processeur()
        calcul = None if calcul is None or fin is None else fin - calcul
        bilan(m, debut, time.time() - debut, calcul)
        os.makedirs(JOURNAUX, exist_ok=True)
        cas = re.sub(r'[^\w-]+', '_', o.cas)          # « / » ou espace : pas dans un nom
        nom = f'{time.strftime("%Y%m%d_%H%M%S")}_{cas}_noeud.csv'
        with open(os.path.join(JOURNAUX, nom), 'w', newline='') as f:
            lignes = [{'recue': r - debut, **c} for r, c in m.cibles]
            sortie = csv.DictWriter(f, list(dict.fromkeys(k for q in lignes for k in q)))
            sortie.writeheader()
            sortie.writerows(lignes)
    finally:
        m.essai(False)
        if pivot is not None:
            pivot.finir()
        time.sleep(0.3)
        rclpy.shutdown()                    # arrête aussi le fil de ROS proprement
        fil.join(timeout=2.0)


if __name__ == '__main__':
    main()
