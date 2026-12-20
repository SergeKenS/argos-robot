"""Étape 4 : enregistrer ce que voit le robot, immobile, pendant qu'une personne marche.

Enregistre avec « ros2 bag » : LiDAR, odométrie, angles de la tête et image. La caméra
ne passe pas par ROS : ce script lit son flux et le republie, daté, le temps de l'essai.
Les roues ne reçoivent aucun ordre.

Sur le Pi (ROS 2 chargé, programme du robot en marche), une scène à la fois :
  python3 enregistrer.py seul
  python3 enregistrer.py porte --duree 40

Signal pour la personne : la tête se lève = ça enregistre ; elle se baisse = fini.

Les fichiers vont dans ~/argos_essais/suivi, HORS du dépôt : le dépôt est public et on y
voit des personnes.
"""
import argparse
import os
import signal
import subprocess
import threading
import time
import urllib.request

from geometry_msgs.msg import Vector3
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, LaserScan
from std_msgs.msg import String

DOSSIER = os.path.expanduser('~/argos_essais/suivi')
FLUX = 'http://127.0.0.1:8081/flux'
IMAGE = '/argos/essai/image'
SUJETS = ['/scan', '/odom', '/tf', '/tf_static', '/argos/tete/angles', IMAGE]
DUREE_MAX = 100.0       # s : sans commande, le robot se met en veille après 120 s
MINIMUM = {'image': 10.0, 'LiDAR': 8.0}     # par seconde (attendu : 15 et 10)


class Enregistreur(Node):
    def __init__(self):
        super().__init__('enregistrer_suivi')
        self.compte = {'image': 0, 'LiDAR': 0}
        self.erreur, self.actif = None, True
        self.pub_image = self.create_publisher(CompressedImage, IMAGE, 10)
        self.pub_tete = self.create_publisher(Vector3, '/argos/tete/viser', 10)
        self.pub_commande = self.create_publisher(String, '/argos/commande', 10)
        self.create_subscription(LaserScan, '/scan', self.recevoir_scan, qos_profile_sensor_data)
        self.fil = threading.Thread(target=self.lire_camera, daemon=True)
        self.fil.start()

    def recevoir_scan(self, _):
        self.compte['LiDAR'] += 1

    def lire_camera(self):
        """Lit les JPEG du nœud « camera » et les publie tels quels, avec l'heure."""
        try:
            with urllib.request.urlopen(FLUX, timeout=10) as flux:
                while self.actif:
                    ligne = flux.readline()
                    if not ligne:
                        raise OSError('flux coupé')
                    if not ligne.lower().startswith(b'content-length:'):
                        continue
                    taille = int(ligne.split(b':')[1])
                    flux.readline()                     # ligne vide avant l'image
                    m = CompressedImage(format='jpeg', data=flux.read(taille))
                    m.header.stamp = self.get_clock().now().to_msg()
                    m.header.frame_id = 'camera'
                    self.pub_image.publish(m)
                    self.compte['image'] += 1
        except (OSError, ValueError) as erreur:
            self.erreur = f'caméra : {erreur}'

    def attendre(self, duree):
        fin = time.monotonic() + duree
        while time.monotonic() < fin:
            rclpy.spin_once(self, timeout_sec=0.05)

    def lever_tete(self, degres):
        self.pub_tete.publish(Vector3(x=0.0, y=float(degres), z=0.0))


def main():
    options = argparse.ArgumentParser(description='Enregistrer une scène de suivi')
    options.add_argument('scene', help='nom de la scène (ex. seul, porte, croisement)')
    options.add_argument('--duree', type=float, default=60.0, help=f'{DUREE_MAX:.0f} s au plus')
    options.add_argument('--depart', type=float, default=10.0, help='temps pour se placer (s)')
    options.add_argument('--tete', type=float, default=20.0, help='hauteur de la tête (degrés)')
    o = options.parse_args()
    if o.duree > DUREE_MAX:
        options.error(f'{DUREE_MAX:.0f} s au plus : ensuite le robot se met en veille')
    os.makedirs(DOSSIER, exist_ok=True)
    sortie = os.path.join(DOSSIER, f'{time.strftime("%Y%m%d_%H%M%S")}_{o.scene}')

    rclpy.init()
    noeud = Enregistreur()
    noeud.attendre(1.0)                          # le temps de trouver les autres nœuds
    noeud.pub_commande.publish(String(data='reveiller'))
    noeud.lever_tete(0)
    print(f'Place-toi : départ dans {o.depart:.0f} s, quand la tête se lève.', flush=True)
    noeud.attendre(max(0.0, o.depart - 3))
    bag = subprocess.Popen(['ros2', 'bag', 'record', '--disable-keyboard-controls', '-o', sortie,
                            '--topics', *SUJETS], start_new_session=True,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        noeud.attendre(3.0)                      # « ros2 bag » s'abonne aux sujets
        if bag.poll() is not None:
            raise SystemExit('« ros2 bag » n\'a pas démarré.')
        noeud.lever_tete(o.tete)
        print('Ça enregistre.', flush=True)
        avant, debut = dict(noeud.compte), time.monotonic()
        noeud.attendre(o.duree)
        duree = time.monotonic() - debut
        rythme = {nom: (noeud.compte[nom] - avant[nom]) / duree for nom in avant}
        noeud.lever_tete(0)
        noeud.attendre(0.5)
    finally:
        if bag.poll() is None:
            os.killpg(bag.pid, signal.SIGINT)    # arrêt propre : le fichier est refermé
            bag.wait(timeout=20)
    subprocess.run(['ros2', 'bag', 'info', sortie], check=False)
    manque = [f'{nom} {rythme[nom]:.1f}/s' for nom in rythme if rythme[nom] < MINIMUM[nom]]
    if noeud.erreur:
        manque.append(noeud.erreur)
    print('À REFAIRE : ' + ', '.join(manque) if manque else
          f'BON : {rythme["image"]:.1f} images/s, LiDAR {rythme["LiDAR"]:.1f} tours/s')
    noeud.actif = False              # la lecture de la caméra finit avant le nœud
    noeud.fil.join(timeout=2)
    noeud.destroy_node()
    rclpy.shutdown()
    raise SystemExit(1 if manque else 0)


if __name__ == '__main__':
    main()
