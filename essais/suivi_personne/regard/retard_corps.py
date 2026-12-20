"""Combien de temps entre l'image et l'odométrie ? LE CORPS PIVOTE (voir pivot.py).

Même méthode que retard_image.py, tête fixe : les points repères donnent la rotation réelle
de la caméra, comparée au cap des roues. Personne ni rien ne doit bouger devant le robot.
  python3 retard_corps.py [vitesse en °/s, 40 par défaut]
"""
import sys
import threading
import time

from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry
import numpy as np
from pivot import Pivot
import rclpy
from rclpy.executors import ExternalShutdownException
from retard_image import comparer, HAUTEUR, reperes
from argos_vision.flux import Flux  # noqa: I100 (chemin ajouté par retard_image)

DUREE = 16.0


def main():
    vitesse = float((sys.argv + [40.0])[1])
    rclpy.init()
    noeud = rclpy.create_node('retard_corps')
    caps, images = [], []

    def recevoir(m):
        q = m.pose.pose.orientation
        caps.append((m.header.stamp.sec + m.header.stamp.nanosec / 1e9,
                     np.degrees(2 * np.arctan2(q.z, q.w))))
    noeud.create_subscription(Odometry, '/odom', recevoir, 10)
    tete = noeud.create_publisher(Vector3, '/argos/tete/viser', 10)
    pivot = Pivot(noeud, vitesse)

    def tourner():
        try:
            rclpy.spin(noeud)
        except ExternalShutdownException:
            pass
    fil = threading.Thread(target=tourner, daemon=True)
    fil.start()
    flux = Flux()
    try:
        time.sleep(1.0)
        tete.publish(Vector3(x=0.0, y=HAUTEUR, z=0.0))
        time.sleep(2.0)
        numero, _, jpeg = flux.suivante(0)
        reference = reperes(jpeg)
        pivot.demarrer()
        debut = time.monotonic()
        while time.monotonic() - debut < DUREE and pivot.raison is None:
            recue = flux.suivante(numero)
            if recue is not None:
                numero, heure, jpeg = recue
                images.append((heure, jpeg))
    finally:
        pivot.finir()
        tete.publish(Vector3())
        flux.fermer()
    ta, a = np.array(caps).T
    comparer(images, reference, ta, np.degrees(np.unwrap(np.radians(a))), -0.1)
    trous = np.diff(ta)
    print(f'odométrie toutes les {1000 * np.median(trous):.0f} ms, '
          f'{1000 * trous.max():.0f} au pire')
    rclpy.shutdown()
    fil.join(timeout=2)


if __name__ == '__main__':
    main()
