"""Angle réel de la tête pour chaque angle annoncé, tête à l'arrêt, dans les deux sens.

Mesuré par l'image (mêmes points repères que retard_image.py), de proche en proche. Rien ne
doit bouger devant le robot ; roues immobiles.
  python3 etalonner_tete.py            (sur le Pi, ROS 2 chargé, programme du robot en marche)
"""
import time

from geometry_msgs.msg import Vector3
import numpy as np
import rclpy
from retard_image import HAUTEUR, reperes, rotation
from argos_vision.flux import Flux  # noqa: I100 (chemin ajouté par retard_image)

PAS = 7.5


def main():
    rclpy.init()
    noeud = rclpy.create_node('etalonner_tete')
    tete = noeud.create_publisher(Vector3, '/argos/tete/viser', 10)
    flux = Flux()
    time.sleep(1.0)

    def image_a(x):
        tete.publish(Vector3(x=float(x), y=HAUTEUR, z=0.0))
        time.sleep(1.2)
        numero, _, _ = flux.suivante(0)
        return reperes(flux.suivante(numero)[2])            # image prise après l'arrêt

    image_a(0)
    aller = np.arange(0, 45.1, PAS)
    parcours = [*aller, *aller[-2::-1], *-aller[1:], *-aller[-2::-1]]
    avant, reel, mesures = image_a(0), 0.0, []
    for x in parcours:
        ici = image_a(x)
        delta = rotation(avant, ici)
        if delta is None:
            raise SystemExit(f'Pas assez de points repères à {x}°')
        reel, avant = reel + delta, ici
        mesures.append((x, reel))
        print(f'{x:+6.1f}° annoncés : {reel:+6.1f}° réels', flush=True)
    tete.publish(Vector3())
    flux.fermer()
    x, y = np.array(mesures).T
    pente, origine = np.polyfit(x, y, 1)
    reste = y - pente * x - origine
    print(f'{pente:.3f}° réel par degré ; écart à la droite : {np.abs(reste).max():.1f}° au plus')
    time.sleep(0.5)
    noeud.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
