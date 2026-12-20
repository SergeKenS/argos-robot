"""Combien de temps entre la prise d'une image et son arrivée ? Tête seule, roues immobiles.

La tête oscille devant une pièce où rien ne bouge. Des points repères donnent l'angle réel de
la caméra dans chaque image ; on cherche le retard pour lequel il colle à l'angle annoncé.
  python3 retard_image.py            (sur le Pi, ROS 2 chargé, programme du robot en marche)
"""
import math
from pathlib import Path
import sys
import time

import cv2
from geometry_msgs.msg import Vector3
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'src' / 'argos_vision'))
from argos_vision.flux import Flux  # noqa: E402
from argos_vision.geometrie import direction  # noqa: E402

DUREE = 20.0
AMPLITUDE, HAUTEUR = float((sys.argv + [12.0])[1]), 20.0      # degrés annoncés
POINTS = cv2.ORB_create(800)


def reperes(jpeg):
    gris = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_REDUCED_GRAYSCALE_2)
    points, marques = POINTS.detectAndCompute(gris, None)
    # Direction de chaque point, tête levée comprise (image lue à moitié de sa taille)
    levee = math.radians(HAUTEUR)
    return np.degrees([direction(2 * p.pt[0], 2 * p.pt[1], levee) for p in points]), marques


def rotation(reference, image):
    """Angle (°, gauche +) dont la caméra a tourné depuis la référence, ou None."""
    if reference[1] is None or image[1] is None:
        return None
    paires = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(reference[1], image[1])
    if len(paires) < 30:
        return None
    ecarts = (reference[0][[p.queryIdx for p in paires]]
              - image[0][[p.trainIdx for p in paires]])
    # La plupart des bonnes paires donnent le même angle : centre du groupe le plus dense.
    centre = ecarts[np.argmax([np.sum(np.abs(ecarts - e) < 0.5) for e in ecarts])]
    groupe = ecarts[np.abs(ecarts - centre) < 0.5]
    return float(np.median(groupe)) if len(groupe) > 15 else None


def comparer(images, reference, ta, a, debut):
    """Cherche le retard (à partir de « debut », s) entre les images et les angles (ta, a)."""
    mesures = [(h, rotation(reference, reperes(j))) for h, j in images]
    ti, reel = np.array([m for m in mesures if m[1] is not None]).T
    print(f'{len(ti)} images utiles sur {len(images)}, {len(ta)} angles, '
          f'rotation de {reel.min():.0f} à {reel.max():.0f}°')
    erreurs = []
    for retard in np.arange(debut, debut + 0.25, 0.005):
        m = np.stack([np.interp(ti - retard, ta, a), np.ones(len(ti))], axis=1)
        s = np.linalg.lstsq(m, reel, rcond=None)[0]
        reste = np.abs(m @ s - reel)
        garde = reste < 3 * np.median(reste) + 0.2          # points mal appariés
        s = np.linalg.lstsq(m[garde], reel[garde], rcond=None)[0]
        erreurs.append((np.sqrt(np.mean((m[garde] @ s - reel[garde]) ** 2)), retard, s[0]))
    erreur, retard, pente = min(erreurs)
    print(f'retard {1000 * retard:.0f} ms, {pente:.2f}° réel par degré annoncé, '
          f'reste {erreur:.2f}°')
    print('  '.join(f'{1000 * r:.0f} ms : {e:.2f}°' for e, r, _ in erreurs[::4]))


def main():
    rclpy.init()
    noeud = rclpy.create_node('retard_image')
    angles, images = [], []
    qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    noeud.create_subscription(Vector3, '/argos/tete/angles',
                              lambda m: angles.append((time.time(), m.x)), qos)
    tete = noeud.create_publisher(Vector3, '/argos/tete/viser', 10)
    flux, numero = Flux(), 0
    reference = None
    debut = time.time()
    while time.time() - debut < DUREE + 3:
        t = time.time() - debut - 3
        x = AMPLITUDE * math.sin(2 * math.pi * 0.4 * t) if t > 0 else 0.0
        tete.publish(Vector3(x=x, y=HAUTEUR, z=0.0))
        fin = time.time() + 0.05
        while time.time() < fin:
            rclpy.spin_once(noeud, timeout_sec=0.005)
            recue = flux.suivante(numero, 0.002)
            if recue is None:
                continue
            numero, heure, jpeg = recue
            if -0.8 < t < -0.3:
                reference = reperes(jpeg)
            elif t > 0.2:
                images.append((heure, jpeg))                # calculs faits après
    tete.publish(Vector3(x=0.0, y=0.0, z=0.0))
    flux.fermer()
    ta, a = np.array(angles).T
    comparer(images, reference, ta, a, 0.0)
    noeud.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
