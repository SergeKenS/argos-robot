"""Essai 1 : à quelle distance le LiDAR voit-il une personne placée devant le robot ?

Lit /scan pendant 10 s, garde les points devant le robot et cherche les chevilles :
les objets étroits les plus proches. Le robot ne bouge pas, rien n'est commandé.

Sur le Pi (ROS 2 chargé), la distance réelle se mesure du centre du LiDAR au devant
des chevilles :
  python3 distance_personne.py --reel 1.5

Le calcul (chevilles) n'utilise pas ROS : il se teste sur n'importe quel PC.
"""
import argparse
import math
import statistics
import time

LIDAR_CAP = math.pi    # rad : le LiDAR est monté à l'envers (robot.launch.py)
SAUT = 0.10            # m : écart de distance qui sépare deux objets voisins
LARGEUR_MAX = 0.25     # m : plus large qu'une jambe (mur, meuble) : ignoré
ENTRE_JAMBES = 0.50    # m : au-delà, ce n'est plus la même personne
TROU = 0.03            # m : points sans réponse tolérés dans un même objet
CHAMP = math.radians(90)   # découpage en objets bien au-delà de la zone regardée :
#                            un mur coupé à ses bords passerait pour une jambe


def objets_devant(distances, angle_min, pas, demi_angle, portee):
    """Objets dont le milieu est devant le robot : listes de points (angle, distance).

    Angles en rad, 0 = droit devant, gauche +.
    """
    points = []
    for i, d in enumerate(distances):
        angle = angle_min + i * pas + LIDAR_CAP
        angle = math.atan2(math.sin(angle), math.cos(angle))    # ramené entre -pi et pi
        if abs(angle) <= CHAMP:
            points.append((angle, d))
    points.sort()
    objets, precedent, manque = [], None, False
    for angle, d in points:
        if not (0.10 < d < portee):      # rien vu (inf, nan), ou trop loin
            manque = True
            continue
        if (precedent is None or abs(d - precedent[1]) > SAUT
                or (manque and (angle - precedent[0]) * d > TROU)):
            objets.append([])
        objets[-1].append((angle, d))
        precedent, manque = (angle, d), False
    return [o for o in objets if abs(o[0][0] + o[-1][0]) / 2 <= demi_angle]


def largeur(objet):
    """Largeur d'un objet (m), du premier au dernier point."""
    (a1, d1), (a2, d2) = objet[0], objet[-1]
    return math.hypot(d2 * math.cos(a2) - d1 * math.cos(a1),
                      d2 * math.sin(a2) - d1 * math.sin(a1))


def chevilles(objets):
    """La personne : l'objet étroit le plus proche, et un second à côté s'il y en a un.

    Renvoie (distance, nombre de points, nombre de jambes), ou None si rien.
    """
    # Un point isolé peut être du bruit : il en faut deux.
    etroits = [o for o in objets if len(o) >= 2 and largeur(o) <= LARGEUR_MAX]
    if not etroits:
        return None
    etroits.sort(key=lambda o: min(d for _, d in o))
    premier = etroits[0]
    jambes = [premier] + [o for o in etroits[1:]
                          if largeur([premier[0], o[0]]) <= ENTRE_JAMBES][:1]
    # Le devant de la cheville = son point le plus proche ; la personne = leur moyenne.
    distance = statistics.mean(min(d for _, d in o) for o in jambes)
    return distance, sum(len(o) for o in jambes), len(jambes)


def lire_scans(duree):
    """Tours du LiDAR reçus pendant la durée donnée (s)."""
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    rclpy.init()
    noeud = rclpy.create_node('distance_personne')
    scans = []
    noeud.create_subscription(LaserScan, '/scan', scans.append, qos_profile_sensor_data)
    limite = time.monotonic() + 5.0       # 5 s au plus pour le premier tour
    while not scans and time.monotonic() < limite:
        rclpy.spin_once(noeud, timeout_sec=0.1)
    scans.clear()
    fin = time.monotonic() + duree
    while time.monotonic() < fin:
        rclpy.spin_once(noeud, timeout_sec=0.1)
    noeud.destroy_node()
    rclpy.shutdown()
    return scans


def main():
    options = argparse.ArgumentParser(description='Distance d\'une personne par le LiDAR')
    options.add_argument('--reel', type=float, help='distance au mètre ruban (m)')
    options.add_argument('--duree', type=float, default=10.0, help='durée (s)')
    options.add_argument('--angle', type=float, default=20.0,
                         help='angle regardé de chaque côté (degrés)')
    options.add_argument('--portee', type=float, default=3.0, help='distance maximale (m)')
    o = options.parse_args()

    scans = lire_scans(o.duree)
    if not scans:
        raise SystemExit('Aucun tour de LiDAR reçu : robot en veille ? (commande « reveiller »)')

    vus = []
    for scan in scans:
        trouve = chevilles(objets_devant(scan.ranges, scan.angle_min, scan.angle_increment,
                                         math.radians(o.angle), o.portee))
        if trouve:
            vus.append(trouve)
    print(f'{len(scans)} tours de LiDAR, personne vue dans {100 * len(vus) / len(scans):.0f} %')
    if not vus:
        return
    distances = sorted(v[0] for v in vus)
    mediane = statistics.median(distances)
    print(f'distance : {mediane:.3f} m (de {distances[0]:.3f} à {distances[-1]:.3f})')
    print(f'points sur les chevilles : {statistics.median(v[1] for v in vus):.0f} ; '
          f'deux jambes vues : {100 * sum(v[2] == 2 for v in vus) / len(vus):.0f} %')
    if o.reel:
        ecarts = [abs(d - o.reel) for d in distances]
        print(f'erreur : {100 * (mediane - o.reel):+.1f} cm (médiane), '
              f'{100 * max(ecarts):.1f} cm (pire) ; '
              f'sous 10 cm : {100 * sum(e < 0.10 for e in ecarts) / len(ecarts):.0f} %')


if __name__ == '__main__':
    main()
