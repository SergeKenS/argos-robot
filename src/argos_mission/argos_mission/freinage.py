"""Freinage LiDAR de la conduite manuelle, comme un capteur à ultrasons.

On prend le mur le plus proche dans le sens de la marche (cône de ±CONE devant,
ou derrière en recul) et on réduit la vitesse d'avance : pleine vitesse au-delà
de RALENTIR, zéro à ARRET (distances depuis le bord du robot). Les rotations sur
place ne sont pas freinées.

Sans import ROS : se teste seul (test/test_freinage.py).
"""
import math

CONE = math.radians(30)   # demi-ouverture du cône regardé
RALENTIR = 0.60           # m : en dessous, le robot ralentit
ARRET = 0.25              # m : à cette distance, il s'arrête
# Distance entre le LiDAR et le bord du robot (contour de nav2_robot.yaml : avant
# à 0,19 m de l'axe des roues, arrière à 0,08 m ; LiDAR à 2,3 cm derrière l'axe).
BORD_AVANT = 0.213        # m
BORD_ARRIERE = 0.057      # m


def distance_obstacle(distances, angle_min, increment, cap_lidar, en_avant):
    """Distance (m) entre le bord du robot et l'obstacle le plus proche du cône.

    distances : mesures du scan (m), angle_min et increment : angles du scan (rad,
    repère du LiDAR), cap_lidar : orientation du LiDAR sur le robot (rad).
    None si rien de valable dans le cône (mesures nulles ou infinies ignorées).
    """
    sens = 0.0 if en_avant else math.pi
    bord = BORD_AVANT if en_avant else BORD_ARRIERE
    plus_proche = None
    for i, r in enumerate(distances):
        if not math.isfinite(r) or r <= 0.0:
            continue
        angle = angle_min + i * increment + cap_lidar - sens   # 0 = sens de la marche
        if abs(math.atan2(math.sin(angle), math.cos(angle))) <= CONE:
            if plus_proche is None or r < plus_proche:
                plus_proche = r
    return None if plus_proche is None else plus_proche - bord


def limiter(avance, distance):
    """Vitesse d'avance permise (m/s) devant un obstacle à « distance » (m, ou None)."""
    if distance is None or distance >= RALENTIR:
        return avance
    part = max(0.0, (distance - ARRET) / (RALENTIR - ARRET))
    return avance * part
