"""Tests de freinage.py : ralentir puis s'arrêter devant un mur, sans ROS."""
import math

from argos_mission import freinage
import pytest

# Scan factice : 360 mesures, une par degré, LiDAR tourné d'un demi-tour (comme sur
# le robot : cap 3,14159). Mur à « devant » m devant le robot, rien ailleurs.
CAP = math.pi


def scan(devant=math.inf, derriere=math.inf):
    mesures = []
    for degre in range(360):
        angle = math.radians(degre) + CAP                   # angle sur le robot
        vers_avant = abs(math.atan2(math.sin(angle), math.cos(angle))) < math.radians(10)
        vers_arriere = abs(math.atan2(math.sin(angle - math.pi),
                                      math.cos(angle - math.pi))) < math.radians(10)
        mesures.append(devant if vers_avant else derriere if vers_arriere else math.inf)
    return mesures


def test_distance_depuis_le_bord_du_robot():
    d = freinage.distance_obstacle(scan(devant=1.0), 0.0, math.radians(1), CAP, True)
    assert d == pytest.approx(1.0 - freinage.BORD_AVANT)
    d = freinage.distance_obstacle(scan(derriere=0.5), 0.0, math.radians(1), CAP, False)
    assert d == pytest.approx(0.5 - freinage.BORD_ARRIERE)


def test_rien_dans_le_cone():
    # Mur derrière seulement : en avant, rien ne freine. Mesures 0 et inf ignorées.
    assert freinage.distance_obstacle(scan(derriere=0.3), 0.0, math.radians(1), CAP,
                                      True) is None
    assert freinage.distance_obstacle([0.0, math.inf], 0.0, 0.1, 0.0, True) is None


def test_ralentit_puis_s_arrete():
    assert freinage.limiter(0.5, None) == 0.5
    assert freinage.limiter(0.5, 1.0) == 0.5                   # loin : pleine vitesse
    milieu = (freinage.RALENTIR + freinage.ARRET) / 2
    assert freinage.limiter(0.5, milieu) == pytest.approx(0.25)
    assert freinage.limiter(0.5, freinage.ARRET) == 0.0
    assert freinage.limiter(-0.4, 0.1) == 0.0                  # recul : même règle
