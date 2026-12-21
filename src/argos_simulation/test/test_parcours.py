"""Parcours de la personne simulée : réalisables dans la maison, horaire juste."""
import math
import os

import pytest

from argos_simulation import parcours, vue

CARTE = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'maps', 'maison_sim.yaml')
MARGE = 0.35            # m : la personne passe à cette distance au moins de tout obstacle


@pytest.fixture(scope='module')
def plan():
    return vue.Plan(CARTE)


def libre_autour(plan, x, y, rayon):
    """Vrai si aucune case occupée à moins de « rayon » de (x, y)."""
    pas = plan.resolution
    n = int(rayon / pas) + 1
    return not any(plan.case_occupee(x + i * pas, y + j * pas)
                   for i in range(-n, n + 1) for j in range(-n, n + 1)
                   if math.hypot(i * pas, j * pas) <= rayon)


@pytest.mark.parametrize('nom', sorted(parcours.PARCOURS))
def test_parcours_loin_des_obstacles(plan, nom):
    _, etapes = parcours.PARCOURS[nom]
    points = [p for p, _ in etapes]
    for a, b in zip(points, points[1:]):
        n = max(1, int(math.dist(a, b) / 0.1))
        for i in range(n + 1):
            x, y = a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n
            assert libre_autour(plan, x, y, MARGE), f'{nom} : obstacle près de ({x:.1f}, {y:.1f})'


def test_depart_du_robot_libre(plan):
    x, y, _ = parcours.DEPART_ROBOT
    assert libre_autour(plan, x, y, 0.3)


def test_la_personne_part_devant_le_robot_a_1_5_m():
    x, y, cap = parcours.DEPART_ROBOT
    for nom in parcours.PARCOURS:
        depart = parcours.marche(nom).etat(0.0)
        assert math.dist((x, y), depart[:2]) == pytest.approx(1.5)
        assert abs(vue.angle_vu((x, y, cap), depart[:2])) < 0.01


def test_horaire_de_la_marche():
    m = parcours.Marche(0.5, [((0, 0), 2.0), ((1, 0), 1.0), ((1, 1), 3.0)])
    assert m.etat(1.0)[:4] == (0, 0, 0.0, 0.0)             # attend au départ
    x, y, vx, vy, cap = m.etat(3.0)                         # à mi-chemin du 1er tronçon
    assert (x, y, vx, vy) == pytest.approx((0.5, 0, 0.5, 0))
    assert cap == pytest.approx(0.0)
    assert m.etat(4.5)[:4] == pytest.approx((1, 0, 0, 0))   # pause à (1, 0)
    assert m.etat(6.0)[:2] == pytest.approx((1, 0.5))
    assert m.fin == pytest.approx(10.0)
    assert m.etat(99)[:4] == (1, 1, 0.0, 0.0)
