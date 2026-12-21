"""Ce que la caméra simulée voit : champ, portée, murs."""
import math
import os

from argos_simulation import vue

CARTE = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'maps', 'maison_sim.yaml')


def test_champ_et_portee():
    plan = vue.Plan(CARTE)
    robot = (3.5, 0.0, math.pi)                     # départ, tourné vers -x
    assert vue.visible(plan, robot, (2.0, 0.0))     # devant, 1,5 m
    assert not vue.visible(plan, robot, (5.0, 0.0))  # derrière
    assert not vue.visible(plan, robot, (-2.0, 0.0))  # 5,5 m : trop loin


def test_le_bloc_central_cache_la_personne():
    plan = vue.Plan(CARTE)
    # Robot au nord du bloc central, personne au sud : le bloc est entre eux.
    assert not vue.visible(plan, (-0.3, 0.2, -math.pi / 2), (-0.3, -3.8))
    # Dans le couloir ouest, sans obstacle entre eux.
    assert vue.visible(plan, (-1.7, 0.0, -math.pi / 2), (-1.7, -2.5))


def test_angle_vu():
    assert vue.angle_vu((0, 0, 0), (1, 1)) == __import__('pytest').approx(math.pi / 4)
    assert vue.angle_vu((0, 0, math.pi), (-1, 0)) == __import__('pytest').approx(0, abs=1e-9)
