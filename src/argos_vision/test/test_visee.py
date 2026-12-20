"""Visée de la tête (visee.py) : position prédite, angle demandé, recherche."""
import math

from argos_vision import visee
from argos_vision.geometrie import DECALAGE
from argos_vision.visee import Cible, Historique, place_camera, Visee
import numpy as np
import pytest


def test_historique_interpole_et_borne():
    h = Historique()
    h.ajouter(0.0, [0.0])
    h.ajouter(1.0, [10.0])
    h.ajouter(0.5, [99.0])                  # plus vieux que le dernier : ignoré
    assert h.a(0.25)[0] == pytest.approx(2.5)
    assert h.a(-1.0)[0] == 0.0 and h.a(5.0)[0] == 10.0


def test_cible_trouve_la_vitesse_d_une_personne_qui_marche():
    c = Cible()
    camera = np.zeros(2)
    for i in range(30):                     # 3 s à 10 images/s, 1 m/s vers la gauche
        t = i / 10
        x, y = 2.0, 1.0 * t
        c.mesurer(t, camera, math.atan2(y, x), math.hypot(x, y))
    assert c.etat[:2] == pytest.approx([2.0, 2.9], abs=0.1)
    assert c.etat[2:] == pytest.approx([0.0, 1.0], abs=0.15)


def regarder(v, x, y, t=0.0, robot=(0.0, 0.0, 0.0)):
    """La personne vue en (x, y) au sol, tête de face."""
    camera = place_camera(robot)
    direction = math.atan2(y - camera[1], x - camera[0]) - robot[2]
    v.voir(t, robot, 0.0, direction, math.hypot(x - camera[0], y - camera[1]))


def test_rien_vu_rien_vise():
    assert Visee().viser(0.0, (0.0, 0.0, 0.0), (0.0, 0.0)) is None


def test_vise_la_personne_et_compense_le_corps():
    v = Visee()
    regarder(v, 2.0, 0.7)                                   # à 19° sur la gauche
    gauche, _ = v.viser(0.0, (0.0, 0.0, 0.0), (0.0, 0.0))
    assert 15 < gauche < visee.BUTEE
    # Corps tourné de 20° à gauche : la tête revient d'autant, à la position de la caméra
    # près (10 cm derrière l'axe des roues, elle se déplace quand le corps tourne).
    robot = (0.0, 0.0, math.radians(20))
    dx, dy = np.array([2.0, 0.7]) - place_camera(robot)
    attendu = math.degrees(math.atan2(dy, dx) - robot[2] - DECALAGE) * visee.SERVO_PAR_DEGRE
    assert v.viser(0.0, robot, (0.0, 0.0))[0] == pytest.approx(attendu, abs=0.01)


def test_angle_borne_aux_butees():
    v = Visee()
    regarder(v, -1.0, 0.1)                                  # derrière le robot
    assert abs(v.viser(0.0, (0.0, 0.0, 0.0), (0.0, 0.0))[0]) == visee.BUTEE


def test_cherche_apres_la_patience_puis_s_arrete():
    v = Visee()
    regarder(v, 2.0, 0.0)
    fixe = v.viser(0.0, (0.0, 0.0, 0.0), (0.0, 0.0))[0]
    angles = [v.viser(t, (0.0, 0.0, 0.0), (0.0, 0.0))[0]
              for t in np.arange(visee.PATIENCE + 0.1, visee.RECHERCHE, 0.1)]
    assert max(abs(a - fixe) for a in angles) > 10          # la tête balaie
    assert v.viser(visee.RECHERCHE + 1, (0.0, 0.0, 0.0), (0.0, 0.0))[0] == pytest.approx(fixe)
