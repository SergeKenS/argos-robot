"""Tests de localisation.py : une pièce carrée et des scans calculés à la main."""
import math

from argos_mission.localisation import accord, Murs, pose_actuelle

# Pièce de 4 m x 4 m (cases de 5 cm), murs sur le bord, origine en (0, 0).
TAILLE, RES = 80, 0.05
DONNEES = [100 if c in (0, TAILLE - 1) or li in (0, TAILLE - 1) else 0
           for li in range(TAILLE) for c in range(TAILLE)]
MURS = Murs(TAILLE, TAILLE, RES, 0.0, 0.0, DONNEES)
N = 360
PAS = 2 * math.pi / N


def scan_depuis(x, y, cap):
    """Distances vues par un LiDAR en (x, y), tourné de cap, jusqu'aux murs (bord intérieur)."""
    distances = []
    bord_min, bord_max = RES, (TAILLE - 1) * RES
    for i in range(N):
        a = cap + i * PAS
        dx, dy = math.cos(a), math.sin(a)
        candidats = []
        if dx > 1e-9:
            candidats.append((bord_max - x) / dx)
        if dx < -1e-9:
            candidats.append((bord_min - x) / dx)
        if dy > 1e-9:
            candidats.append((bord_max - y) / dy)
        if dy < -1e-9:
            candidats.append((bord_min - y) / dy)
        distances.append(min(candidats))
    return distances


def test_bien_place_presque_tout_sur_les_murs():
    scan = scan_depuis(1.0, 1.5, 0.3)
    assert accord(MURS, (1.0, 1.5, 0.3), (0, 0, 0), scan, 0.0, PAS) > 0.95


def test_mal_place_peu_de_points_sur_les_murs():
    scan = scan_depuis(1.0, 1.5, 0.3)
    assert accord(MURS, (2.6, 2.4, 1.4), (0, 0, 0), scan, 0.0, PAS) < 0.5


def test_lidar_monte_a_l_envers_sur_le_robot():
    # LiDAR tourné d'un demi-tour et 2,3 cm en arrière (comme sur ARGOS) : le robot en
    # (1, 1.5) cap 0.3 voit depuis le LiDAR ; l'accord doit rester bon.
    cap = 0.3
    lx = -0.023
    px, py = 1.0 + lx * math.cos(cap), 1.5 + lx * math.sin(cap)
    scan = scan_depuis(px, py, cap + math.pi)
    assert accord(MURS, (1.0, 1.5, cap), (lx, 0, math.pi), scan, 0.0, PAS) > 0.95


def test_trop_peu_de_points_on_ne_juge_pas():
    assert accord(MURS, (1, 1, 0), (0, 0, 0), [math.inf] * N, 0.0, PAS) is None


def test_pose_actuelle_ajoute_le_chemin_fait_depuis_amcl():
    # AMCL : robot en (2, 1) cap 90° ; l'odométrie a avancé de 0,5 m depuis (dans son repère).
    x, y, cap = pose_actuelle((2.0, 1.0, math.pi / 2), (10.0, 0.0, 0.0), (10.5, 0.0, 0.0))
    assert abs(x - 2.0) < 1e-9 and abs(y - 1.5) < 1e-9 and abs(cap - math.pi / 2) < 1e-9
