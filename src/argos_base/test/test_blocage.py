"""Tests de la détection de blocage et de patinage, sans ROS ni robot.

Lancer : python3 -m pytest src/argos_base/test/
"""
import math

from argos_base.blocage import ecart_scans, Surveillance

PAS = 0.05                                 # s : boucle de pont_moteurs à 20 Hz
PIECE = [1.0 + 0.5 * math.sin(i / 20) for i in range(360)]   # un scan « de pièce »


def rouler(s, duree, ordre, mesure, debut=0.0, scans=None):
    """Fait tourner la boucle ; scans(heure, pose) donne le scan vu à chaque instant."""
    heure, x, theta = debut, 0.0, 0.0
    for _ in range(round(duree / PAS)):
        heure += PAS
        s.mouvement(heure, PAS, ordre, mesure)
        x += mesure[0] * PAS
        theta += mesure[1] * PAS
        if scans is not None and s.veut_scan(heure, (x, 0.0, theta)):
            s.scan(heure, (x, 0.0, theta), scans(heure, x))
    return heure


def test_roues_qui_obeissent_ne_sont_pas_bloquees():
    s = Surveillance()
    rouler(s, 3.0, (0.2, 0.0), (0.2, 0.0))
    assert not s.bloquees()


def test_ordre_sans_mouvement_des_roues_bloquees_apres_la_fenetre():
    s = Surveillance()
    rouler(s, 1.0, (0.2, 0.0), (0.0, 0.0))
    assert not s.bloquees()                # pas encore 1,5 s d'historique
    rouler(s, 1.0, (0.2, 0.0), (0.0, 0.0), debut=1.0)
    assert s.bloquees()


def test_rotation_sans_mouvement_bloquee():
    s = Surveillance()
    rouler(s, 2.0, (0.0, 0.5), (0.0, 0.0))
    assert s.bloquees()


def test_petit_ordre_sans_mouvement_pas_bloque():
    # Nav2 ajuste à 2 cm/s près du but : trop peu pour accuser les roues.
    s = Surveillance()
    rouler(s, 3.0, (0.02, 0.0), (0.0, 0.0))
    assert not s.bloquees()


def test_encodeurs_qui_avancent_scan_fixe_patinage():
    s = Surveillance()
    rouler(s, 3.0, (0.2, 0.0), (0.2, 0.0), scans=lambda h, x: PIECE)
    assert s.patinent()


def test_pose_avant_patinage_est_celle_du_scan_le_plus_ancien():
    s = Surveillance()
    rouler(s, 3.0, (0.2, 0.0), (0.2, 0.0), scans=lambda h, x: PIECE)
    x, y, theta = s.pose_avant_patinage()
    # Fenêtre de 2 s : le scan comparé date d'environ 1 s, à 0,2 m/s.
    assert 0.1 < x < 0.25 and y == 0.0 and theta == 0.0
    assert Surveillance().pose_avant_patinage() is None


def test_encodeurs_qui_avancent_scan_qui_change_pas_de_patinage():
    s = Surveillance()
    rouler(s, 3.0, (0.2, 0.0), (0.2, 0.0), scans=lambda h, x: [d - x for d in PIECE])
    assert not s.patinent()


def test_aller_retour_n_est_pas_un_patinage():
    # 10 cm en avant puis 10 cm en arrière : le LiDAR revoit la même chose, à raison.
    s = Surveillance()
    vu = lambda h, x: [d - x for d in PIECE]            # noqa: E731
    fin = rouler(s, 1.0, (0.1, 0.0), (0.1, 0.0), scans=vu)
    s.mouvement(fin, PAS, (0.0, 0.0), (0.0, 0.0))
    heure, x = fin, 0.1
    for _ in range(20):                                  # retour en 1 s
        heure += PAS
        x -= 0.1 * PAS
        s.mouvement(heure, PAS, (-0.1, 0.0), (-0.1, 0.0))
        if s.veut_scan(heure, (x, 0.0, 0.0)):
            s.scan(heure, (x, 0.0, 0.0), vu(heure, x))
    assert not s.patinent()


def test_robot_immobile_ne_garde_pas_de_scan():
    s = Surveillance()
    rouler(s, 3.0, (0.0, 0.0), (0.0, 0.0), scans=lambda h, x: PIECE)
    assert len(s.scans) == 1               # le premier seulement
    assert not s.patinent()


def test_oublier_efface_les_preuves():
    s = Surveillance()
    rouler(s, 2.0, (0.2, 0.0), (0.0, 0.0))
    s.oublier()
    assert not s.bloquees()


def test_ecart_scans():
    assert ecart_scans(PIECE, PIECE) == 0.0
    assert abs(ecart_scans(PIECE, [d + 0.1 for d in PIECE]) - 0.1) < 1e-9
    # Nombres de faisceaux différents : appariés par angle.
    assert ecart_scans(PIECE, PIECE[::2]) < 0.02
    # Rien de comparable (tout trop loin ou vide) : on ne juge pas.
    assert ecart_scans([math.inf] * 360, PIECE) == math.inf
    assert ecart_scans([], PIECE) == math.inf
