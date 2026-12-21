"""Analyse d'une image (analyse.py) avec un faux détecteur et une fausse empreinte."""
import math

from argos_vision import cible, visee
from argos_vision.analyse import Analyse, Capteurs, FRAICHEUR, octets
from argos_vision.geometrie import CAMERA_X, CAMERA_Y, DECALAGE, FOCALE, LIDAR_X
import cv2
import numpy as np
import pytest

IMAGE = octets(cv2.imencode('.jpg', np.zeros((720, 1280, 3), np.uint8))[1].tobytes())
SCAN = (0.0, np.linspace(-math.pi, math.pi, 720, endpoint=False), np.full(720, 2.0))


class FauxDetecteur:
    """Renvoie les personnes prévues par le test : (x, y, largeur, hauteur, confiance)."""

    def __init__(self):
        self.personnes = []

    def chercher(self, jpeg):
        return self.personnes


class FausseEmpreinte:
    """Toujours la même empreinte : une seule personne dans ces essais."""

    def calculer(self, image, cadre):
        assert image.shape == (720, 1280, 3)
        e = np.ones(512)
        return e / np.linalg.norm(e)


def analyser(personnes, n=1, t0=0.0, auto=True, analyse=None):
    """n images ; auto : la plus proche est désignée seule (essais sans page)."""
    if analyse is None:
        analyse = Analyse(FauxDetecteur(), FausseEmpreinte(), 10.0, auto=auto)
    messages = []
    for i in range(n):
        analyse.detecteur.personnes = personnes
        messages.append(cible.lire(analyse.traiter(t0 + i / 10, IMAGE, (0.0, 0.0, 0.0),
                                                   np.array([0.0, 20.0]), SCAN, 0.0)))
    return analyse, messages


def test_personne_choix_sans_position():
    _, (message,) = analyser([])
    assert message['mode'] == cible.CHOIX and message['personnes'] == 0
    assert message['pistes'] == [] and 'x' not in message and 'proposee' not in message


GAUCHE, DROITE = (200, 100, 120, 500, 0.9), (900, 100, 120, 500, 0.9)


def test_choix_montre_les_personnes_et_attend():
    analyse, messages = analyser([GAUCHE, DROITE], n=5, auto=False)
    m = messages[-1]
    assert all(x['mode'] == cible.CHOIX for x in messages)       # personne ne roule
    assert len(m['pistes']) == 2 and m['proposee'] in [p[0] for p in m['pistes']]
    numero, x1, y1, x2, y2, d = m['pistes'][0]
    assert (x1, y1, x2, y2) == pytest.approx((200 / 1280, 100 / 720, 320 / 1280, 600 / 720),
                                             abs=0.001)
    assert d == pytest.approx(2.0 + LIDAR_X - CAMERA_X, abs=0.02)
    # Mêmes numéros d'une image à l'autre : la page peut les toucher.
    assert [p[0] for p in messages[0]['pistes']] == [p[0] for p in m['pistes']]
    # Tête droit devant, levée : la caméra voit les personnes en entier, pas leurs pieds.
    gauche, haut = analyse.viser(0.5, (0.0, 0.0, 0.0), (0.0, 0.0))
    assert abs(gauche) < 2 and 20 <= haut <= 26


def test_choix_la_tete_se_leve_vers_le_haut_du_corps():
    # Adulte : haut du cadre au-dessus du centre de l'image ; enfant : bien en dessous.
    adulte, _ = analyser([(580, 100, 120, 500, 0.9)], n=2, auto=False)
    enfant, _ = analyser([(580, 450, 120, 250, 0.9)], n=2, auto=False)
    _, haut_adulte = adulte.viser(0.5, (0.0, 0.0, 0.0), (0.0, 0.0))
    _, haut_enfant = enfant.viser(0.5, (0.0, 0.0, 0.0), (0.0, 0.0))
    assert haut_enfant < haut_adulte - 10                   # la tête s'adapte
    # Cadre coupé en haut (personne trop grande pour l'image) : sommet supposé, elle monte.
    coupe, _ = analyser([(580, 0, 120, 700, 0.9)], n=2, auto=False)
    assert coupe.viser(0.5, (0.0, 0.0, 0.0), (0.0, 0.0))[1] >= haut_adulte


def test_designer_par_numero_puis_changer():
    analyse, messages = analyser([GAUCHE, DROITE], n=3, auto=False)
    droite = messages[-1]['pistes'][1][0]
    analyse.designer(droite, 0.3)
    _, suite = analyser([GAUCHE, DROITE], n=5, t0=0.3, analyse=analyse)
    assert all(x['mode'] == cible.SUIT for x in suite)
    assert suite[-1]['ecart'] < -5                  # celle de droite, pas la plus proche
    analyse.designer(cible.RECOMMENCER, 0.8)
    _, (m,) = analyser([GAUCHE, DROITE], t0=0.8, analyse=analyse)
    assert m['mode'] == cible.CHOIX and 'x' not in m
    # De nouveau le choix : tête droit devant, levée vers la personne proposée.
    assert analyse.viser(0.9, (0.0, 0.0, 0.0), (0.0, 0.0)) == visee.regard_de_choix(
        analyse.levee_choix)
    assert analyse.levee_choix is not None


def test_personne_demandee_absente_puis_oubliee():
    analyse, _ = analyser([GAUCHE], n=2, auto=False)
    analyse.designer(9999, 0.2)
    _, messages = analyser([GAUCHE], n=3, t0=0.2, analyse=analyse)
    assert all(x['mode'] == cible.CHOIX for x in messages)
    assert analyse.demande is not None              # attendue un moment
    analyser([GAUCHE], t0=2.5, analyse=analyse)
    assert analyse.demande is None


def test_ressemblances_publiees_apres_apprentissage():
    # Pour les mesures : ressemblance à l'album de la bonne ; seule, l'album des autres est vide.
    _, messages = analyser([(580, 100, 120, 500, 0.9)], n=25)
    m = messages[-1]
    assert isinstance(m['bonne'], float) and 'autre' not in m


def test_la_plus_proche_est_suivie_au_centre():
    # Une personne au milieu de l'image ; le mur du faux LiDAR est à 2 m tout autour.
    analyse, messages = analyser([(580, 100, 120, 500, 0.9)], n=5)
    m = messages[-1]
    assert m['mode'] == cible.SUIT and m['sure'] and m['personnes'] == 1
    assert isinstance(m['preuve'], float)           # pour les mesures (mesurer_suivi.py)
    # Mur à 2 m du LiDAR ; la distance se compte depuis la caméra, 8 cm plus en arrière.
    assert m['distance'] == pytest.approx(2.0 + LIDAR_X - CAMERA_X, abs=0.02)
    # Cadre au centre de l'image : la caméra regarde DECALAGE à gauche, depuis CAMERA_Y.
    assert m['x'] == pytest.approx(2.0 + LIDAR_X, abs=0.01)
    assert m['y'] == pytest.approx(CAMERA_Y + m['distance'] * math.tan(DECALAGE), abs=0.01)
    assert abs(m['ecart']) < math.degrees(60 / FOCALE)
    gauche, haut = analyse.viser(0.5, (0.0, 0.0, 0.0), (0.0, 0.0))
    assert abs(gauche) < 3 and 5 <= haut <= 45


def test_perdue_puis_cherchee_position_gardee():
    analyse, _ = analyser([(580, 100, 120, 500, 0.9)], n=5)
    message = cible.lire(analyse.traiter(1.0, IMAGE, (0.0, 0.0, 0.0), np.array([0.0, 20.0]),
                                         SCAN, 0.0))
    assert message['mode'] == cible.CHERCHE and message['age'] == pytest.approx(0.6)
    assert 'x' in message and 'sure' not in message


def capteurs_pleins(t):
    c = Capteurs()
    c.ajouter_tete(t, 10.0, 20.0)
    c.ajouter_roues(t, 1.0, 2.0, 0.5, 0.2, 0.0)
    c.ajouter_scan(t, *SCAN[1:])
    return c


def test_capteurs_a_l_heure_de_l_image():
    assert Capteurs().a_l_heure(0.0) is None
    robot, tete, _, vitesse = capteurs_pleins(10.0).a_l_heure(10.05)
    assert robot == pytest.approx((1.0, 2.0, 0.5)) and list(tete) == [10.0, 20.0]
    assert vitesse == 0.0


@pytest.mark.parametrize('muet', ['roues', 'scan', 'tete'])
def test_capteur_muet_pas_d_analyse(muet):
    t = 10.0
    c = capteurs_pleins(t)
    plus_tard = t + FRAICHEUR[muet] + 0.1
    for nom in {'roues', 'scan', 'tete'} - {muet}:      # les autres parlent encore
        {'roues': lambda: c.ajouter_roues(plus_tard, 1.0, 2.0, 0.5, 0.2, 0.0),
         'scan': lambda: c.ajouter_scan(plus_tard, *SCAN[1:]),
         'tete': lambda: c.ajouter_tete(plus_tard, 10.0, 20.0)}[nom]()
    assert c.a_l_heure(plus_tard) is None


def test_cap_continu_et_robot_prolonge():
    c = Capteurs()
    c.ajouter_roues(0.0, 0.0, 0.0, math.radians(179), 0.5, 0.0)
    c.ajouter_roues(0.1, 0.0, 0.0, math.radians(-179), 0.5, 0.0)
    (x, y, cap), vitesses = c.maintenant(0.3)
    assert math.degrees(cap) == pytest.approx(181)
    assert x == pytest.approx(0.1 * math.cos(math.radians(181)), abs=1e-6)
    assert vitesses == (0.5, 0.0) and c.maintenant(1.0) is None
