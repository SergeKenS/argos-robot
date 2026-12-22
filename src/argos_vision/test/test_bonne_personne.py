"""Garder la bonne personne (bonne_personne.py), avec des empreintes inventées."""
from argos_vision.analyse import REGLAGES_OSNET
from argos_vision.bonne_personne import BonnePersonne, recouvrement
import numpy as np

HASARD = np.random.default_rng(1)
ALLURE = {nom: HASARD.normal(size=512) for nom in ('marie', 'paul')}


def empreinte(nom):
    """Même personne : empreintes proches, mais jamais identiques (pose, lumière)."""
    e = ALLURE[nom] + 0.25 * HASARD.normal(size=512)
    return e / np.linalg.norm(e)


def cadre(x):
    return (x, 100, x + 120, 500)


def test_recouvrement():
    assert recouvrement(cadre(0), cadre(0)) == 1.0
    assert recouvrement(cadre(0), cadre(500)) == 0.0


def suivre(scene, duree, debut=0.0):
    """scene(t) → liste de (nom, x) ; renvoie le nom choisi à chaque image."""
    choix = []
    for i in range(int(duree * 10)):
        t = debut + i / 10
        vus = scene(t)
        n = BONNE.choisir(t, [(cadre(x), empreinte(nom), 2.0) for nom, x in vus],
                          0 if t == 0.0 else None)
        choix.append(None if n is None else vus[n][0])
    return choix


def test_garde_marie_quand_paul_prend_sa_place():
    global BONNE
    BONNE = BonnePersonne(*REGLAGES_OSNET)
    # 4 s côte à côte : marie désignée à gauche ; paul (à droite) appris comme « autre ».
    choix = suivre(lambda t: [('marie', 200), ('paul', 900)], 4.0)
    assert set(choix) == {'marie'}
    # Les deux sortent de l'image 1 s, puis reviennent à places échangées.
    suivre(lambda t: [], 1.0, debut=4.0)
    choix = suivre(lambda t: [('paul', 200), ('marie', 900)], 2.0, debut=5.0)
    assert choix[-1] == 'marie' and 'paul' not in choix
    # Paul seul : personne n'est suivi, plutôt que le mauvais.
    choix = suivre(lambda t: [('paul', 500)], 2.0, debut=7.0)
    assert set(choix) == {None}


def test_veto_lache_tout_de_suite_si_une_autre_prend_le_cadre():
    global BONNE
    BONNE = BonnePersonne(*REGLAGES_OSNET)
    suivre(lambda t: [('marie', 200), ('paul', 900)], 4.0)
    # Paul se glisse à la place de marie, dans le même cadre : dès la première image,
    # elle ressemble plus aux autres qu'à marie ; sans veto, la moyenne la garderait.
    choix = suivre(lambda t: [('paul', 200)], 0.2, debut=4.0)
    assert choix[0] is None
