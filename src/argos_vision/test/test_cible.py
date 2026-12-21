"""Format de /argos/regard/cible et choix de la tâche selon l'état du robot."""
from argos_vision import cible
import pytest


@pytest.mark.parametrize('etat, tache', [('SUIVI', 'suivre'), ('SUIVI marie', 'suivre'),
                                         ('REPOS', None), ('VEILLE', None),
                                         ('APPEL couloir', None), ('', None), (None, None)])
def test_tache_selon_etat(etat, tache):
    assert cible.tache(etat) == tache


def test_aller_retour():
    texte = cible.ecrire(12.3456, cible.SUIT, x=1.23456, y=-2.0, sure=True, personnes=2,
                         distance=None)
    message = cible.lire(texte)
    assert message == {'t': 12.346, 'mode': 'suit', 'x': 1.235, 'y': -2.0, 'sure': True,
                       'personnes': 2}


def test_choix_avec_pistes():
    texte = cible.ecrire(1.0, cible.CHOIX, personnes=2, proposee=7,
                         pistes=[[7, 0.1, 0.2, 0.3, 0.9, 1.5], [8, 0.5, 0.2, 0.7, 0.9, None]])
    message = cible.lire(texte)
    assert message['mode'] == 'choix' and message['proposee'] == 7
    assert message['pistes'][1] == [8, 0.5, 0.2, 0.7, 0.9, None]


def test_flottants_numpy_acceptes():
    np = pytest.importorskip('numpy')
    assert cible.lire(cible.ecrire(np.float64(1.0), cible.CHERCHE, x=np.float64(0.5)))['x'] == 0.5


@pytest.mark.parametrize('mode, champs', [('perdu', {}), (cible.SUIT, {'vitesse': 1.0})])
def test_erreurs_d_ecriture(mode, champs):
    with pytest.raises(ValueError):
        cible.ecrire(0.0, mode, **champs)


@pytest.mark.parametrize('texte', ['', 'pas du json', '[]', '{"t": 1}',
                                   '{"t": "1", "mode": "suit"}', '{"t": 1, "mode": "x"}', None])
def test_messages_invalides(texte):
    assert cible.lire(texte) is None
