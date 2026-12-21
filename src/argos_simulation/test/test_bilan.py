"""Bilan d'un essai : distances, contacts, pertes."""
import pytest

from argos_simulation import bilan


def mesure(t, d, vue=True, etat='SUIVI', mur=1.0):
    return {'t': t, 'rx': 0.0, 'ry': 0.0, 'rcap': 0.0, 'px': d, 'py': 0.0, 'vue': vue,
            'etat': etat, 'v': 0.3, 'w': 0.0, 'mur': mur}


def test_bilan_simple():
    m = [mesure(0.0, 1.5, etat='SUIVI choix')]
    m += [mesure(0.1 * i, 1.5) for i in range(1, 50)]
    m += [mesure(5.0 + 0.1 * i, 0.3) for i in range(5)]           # un contact
    m += [mesure(5.5 + 0.1 * i, 1.5, vue=False) for i in range(20)]  # 2 s sans la voir
    m += [mesure(7.5 + 0.1 * i, 1.5) for i in range(10)]
    r = bilan.bilan(m, ['Suivi : trop près, je recule.', 'autre'])
    assert r['contact'] == 1
    assert r['distance_min'] == pytest.approx(0.3)
    assert r['pertes'] == [(5.5, 2.0)]
    assert r['reussite']
    assert r['messages'] == ['Suivi : trop près, je recule.']


def test_perte_jamais_rattrapee():
    m = [mesure(0.1 * i, 1.5) for i in range(10)]
    m += [mesure(1.0 + 0.1 * i, 3.0, vue=False) for i in range(30)]
    r = bilan.bilan(m)
    assert r['pertes'] == [(1.0, None)]
    assert not r['reussite']


def test_sans_suivi():
    assert 'erreur' in bilan.bilan([mesure(0.0, 1.5, etat='REPOS')])
