"""Tests du protocole des commandes (protocole.py), sans ROS.

Lancer : python3 -m pytest src/argos_mission/test/test_protocole.py
"""
import json

import pytest

from argos_mission import protocole


def test_commande_a_l_ancienne():
    assert protocole.lire_commande('appel alpha') == (None, 'appel alpha')


def test_commande_avec_identifiant():
    texte = json.dumps({'id': 'p1-3', 'texte': 'appel alpha'})
    assert protocole.lire_commande(texte) == ('p1-3', 'appel alpha')


@pytest.mark.parametrize('texte', [
    '{pas du json',
    '{"texte": "appel alpha"}',
    '{"id": "", "texte": "appel alpha"}',
    '{"id": 3, "texte": "appel alpha"}',
    '{"id": "c1"}',
])
def test_commande_illisible(texte):
    with pytest.raises(ValueError):
        protocole.lire_commande(texte)


def test_statut_final():
    assert protocole.statut_final([]) == 'ok'
    assert protocole.statut_final(['info']) == 'ok'
    assert protocole.statut_final(['avertissement']) == 'refus'
    assert protocole.statut_final(['avertissement', 'info']) == 'ok'   # réussi, avec réserve
    assert protocole.statut_final(['avertissement', 'erreur']) == 'erreur'


def test_reponse_json():
    assert json.loads(protocole.reponse('c1', 'recu')) == {'id': 'c1', 'statut': 'recu',
                                                           'texte': ''}
    assert json.loads(protocole.reponse('c1', 'ok', 'é', 'VEILLE')) == {
        'id': 'c1', 'statut': 'ok', 'texte': 'é', 'etat': 'VEILLE'}


def test_peremption():
    assert not protocole.perimee('appel alpha', 5)
    assert protocole.perimee('appel alpha', protocole.PEREMPTION + 1)
    assert not protocole.perimee('actualiser', 1000)
    assert not protocole.perimee('Veille', 1000)
    assert not protocole.perimee('', 1000)
