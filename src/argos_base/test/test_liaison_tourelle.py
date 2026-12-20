"""Tests de la liaison avec l'ESP32 de la tête, avec une fausse liaison série.

Lancer : python3 -m pytest src/argos_base/test/
"""
import time

from argos_base.liaison_tourelle import LiaisonTourelle, lire_position
from test_carte_yahboom import attendre, FausseLiaison


def test_lire_position():
    assert lire_position('P,41828,115.00,30.00') == (115.0, 30.0)
    assert lire_position('P,1,105.07,39.93\r') == (105.07, 39.93)
    assert lire_position('ets Jun  8 2016 00:22:57') is None     # démarrage de l'ESP32
    assert lire_position('P,12,abc,30') is None                  # ligne abîmée
    assert lire_position('P,12,105') is None


def test_ordres_et_position_annoncee():
    liaison = FausseLiaison()
    tete = LiaisonTourelle('inutile', liaison=liaison, demarrage=0)
    assert tete.derniere_position() is None
    tete.viser(115, 30.25)
    assert liaison.ecrit == ['115.00,30.25\n']
    # Lignes de démarrage puis positions, découpées n'importe où
    liaison.recevoir('rst:0x1 (POWERON)\nP,10,106.0,')
    liaison.recevoir('30.0\nP,30,110.5,31.5\n')
    assert attendre(lambda: tete.derniere_position() == (110.5, 31.5))
    tete.fermer()
    assert liaison.ferme


class LiaisonQuiAttend(FausseLiaison):
    """Comme le vrai port série : read(n) attend n octets, ou la fin du délai (0,5 s)."""

    def read(self, taille):
        fin = time.monotonic() + 0.5
        while self.in_waiting < taille and time.monotonic() < fin:
            time.sleep(0.002)
        return super().read(taille)


def test_position_connue_sans_attendre():
    """Une seule ligne reçue : la position est connue tout de suite, pas 0,5 s après."""
    liaison = LiaisonQuiAttend()
    tete = LiaisonTourelle('inutile', liaison=liaison, demarrage=0)
    liaison.recevoir('P,10,106.00,30.00\n')
    debut = time.monotonic()
    assert attendre(lambda: tete.derniere_position() == (106.0, 30.0))
    assert time.monotonic() - debut < 0.2
    tete.fermer()
