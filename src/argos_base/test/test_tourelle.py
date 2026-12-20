"""Tests du nœud tourelle (tourelle.py) : le vrai code, avec un faux ROS et un faux ESP32.

Ce que ces tests ne voient pas : le vrai port série et les vrais servos (recette
du robot, outils/recette_robot.py).
Lancer : python3 -m pytest src/argos_base/test/test_tourelle.py
"""
import importlib
import sys
import threading
import time
import types

import pytest
import serial

from test_carte_yahboom import attendre


class Horloge:
    """Fausse heure (time.monotonic), avancée par le test."""

    def __init__(self):
        """Départ à 1000 s."""
        self.maintenant = 1000.0

    def monotonic(self):
        return self.maintenant

    def avancer(self, secondes):
        self.maintenant += secondes


class FauxESP32:
    """Port série de l'ESP32 qui répond comme le croquis suivi_fluide.ino.

    « bas,haut » : annonce aussitôt sa position (« P,... ») ; toute ligne
    « lettre,valeur » : répond « Réglages : ... ». muet : ne répond plus rien.
    bloque : l'écriture ne passe plus (ESP32 qui ne lit plus).
    """

    def __init__(self):
        """ESP32 bavard, rien écrit au départ."""
        self.ecrit = []
        self.a_lire = b''
        self.verrou = threading.Lock()
        self.muet = False
        self.bloque = False

    def write(self, donnees):
        if self.bloque:
            raise serial.SerialTimeoutException('Write timeout')
        ligne = donnees.decode().strip()
        self.ecrit.append(ligne)
        if self.muet:
            return
        morceaux = ligne.split(',')
        if morceaux[0][0].isalpha():
            reponse = 'Réglages : V 300, A 2000, G 15.0, J 2.40 2.10\n'
        else:
            reponse = f'P,0,{float(morceaux[0]):.2f},{float(morceaux[1]):.2f}\n'
        with self.verrou:
            self.a_lire += reponse.encode()

    @property
    def in_waiting(self):
        return len(self.a_lire)

    def read(self, taille):
        time.sleep(0.002)
        with self.verrou:
            morceau, self.a_lire = self.a_lire[:taille], self.a_lire[taille:]
        return morceau

    def close(self):
        pass

    def ordres(self):
        """Ordres de position envoyés (sans les sondes)."""
        return [ligne for ligne in self.ecrit if not ligne[0].isalpha()]


class Editeur:
    def __init__(self):
        """Aucun message publié."""
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class FauxNoeud:
    """Remplace rclpy.node.Node : note éditeurs, abonnements et minuteries."""

    def __init__(self, nom):
        """Nœud vide."""
        self.editeurs, self.abonnements, self.minuteries = {}, {}, []

    def declare_parameter(self, _nom, defaut):
        return types.SimpleNamespace(value=defaut)

    def create_publisher(self, _type, nom, _qos):
        self.editeurs[nom] = Editeur()
        return self.editeurs[nom]

    def create_subscription(self, _type, nom, fonction, _qos):
        self.abonnements[nom] = fonction

    def create_timer(self, periode, fonction):
        minuterie = types.SimpleNamespace(timer_period_ns=int(periode * 1e9), fonction=fonction)
        self.minuteries.append(minuterie)
        return minuterie

    def destroy_timer(self, minuterie):
        self.minuteries.remove(minuterie)

    def get_logger(self):
        muet = types.SimpleNamespace()
        muet.info = muet.warn = muet.error = lambda texte: None
        return muet


def message(**champs):
    return types.SimpleNamespace(**champs)


@pytest.fixture
def tete(monkeypatch):
    """Un nœud tourelle réel, branché sur un faux ROS et un faux ESP32."""
    faux = {
        'rclpy': types.ModuleType('rclpy'),
        'rclpy.node': types.SimpleNamespace(Node=FauxNoeud),
        'rclpy.executors': types.SimpleNamespace(ExternalShutdownException=Exception),
        'rclpy.qos': types.SimpleNamespace(
            DurabilityPolicy=types.SimpleNamespace(TRANSIENT_LOCAL=1),
            ReliabilityPolicy=types.SimpleNamespace(RELIABLE=1),
            QoSProfile=lambda **_: None),
        'geometry_msgs': types.ModuleType('geometry_msgs'),
        'geometry_msgs.msg': types.SimpleNamespace(Vector3=message),
        'std_msgs': types.ModuleType('std_msgs'),
        'std_msgs.msg': types.SimpleNamespace(String=message),
    }
    for nom, module in faux.items():
        monkeypatch.setitem(sys.modules, nom, module)
    monkeypatch.delitem(sys.modules, 'argos_base.tourelle', raising=False)
    module = importlib.import_module('argos_base.tourelle')
    from argos_base import liaison_tourelle

    horloge = Horloge()
    for m in (module, liaison_tourelle):
        monkeypatch.setattr(m, 'time', types.SimpleNamespace(monotonic=horloge.monotonic,
                                                             sleep=lambda _: None))
    esp32 = FauxESP32()
    monkeypatch.setattr(module, 'trouver_port', lambda: '/dev/faux')
    monkeypatch.setattr(module, 'LiaisonTourelle', lambda port: liaison_tourelle.LiaisonTourelle(
        port, liaison=esp32, demarrage=0))
    noeud = module.Tourelle()
    noeud.horloge, noeud.esp32 = horloge, esp32
    yield noeud
    noeud.liaison.fermer()
    sys.modules.pop('argos_base.tourelle', None)


def tour(tete, secondes):
    """Avance l'heure, puis un tour de la boucle du nœud."""
    tete.horloge.avancer(secondes)
    tete.boucle()


def etats(tete):
    return [m.data for m in tete.editeurs['/argos/tete/etat'].messages]


def test_tete_centree_au_demarrage(tete):
    assert tete.esp32.ordres() == ['105.00,30.00']


def test_vitesse_integree_puis_arret_sans_ordre(tete):
    tete.abonnements['/argos/tete/vitesse'](message(x=60.0, y=0.0))
    tour(tete, 0.05)
    tour(tete, 0.05)                                   # 2 × 0,05 s à 60 °/s : 6° à gauche
    assert tete.cible == pytest.approx([6.0, 0.0])
    assert tete.esp32.ordres()[-1] == '111.00,30.00'
    tour(tete, 0.5)                                    # plus d'ordre depuis 0,3 s : arrêt
    assert tete.cible == pytest.approx([6.0, 0.0])


def test_viser_borne_et_recentrer(tete):
    tete.abonnements['/argos/tete/viser'](message(x=100.0, y=-80.0))
    tour(tete, 0.05)
    assert tete.esp32.ordres()[-1] == '150.00,0.00'   # ± 45°, servo du haut : pas sous 0°
    tete.abonnements['/argos/tete/viser'](message(x=0.0, y=0.0))
    tour(tete, 0.05)
    assert tete.esp32.ordres()[-1] == '105.00,30.00'


def test_angles_annonces_par_l_esp32(tete):
    tete.abonnements['/argos/tete/viser'](message(x=10.0, y=5.0))
    tour(tete, 0.05)
    assert attendre(lambda: tete.liaison.derniere_position() == (115.0, 35.0))
    tour(tete, 0.05)
    dernier = tete.editeurs['/argos/tete/angles'].messages[-1]
    assert (dernier.x, dernier.y) == (10.0, 5.0)


def test_esp32_muet_n_annonce_pas_la_cible(tete):
    # ESP32 qui n'a jamais annoncé de position et ne répond pas : l'angle demandé
    # ne doit pas être publié comme s'il était atteint.
    assert attendre(lambda: tete.liaison.derniere_ligne() is not None)
    tete.esp32.muet = True
    with tete.liaison.verrou:
        tete.liaison.position = None
    tete.liaison.heure_ligne = None
    for _ in range(7):
        tour(tete, 1.0)
    assert etats(tete)[-1] == 'muette'
    angles = tete.editeurs['/argos/tete/angles'].messages
    avant = len(angles)
    tete.abonnements['/argos/tete/viser'](message(x=15.0, y=0.0))
    for _ in range(3):
        tour(tete, 1.0)
    assert all(m.x != 15.0 for m in angles[avant:])


def test_esp32_sonde_au_repos_puis_ok(tete):
    assert attendre(lambda: tete.liaison.derniere_ligne() is not None)   # réponse au centrage
    tour(tete, 3.0)                                    # 3 s de silence : sonde envoyée
    assert tete.esp32.ecrit[-1] == 'Q,0'
    assert attendre(lambda: tete.liaison.derniere_ligne() == tete.horloge.maintenant)
    tour(tete, 0.1)
    assert etats(tete)[-1] == 'ok'
    assert tete.esp32.ordres() == ['105.00,30.00']    # la sonde ne bouge pas la tête


def test_esp32_muet_signale(tete):
    assert attendre(lambda: tete.liaison.derniere_ligne() is not None)   # réponse au centrage lue
    tete.esp32.muet = True
    tete.liaison.heure_ligne = None
    for _ in range(7):
        tour(tete, 1.0)
    assert etats(tete) == ['muette']
    assert 'Q,0' in tete.esp32.ecrit                   # il a bien été sondé


def test_esp32_qui_revient(tete):
    assert attendre(lambda: tete.liaison.derniere_ligne() is not None)   # réponse au centrage lue
    tete.esp32.muet = True
    tete.liaison.heure_ligne = None
    for _ in range(7):
        tour(tete, 1.0)
    tete.esp32.muet = False
    tour(tete, 2.5)                                    # nouvelle sonde, cette fois entendue
    assert attendre(lambda: tete.liaison.derniere_ligne() == tete.horloge.maintenant)
    tour(tete, 0.1)
    assert etats(tete) == ['muette', 'ok']


def test_ecriture_bloquee_redemarre_le_noeud(tete):
    """Défaut 5 de l'audit : un ESP32 qui ne lit plus ne fige plus le nœud."""
    tete.esp32.bloque = True
    tete.abonnements['/argos/tete/viser'](message(x=20.0, y=0.0))
    tour(tete, 0.05)                                   # l'écriture échoue : liaison perdue
    with pytest.raises(SystemExit):
        tour(tete, 0.05)                               # le nœud s'arrête, launch le relance


def test_veille_relache_les_servos_puis_les_reprend(tete):
    tete.abonnements['/argos/etat'](message(data='VEILLE'))
    assert tete.esp32.ecrit[-1] == 'R,1'
    tete.abonnements['/argos/etat'](message(data='VEILLE'))      # déjà relâchés
    assert tete.esp32.ecrit.count('R,1') == 1
    tete.abonnements['/argos/etat'](message(data='APPEL alpha'))
    assert tete.esp32.ecrit[-1] == 'R,0'
