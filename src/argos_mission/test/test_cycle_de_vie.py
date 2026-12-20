"""Tests de la veille (cycle_de_vie.py) : ordre des pauses et des reprises, avec un faux ROS.

Nav2 est en deux groupes : les trajets se servent de la conduite, donc ils s'arrêtent avant
elle et repartent après. Le vrai comportement de Nav2 se vérifie en simulation.
Lancer : python3 -m pytest src/argos_mission/test/test_cycle_de_vie.py
"""
import importlib
import sys
import types

import pytest

PAUSE, RESUME = 'pause', 'reprise'


def faux_module(nom, **contenu):
    module = types.ModuleType(nom)
    module.__dict__.update(contenu)
    return module


class FausseDemande:
    """Faux service ManageLifecycleNodes : garde la commande demandée."""

    class Request:
        PAUSE, RESUME = PAUSE, RESUME

        def __init__(self, command=None):
            self.command = command


class FauxVide:
    """Faux service Empty (moteur du LiDAR)."""

    class Request:
        command = 'lidar'


class FauxNoeud:
    """Note les demandes dans l'ordre ; les services de « refus » répondent non."""

    def __init__(self):
        self.demandes = []
        self.refus = ()

    def create_client(self, _type, nom):
        def appeler(requete):
            self.demandes.append((nom, requete.command))
            reponse = types.SimpleNamespace(success=nom not in self.refus)
            return types.SimpleNamespace(result=lambda: reponse)
        return types.SimpleNamespace(service_is_ready=lambda: True, call_async=appeler)

    def attendre(self, condition, _delai):
        return condition()

    def get_logger(self):
        muet = types.SimpleNamespace()
        muet.info = muet.warn = muet.error = lambda texte: None
        return muet


@pytest.fixture
def cycle(monkeypatch):
    """Le vrai cycle_de_vie.py, importé avec de faux modules ROS."""
    rien = types.SimpleNamespace()
    faux = {
        'rclpy': faux_module('rclpy', spin_until_future_complete=lambda *_, **__: None),
        'ament_index_python': faux_module('ament_index_python'),
        'ament_index_python.packages': faux_module(
            'ament_index_python.packages', get_package_prefix=lambda _: '/faux',
            get_package_share_directory=lambda _: '/faux'),
        'geometry_msgs': faux_module('geometry_msgs'),
        'geometry_msgs.msg': faux_module('geometry_msgs.msg', Pose2D=rien),
        'lifecycle_msgs': faux_module('lifecycle_msgs'),
        'lifecycle_msgs.msg': faux_module('lifecycle_msgs.msg', State=rien, Transition=rien),
        'lifecycle_msgs.srv': faux_module('lifecycle_msgs.srv', ChangeState=rien, GetState=rien),
        'nav2_msgs': faux_module('nav2_msgs'),
        'nav2_msgs.srv': faux_module('nav2_msgs.srv', ManageLifecycleNodes=FausseDemande),
        'slam_toolbox': faux_module('slam_toolbox'),
        'slam_toolbox.srv': faux_module('slam_toolbox.srv', DeserializePoseGraph=rien,
                                        SerializePoseGraph=rien),
        'std_srvs': faux_module('std_srvs'),
        'std_srvs.srv': faux_module('std_srvs.srv', Empty=FauxVide),
    }
    for nom, module in faux.items():
        monkeypatch.setitem(sys.modules, nom, module)
    monkeypatch.delitem(sys.modules, 'argos_mission.cycle_de_vie', raising=False)
    yield importlib.import_module('argos_mission.cycle_de_vie')
    sys.modules.pop('argos_mission.cycle_de_vie', None)


def test_veille_trajets_puis_conduite_puis_lidar(cycle):
    noeud = FauxNoeud()
    assert cycle.endormir(noeud)
    assert noeud.demandes == [(cycle.TRAJETS, PAUSE), (cycle.CONDUITE, PAUSE),
                              (cycle.ARRET_LIDAR, 'lidar')]


def test_reveil_lidar_puis_conduite_puis_trajets(cycle):
    noeud = FauxNoeud()
    assert cycle.reveiller(noeud, lambda: True)
    assert noeud.demandes == [(cycle.DEPART_LIDAR, 'lidar'), (cycle.CONDUITE, RESUME),
                              (cycle.TRAJETS, RESUME)]


@pytest.mark.parametrize('refuse', ['TRAJETS', 'CONDUITE'])
def test_pause_refusee_le_lidar_tourne_toujours(cycle, refuse):
    """Une navigation encore active a besoin du LiDAR : on ne l'arrête pas."""
    noeud = FauxNoeud()
    noeud.refus = (getattr(cycle, refuse),)
    assert not cycle.endormir(noeud)
    assert (cycle.ARRET_LIDAR, 'lidar') not in noeud.demandes
