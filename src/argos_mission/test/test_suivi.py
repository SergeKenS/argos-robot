"""Tests du suivi d'une personne (étape 7c), sans ROS ni simulation.

Trois parties :
  - la décision (competences/suivre.py) : où aller selon ce que voit le regard ;
  - le rôle Suivi, avec un faux nav_libre : quand il s'arrête, ce qu'il demande ;
  - le vrai nav_libre sur un faux ROS : après STOP, aucune réponse arrivée en retard
    (chemin calculé, trajet accepté) ne fait repartir le robot.
Le vrai comportement de Nav2 se vérifie sur le jumeau en simulation (paquet
argos_simulation : ros2 run argos_simulation essai <parcours>).
Lancer : python3 -m pytest src/argos_mission/test/test_suivi.py
"""
import importlib
import importlib.util
import math
from pathlib import Path
import sys
import types

from argos_mission.competences import suivre
from argos_mission.competences.suivre import Suivre
from argos_mission.roles.suivi import CHOIX_MAX, DECISION, MUET, ROTATION, Suivi
import numpy as np
import pytest

ROBOT = (0.0, 0.0, 0.0)         # robot à l'origine d'odom, tourné vers x


def vue(x, y, t=0.0, vx=0.0, vy=0.0, mode='suit', sure=True, age=0.0):
    """Message du regard (comme argos_vision/cible.ecrire, déjà relu)."""
    return {'t': t, 'mode': mode, 'sure': sure, 'x': x, 'y': y, 'vx': vx, 'vy': vy,
            'age': age}


# --- Format du regard : mêmes valeurs des deux côtés -----------------------------------

def test_constantes_identiques_au_regard():
    chemin = (Path(__file__).resolve().parents[2] / 'argos_vision' / 'argos_vision'
              / 'cible.py')
    if not chemin.exists():
        pytest.skip('argos_vision absent')
    spec = importlib.util.spec_from_file_location('cible_du_regard', chemin)
    cible = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(cible)
    for nom in ('SUIT', 'CHERCHE', 'CHARGEMENT', 'PANNE', 'CHOIX', 'SILENCE', 'DEMARRAGE',
                'TOPIC_DESIGNER', 'RECOMMENCER'):
        assert getattr(suivre, nom) == getattr(cible, nom), nom
    assert cible.tache(Suivi(None).nom.upper()) == 'suivre'     # « SUIVI » réveille le regard


# --- Décision -----------------------------------------------------------------------------

def test_personne_qui_marche_devant_chemin_droit():
    action = Suivre().decider(0.0, vue(3.0, 0.0, vx=0.8), ROBOT, None, False)
    assert action[0] == 'droit'
    fin = action[1][-1]
    # Elle sera 0,4 m plus loin (AVANCE) : le chemin s'arrête à DISTANCE de ce point.
    assert 3.4 - fin[0] == pytest.approx(suivre.DISTANCE, abs=suivre.PAS)
    assert fin[1] == pytest.approx(0.0)


def test_obstacle_sur_la_ligne_planifier():
    mur = np.array([[1.5, y] for y in np.arange(-0.3, 0.31, 0.05)])
    action = Suivre().decider(0.0, vue(3.0, 0.0), ROBOT, mur, False)
    assert action == ('planifier', (3.0, 0.0), suivre.DISTANCE)


def test_la_personne_elle_meme_ne_bloque_pas():
    jambes = np.array([[3.0, 0.1], [3.0, -0.1]])
    assert Suivre().decider(0.0, vue(3.0, 0.0), ROBOT, jambes, False)[0] == 'droit'


def test_doute_on_s_arrete():
    assert Suivre().decider(0.0, vue(3.0, 0.0, sure=False), ROBOT, None, False) == (
        'arreter', 'doute')


def test_trop_pres_on_s_arrete():
    entre = (suivre.RECULER + suivre.TROP_PRES) / 2     # trop près, pas assez pour reculer
    assert Suivre().decider(0.0, vue(entre, 0.0), ROBOT, None, True) == ('arreter', 'assez près')


def test_elle_vient_trop_pres_il_recule_face_a_elle():
    pres = suivre.RECULER - 0.2
    action = Suivre().decider(0.0, vue(pres, 0.0), ROBOT, None, False)
    assert action[0] == 'reculer'
    chemin = action[1]
    # Vers la place à PLACE m d'elle, droit derrière, par morceaux de RECUL_MAX au plus.
    assert chemin[-1][:2] == pytest.approx((-suivre.RECUL_MAX, 0.0))
    assert all(abs(cap) < 0.01 for _, _, cap in chemin)    # toujours tourné vers elle


def test_elle_arrive_vite_il_recule_avant():
    # 0,2 m au-delà du seuil, mais à 0,8 m/s vers lui : dans 0,5 s, 0,2 m en deçà. Il recule.
    action = Suivre().decider(0.0, vue(suivre.RECULER + 0.2, 0.0, vx=-0.8), ROBOT, None, False)
    assert action[0] == 'reculer'
    assert action[1][-1][0] == pytest.approx(-suivre.RECUL_MAX)


def test_recul_continue_jusqu_a_assez_loin():
    decision = Suivre()
    r, a = suivre.RECULER, suivre.ASSEZ_LOIN
    assert decision.decider(0.0, vue(r - 0.1, 0.0), ROBOT, None, False)[0] == 'reculer'
    assert decision.decider(0.2, vue(a - 0.1, 0.0), ROBOT, None, True)[0] == 'reculer'
    assert decision.decider(0.4, vue(a + 0.05, 0.0), ROBOT, None, True) == (
        'arreter', 'assez près')


def test_recul_meme_en_cas_de_doute():
    pres = suivre.RECULER - 0.2
    assert Suivre().decider(0.0, vue(pres, 0.0, sure=False), ROBOT, None, False)[0] == 'reculer'


def test_mur_derriere_il_s_ecarte_sur_le_cote():
    mur = np.array([[-0.35, y] for y in np.arange(-0.4, 0.41, 0.05)])
    action = Suivre().decider(0.0, vue(0.5, 0.0), ROBOT, mur, False)
    assert action[0] == 'reculer'
    x, y, cap = action[1][-1]
    assert math.hypot(x, y) == pytest.approx(suivre.RECUL_MAX)
    assert abs(y) > 0.2 and x > -0.35                       # vers le côté, pas dans le mur
    assert cap == pytest.approx(math.atan2(-y, 0.5 - x))    # tourné vers elle


def test_coince_il_s_arrete():
    autour = np.array([[0.45 * math.cos(a), 0.45 * math.sin(a)]
                       for a in np.radians(np.arange(60, 301, 5))])
    assert Suivre().decider(0.0, vue(0.5, 0.0), ROBOT, autour, False) == ('arreter', 'coincé')


def test_cachee_loin_on_va_ou_elle_a_disparu():
    action = Suivre().decider(1.0, vue(3.0, 0.0, mode='cherche', age=0.0), ROBOT, None, False)
    assert action == ('planifier', (3.0, 0.0), suivre.GARDE_CACHEE)


def test_cachee_sur_place_on_cherche_puis_perdue():
    decision = Suivre()
    # Elle partait vers la droite (vy < 0) : on cherche à droite.
    cible = vue(0.3, 0.0, mode='cherche', age=1.0, vy=-0.5)
    assert decision.decider(0.0, cible, ROBOT, None, False) == ('chercher', -1)
    assert decision.decider(10.0, cible, ROBOT, None, False) == ('chercher', -1)
    assert decision.decider(15.0, cible, ROBOT, None, False) == ('arreter', 'perdue')


def test_retrouvee_la_recherche_s_arrete():
    decision = Suivre()
    decision.decider(0.0, vue(0.3, 0.0, mode='cherche', age=1.0), ROBOT, None, False)
    assert decision.decider(1.0, vue(3.0, 0.0, t=1.0), ROBOT, None, False)[0] == 'droit'
    assert decision.recherche is None


def test_pivot_a_l_arret_avec_hysteresis():
    decision = Suivre()

    def a(angle):
        x, y = math.cos(math.radians(angle)), math.sin(math.radians(angle))
        return decision.decider(0.0, vue(x, y), ROBOT, None, False)
    assert a(20) == ('arreter', 'assez près')       # pas assez sur le côté
    assert a(50) == ('pivoter', 1)
    assert a(20) == ('pivoter', 1)                  # continue jusqu'à PIVOT_FIN
    assert a(5) == ('arreter', 'face à elle')
    assert a(-50) == ('pivoter', -1)


def test_jamais_de_pivot_en_route():
    cible = vue(math.cos(1.0), math.sin(1.0))
    assert Suivre().decider(0.0, cible, ROBOT, None, True) == ('arreter', 'assez près')


def test_couper_garde_la_distance():
    chemin = suivre.couper([(0.0, 0.0), (2.0, 0.0)], (2.0, 0.0), 1.0)
    assert chemin[-1][0] == pytest.approx(1.0, abs=suivre.PAS)
    assert suivre.couper([(0.0, 0.0), (0.5, 0.0)], (0.5, 0.0), 1.0) == []    # déjà arrivé


# --- Rôle, avec un faux nav_libre -----------------------------------------------------------

class FauxNavLibre:
    """Les outils de nav_libre, sans ROS : chaque appel est noté dans self.appels."""

    def __init__(self):
        """Heure 100 s, rien vu encore, planificateur prêt."""
        self.t = 100.0
        self.appels = []
        self.cible = self.heure_cible = None
        self.pret = True
        self.route = False
        self.rappel = None

    def heure(self):
        return self.t

    def pose(self):
        return ROBOT

    def points(self):
        return None

    def en_route(self):
        return self.route

    def voir(self, cible):
        """Le regard publie cible."""
        self.cible, self.heure_cible = cible, self.t

    def demarrer(self):
        self.appels.append('demarrer')

    def arreter(self):
        self.appels.append('arreter')

    def freiner(self):
        self.appels.append('freiner')

    def suivre(self, points):
        self.appels.append('suivre')

    def planifier(self, but, rappel):
        self.appels.append('planifier')
        self.rappel = rappel
        return True

    def tourner(self, rotation):
        self.appels.append(('tourner', rotation))

    def designer(self, texte):
        self.appels.append(('designer', texte))


class FauxRobot:
    def __init__(self):
        """Le répartiteur réduit à ce que le rôle Suivi utilise."""
        self.nav_libre = FauxNavLibre()
        self.messages = []
        self.appels = []

    def signaler(self, niveau, texte):
        self.messages.append((niveau, texte))

    def annuler(self):
        self.appels.append('annuler')


@pytest.fixture
def robot():
    return FauxRobot()


@pytest.fixture
def role(robot):
    role = Suivi(robot)
    assert role.entrer()
    return role


def attendre(robot, role, duree):
    """Fait passer duree secondes, une décision toutes les DECISION s."""
    nav = robot.nav_libre
    fin = nav.t + duree
    while nav.t < fin - 1e-9:
        nav.t += DECISION
        role.tic()


def test_entree(robot, role):
    assert robot.appels == ['annuler'] and robot.nav_libre.appels == ['demarrer']
    assert role.etat() == 'SUIVI choix'             # personne n'est encore choisi


CHOIX = {'mode': 'choix', 'personnes': 2, 'proposee': 7,
         'pistes': [[7, 0.1, 0.2, 0.3, 0.9, 1.5], [8, 0.5, 0.2, 0.7, 0.9, 2.5]]}


def test_choix_ne_roule_pas_puis_personne_choisie(robot, role):
    nav = robot.nav_libre
    for _ in range(50):                             # 10 s à attendre le choix
        nav.t += DECISION
        nav.voir(dict(CHOIX, t=nav.t))
        role.tic()
    assert role.etat() == 'SUIVI choix'
    assert nav.appels == ['demarrer', 'freiner']    # freiné une fois, jamais roulé
    role.commande(['choisir', '8'])
    assert nav.appels[-1] == ('designer', 8)
    nav.voir(vue(3.0, 0.0, t=nav.t + DECISION))     # le regard la suit
    attendre(robot, role, DECISION)
    assert role.etat() == 'SUIVI' and nav.appels[-1] == 'suivre'


def test_choisir_refuse_sans_numero_ou_deja_suivie(robot, role):
    nav = robot.nav_libre
    role.commande(['choisir', 'abc'])
    assert robot.messages[-1][0] == 'avertissement'
    nav.voir(vue(3.0, 0.0, t=nav.t))
    role.commande(['choisir', '8'])
    assert robot.messages[-1][0] == 'avertissement' and ('designer', 8) not in nav.appels


def test_changer_de_personne(robot, role):
    nav = robot.nav_libre
    nav.voir(vue(3.0, 0.0, t=nav.t))
    attendre(robot, role, DECISION)
    role.commande(['suivre'])                       # « Changer de personne »
    assert nav.appels[-2:] == ['freiner', ('designer', 'choix')]


def test_personne_jamais_choisie_fin(robot, role):
    nav = robot.nav_libre
    while role.etat() is not None and nav.t < 100.0 + CHOIX_MAX + 5:
        nav.t += DECISION
        nav.voir(dict(CHOIX, t=nav.t))
        role.tic()
    assert role.etat() is None and nav.t > 100.0 + CHOIX_MAX
    assert 'choisi' in robot.messages[-1][1]


def test_trop_pres_recule_message_une_fois(robot, role):
    nav = robot.nav_libre
    for _ in range(3):
        nav.voir(vue(0.5, 0.0, t=nav.t + DECISION))
        attendre(robot, role, DECISION)
    assert nav.appels.count('suivre') == 3
    assert [m for m in robot.messages if 'recule' in m[1]] == [
        ('info', 'Suivi : trop près, je recule.')]


def test_regard_muet_au_depart_fin(robot, role):
    attendre(robot, role, suivre.DEMARRAGE - 0.5)
    assert role.etat() == 'SUIVI choix'
    attendre(robot, role, 1.0)
    assert role.etat() is None and robot.messages[-1][0] == 'erreur'
    role.sortir()
    assert robot.nav_libre.appels[-1] == 'arreter'


def test_autonome_sans_page(robot, role):
    # Le robot est autonome : une fois lancé, le suivi ne dépend pas de la page (décision
    # du 2026-12-20). Seul le regard compte : la personne est le signe de présence.
    nav = robot.nav_libre
    for _ in range(40):
        nav.t += DECISION
        nav.voir(vue(3.0, 0.0, t=nav.t))
        role.tic()
    assert role.etat() == 'SUIVI' and nav.appels.count('suivre') == 40


def test_panne_du_regard_fin(robot, role):
    robot.nav_libre.voir({'t': 100.0, 'mode': 'panne'})
    attendre(robot, role, DECISION)
    assert role.etat() is None and 'panne' in robot.messages[-1][1]


def test_chargement_freine_une_seule_fois(robot, role):
    nav = robot.nav_libre
    for _ in range(5):
        nav.t += DECISION
        nav.voir({'t': nav.t, 'mode': 'chargement'})
        role.tic()
    assert nav.appels == ['demarrer', 'freiner']


def test_suit_puis_silence_freine_puis_fin(robot, role):
    nav = robot.nav_libre
    nav.voir(vue(3.0, 0.0, t=nav.t))
    attendre(robot, role, DECISION)
    assert nav.appels[-1] == 'suivre'
    attendre(robot, role, 0.6)                      # plus de SILENCE s sans message
    assert nav.appels[-1] == 'freiner' and role.etat() == 'SUIVI'
    attendre(robot, role, MUET)
    assert role.etat() is None


def test_planificateur_pas_pret_freine(robot, role):
    nav = robot.nav_libre
    nav.pret = False
    nav.voir(vue(3.0, 0.0, t=nav.t, mode='cherche', age=1.0))
    attendre(robot, role, DECISION)
    assert nav.appels[-1] == 'freiner' and 'planifier' not in nav.appels


def test_un_chemin_par_seconde_et_chemin_tardif_ignore(robot, role):
    nav = robot.nav_libre
    for _ in range(5):                              # 1 s de décisions « planifier »
        nav.t += DECISION
        nav.voir(vue(3.0, 0.0, t=nav.t, mode='cherche', age=1.0))
        role.tic()
    assert nav.appels.count('planifier') == 1
    entre = (suivre.RECULER + suivre.TROP_PRES) / 2
    nav.voir(vue(entre, 0.0, t=nav.t + DECISION))    # elle revient tout près : arrêt
    attendre(robot, role, DECISION)
    nav.rappel([(0.0, 0.0), (3.0, 0.0)])            # le chemin demandé avant arrive
    assert 'suivre' not in nav.appels


def test_perdue_fin(robot, role):
    nav = robot.nav_libre
    for _ in range(80):
        nav.t += DECISION
        nav.voir(vue(0.3, 0.0, t=nav.t, mode='cherche', age=1.0))
        role.tic()
    assert role.etat() is None
    assert robot.messages[-1] == ('avertissement', 'Suivi arrêté : personne perdue de vue.')
    assert ('tourner', ROTATION) in nav.appels       # elle n'allait nulle part : à gauche


def test_stop_puis_chemin_tardif_ignore(robot, role):
    nav = robot.nav_libre
    nav.voir(vue(3.0, 0.0, t=nav.t, mode='cherche', age=1.0))
    attendre(robot, role, DECISION)
    role.sortir()                                   # STOP de la page (« repos »)
    nav.rappel([(0.0, 0.0), (3.0, 0.0)])
    assert nav.appels[-1] == 'arreter' and 'suivre' not in nav.appels
    role.sortir()                                   # deux fois : rien de plus
    assert nav.appels.count('arreter') == 1


# --- Le vrai nav_libre, sur un faux ROS ---------------------------------------------------

class Message(types.SimpleNamespace):
    """Faux message ROS : tout attribut inconnu est un autre message vide."""

    def __getattr__(self, nom):
        if nom.startswith('__'):
            raise AttributeError(nom)
        valeur = Message()
        setattr(self, nom, valeur)
        return valeur


def type_message(**constantes):
    """Faux type de message ou de service : Type(...), Type.Request(...), Type.Goal(...)."""
    classe = type('Type', (), dict(constantes))
    classe.__new__ = lambda cls, **champs: Message(**champs)
    classe.Request = classe.Goal = staticmethod(lambda **champs: Message(**champs))
    return classe


class Futur:
    """Faux futur : les rappels attendent terminer()."""

    def __init__(self):
        """Pas encore de réponse."""
        self.reponse, self.rappels = None, []

    def add_done_callback(self, rappel):
        self.rappels.append(rappel)

    def result(self):
        return self.reponse

    def terminer(self, reponse):
        self.reponse = reponse
        for rappel in self.rappels:
            rappel(self)


class Poignee:
    """Faux but d'action accepté."""

    def __init__(self, resultat):
        """resultat : futur du résultat."""
        self.accepted, self.annule, self.resultat = True, False, resultat

    def cancel_goal_async(self):
        self.annule = True

    def get_result_async(self):
        return self.resultat


class FauxClientAction:
    """Faux ActionClient : garde chaque but envoyé et son futur."""

    tous = {}

    def __init__(self, _noeud, _type, nom):
        """Enregistré par nom (pour le test)."""
        self.envois = []
        FauxClientAction.tous[nom] = self

    def server_is_ready(self):
        return True

    def send_goal_async(self, but):
        futur = Futur()
        self.envois.append((but, futur))
        return futur


class FauxNoeud:
    def __init__(self):
        """Publie dans des listes ; les services répondent quand le test le décide."""
        self.publie, self.appels, self.abonnements = [], [], 0
        self.odom, self.scan_brut, self.lidar = (0.0, 0.0, 0.0), None, (0.0, 0.0, 0.0)

    def create_publisher(self, _type, _nom, _profondeur):
        return types.SimpleNamespace(publish=self.publie.append)

    def create_client(self, _type, nom):
        def appeler(requete):
            futur = Futur()
            self.appels.append((nom, requete, futur))
            return futur
        return types.SimpleNamespace(service_is_ready=lambda: True, call_async=appeler)

    def create_subscription(self, *_):
        self.abonnements += 1
        return self.abonnements

    def destroy_subscription(self, _abonnement):
        self.abonnements -= 1

    def get_clock(self):
        return types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=Message))


@pytest.fixture
def nav_libre(monkeypatch):
    """Le vrai nav_libre.py, importé avec de faux modules ROS."""
    def module(nom, **contenu):
        faux = types.ModuleType(nom)
        faux.__dict__.update(contenu)
        monkeypatch.setitem(sys.modules, nom, faux)
    module('geometry_msgs.msg', PoseStamped=type_message(), Twist=type_message())
    module('lifecycle_msgs.msg', State=type_message(
        PRIMARY_STATE_UNCONFIGURED=1, PRIMARY_STATE_INACTIVE=2, PRIMARY_STATE_ACTIVE=3),
        Transition=type_message(TRANSITION_CONFIGURE=1, TRANSITION_CLEANUP=2,
                                TRANSITION_ACTIVATE=3, TRANSITION_DEACTIVATE=4))
    module('lifecycle_msgs.srv', ChangeState=type_message(), GetState=type_message())
    module('nav2_msgs.action', ComputePathToPose=type_message(), FollowPath=type_message())
    module('nav_msgs.msg', Path=lambda: Message(poses=[]))
    module('rcl_interfaces.msg', Parameter=type_message(),
           ParameterType=type_message(PARAMETER_DOUBLE=3, PARAMETER_DOUBLE_ARRAY=8),
           ParameterValue=type_message())
    module('rcl_interfaces.srv', GetParameters=type_message(), SetParameters=type_message())
    module('rclpy.action', ActionClient=FauxClientAction)
    module('rclpy.serialization', deserialize_message=lambda brut, _type: brut)
    module('sensor_msgs.msg', LaserScan=type_message())
    module('std_msgs.msg', String=type_message())
    for parent in ('geometry_msgs', 'lifecycle_msgs', 'nav2_msgs', 'nav_msgs', 'rcl_interfaces',
                   'sensor_msgs', 'std_msgs'):
        module(parent)
    monkeypatch.delitem(sys.modules, 'argos_mission.competences.nav_libre', raising=False)
    nav_libre = importlib.import_module('argos_mission.competences.nav_libre')
    yield nav_libre
    sys.modules.pop('argos_mission.competences.nav_libre', None)


def demarre(nav_libre):
    """NavLibre démarré, planificateur déjà actif (réponse à GetState)."""
    noeud = FauxNoeud()
    nav = nav_libre.NavLibre(noeud)
    nav.demarrer()
    noeud.appels[0][2].terminer(Message(current_state=Message(id=3)))
    return noeud, nav


def test_nav_libre_demarre_planificateur_et_marge(nav_libre):
    noeud = FauxNoeud()
    nav = nav_libre.NavLibre(noeud)
    nav.demarrer()
    noms = [nom for nom, _, _ in noeud.appels]
    assert noms == ['/suivi/planner_server/get_state',
                    '/local_costmap/local_costmap/get_parameters',
                    '/controller_server/get_parameters',
                    '/velocity_smoother/get_parameters']
    noeud.appels[1][2].terminer(Message(values=[Message(double_value=0.25)]))
    assert noeud.appels[4][0] == '/local_costmap/local_costmap/set_parameters'
    assert noeud.appels[4][1].parameters[0].value.double_value == nav_libre.MARGE_SUIVI
    noeud.appels[0][2].terminer(Message(current_state=Message(id=1)))     # non configuré
    noeud.appels[5][2].terminer(Message(success=True))                      # configure
    assert noeud.appels[5][1].transition.id == 1 and not nav.pret
    noeud.appels[6][2].terminer(Message(success=True))                      # active
    assert noeud.appels[6][1].transition.id == 3 and nav.pret
    nav.arreter()
    assert noeud.abonnements == 0 and not nav.pret
    assert noeud.appels[7][1].transition.id == 4                            # désactive
    assert noeud.appels[8][1].parameters[0].value.double_value == 0.25     # marge rendue
    noeud.appels[7][2].terminer(Message(success=True))
    assert noeud.appels[9][1].transition.id == 2                            # puis vide


def test_nav_libre_vitesse_du_suivi_puis_rendue(nav_libre):
    noeud = FauxNoeud()
    nav = nav_libre.NavLibre(noeud)
    nav.demarrer()
    avant_mppi = Message(double_value=0.5)
    avant_lisseur = Message(double_array_value=[0.5, 0.0, 0.5])
    noeud.appels[2][2].terminer(Message(values=[avant_mppi]))
    noeud.appels[3][2].terminer(Message(values=[avant_lisseur]))
    (nom1, mppi, _), (nom2, lisseur, _) = noeud.appels[4:6]
    assert nom1 == '/controller_server/set_parameters'
    assert mppi.parameters[0].name == 'FollowPath.vx_max'
    assert mppi.parameters[0].value.double_value == nav_libre.VITESSE_SUIVI == 0.7
    assert nom2 == '/velocity_smoother/set_parameters'
    assert lisseur.parameters[0].name == 'max_velocity'
    assert lisseur.parameters[0].value.double_array_value == [0.7, 0.0, 0.5]  # rotation gardée
    nav.arreter()
    rendus = {a[1].parameters[0].name: a[1].parameters[0].value
              for a in noeud.appels[6:] if a[0].endswith('set_parameters')}
    assert rendus == {'FollowPath.vx_max': avant_mppi, 'max_velocity': avant_lisseur}


def test_nav_libre_freiner_n_empeche_pas_le_demarrage(nav_libre):
    # Bogue vu en simulation : le premier freinage (regard en chargement) arrivait avant la
    # réponse de GetState, qui était alors ignorée : planificateur jamais activé.
    noeud = FauxNoeud()
    nav = nav_libre.NavLibre(noeud)
    nav.demarrer()
    nav.freiner()
    noeud.appels[0][2].terminer(Message(current_state=Message(id=3)))
    assert nav.pret


def test_nav_libre_stop_pendant_le_demarrage_du_planificateur(nav_libre):
    noeud = FauxNoeud()
    nav = nav_libre.NavLibre(noeud)
    nav.demarrer()
    noeud.appels[0][2].terminer(Message(current_state=Message(id=1)))     # non configuré
    nav.arreter()                                   # STOP pendant la configuration
    transitions = [a for a in noeud.appels if 'change_state' in a[0]]
    assert len(transitions) == 1                    # seulement « configure » : rien à éteindre
    transitions[0][2].terminer(Message(success=True))
    dernier = noeud.appels[-1]
    assert 'change_state' in dernier[0] and dernier[1].transition.id == 2   # vidé, pas activé
    assert not nav.pret


def test_nav_libre_stop_avant_lecture_des_reglages(nav_libre):
    noeud = FauxNoeud()
    nav = nav_libre.NavLibre(noeud)
    nav.demarrer()
    nav.arreter()
    for i in (1, 2, 3):
        noeud.appels[i][2].terminer(Message(values=[Message(double_value=0.25)]))
    # Rien n'a été changé avant la lecture : rien à rendre, rien d'écrit.
    assert not any(a[0].endswith('set_parameters') for a in noeud.appels)


def test_nav_libre_rien_ne_repart_apres_stop(nav_libre):
    noeud, nav = demarre(nav_libre)
    controleur = FauxClientAction.tous['follow_path']
    calcul = FauxClientAction.tous[nav_libre.CALCUL]
    suivis = []
    assert nav.planifier((3.0, 0.0), suivis.append)
    nav.suivre([(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)])
    assert nav.en_route()
    nav.arreter()                                   # STOP avant toute réponse
    assert not nav.en_route()
    # Le trajet est accepté après STOP : annulé aussitôt.
    poignee = Poignee(Futur())
    controleur.envois[0][1].terminer(poignee)
    assert poignee.annule and nav.trajet is None
    # Le chemin calculé arrive après STOP : ignoré.
    resultat = Futur()
    calcul.envois[0][1].terminer(Poignee(resultat))
    resultat.terminer(Message(result=Message(path=Message(poses=[Message()]))))
    assert suivis == [] and len(controleur.envois) == 1
    assert vars(noeud.publie[-1]) == {}                     # dernier ordre : Twist() nul
    nav.suivre([(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)])          # plus actif : refusé
    assert len(controleur.envois) == 1


def test_nav_libre_trajet_remplace_puis_freine(nav_libre):
    _, nav = demarre(nav_libre)
    controleur = FauxClientAction.tous['follow_path']
    nav.suivre([(0.0, 0.0, 0.0)])
    premier = Poignee(Futur())
    controleur.envois[0][1].terminer(premier)
    assert nav.trajet is premier
    nav.freiner()
    assert premier.annule and not nav.en_route()


def test_nav_libre_points_du_lidar_dans_odom(nav_libre):
    noeud, nav = demarre(nav_libre)
    noeud.odom = (1.0, 0.0, math.pi / 2)            # robot tourné vers y
    noeud.scan_brut = Message(ranges=[2.0, float('inf'), 0.0], angle_min=0.0,
                              angle_increment=0.1, range_min=0.05)
    points = nav.points()
    assert points.shape == (1, 2)
    assert points[0] == pytest.approx([1.0, 2.0])   # 2 m devant le robot
