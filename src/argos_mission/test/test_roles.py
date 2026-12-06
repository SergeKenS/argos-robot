"""Tests des rôles et des cartes, sans ROS ni simulation.

Un faux robot remplace le répartiteur : il note ce qu'on lui demande.
Lancer : python3 -m pytest src/argos_mission/test/test_roles.py
"""
import math
import os

from argos_mission.cartes import Cartes
from argos_mission.roles.cartographie import Cartographie
from argos_mission.roles.manuel import Manuel
from argos_mission.roles.service import Service
import pytest

POINTS = """\
points:
  base: {x: 0.0, y: 0.0, theta: 0.0}
  alpha: {x: 1.0, y: 2.0, theta: 0.0}
  beta: {x: 3.0, y: 4.0, theta: 0.0}
patrouille: [alpha, beta, fantome]
"""


class FauxRobot:
    """Les outils du répartiteur, sans Nav2 : chaque appel est noté dans self.appels."""

    def __init__(self, dossier):
        """Prépare une carte « test » avec trois points dans le dossier donné."""
        with open(os.path.join(dossier, 'test.yaml'), 'w') as fichier:
            fichier.write('image: test.pgm\n')
        with open(os.path.join(dossier, 'test_points.yaml'), 'w') as fichier:
            fichier.write(POINTS)
        self.cartes = Cartes(os.path.join(dossier, 'test_points.yaml'))
        self.ignores = self.cartes.charger()
        self.appels = []
        self.messages = []
        self.nav2_accepte = True
        self.slam_demarre = True
        self.slam_arrete = True
        self.carte_chargee = True
        self.sauvegarde_reussit = True
        self.memoire_ecrite = True
        self.memoire_relue = True
        self.position = {'x': 1.0, 'y': 2.0, 'theta': 0.5}   # AMCL ; None = pas placé

    def signaler(self, niveau, texte):
        self.messages.append((niveau, texte))

    def aller_vers(self, nom):
        self.appels.append(('aller_vers', nom))
        return self.nav2_accepte

    def annuler(self):
        self.appels.append(('annuler',))

    def publier_points(self):
        self.appels.append(('publier_points',))

    def afficher_carte(self, nom):
        self.appels.append(('afficher_carte', nom))
        return self.carte_chargee

    def placer(self, point):
        self.appels.append(('placer', point))

    def demarrer_slam(self):
        self.appels.append(('demarrer_slam',))
        return self.slam_demarre

    def arreter_slam(self):
        self.appels.append(('arreter_slam',))
        return self.slam_arrete

    def sauvegarder_carte(self, nom):
        self.appels.append(('sauvegarder_carte', nom))
        return self.sauvegarde_reussit

    def ecrire_memoire(self, nom):
        self.appels.append(('ecrire_memoire', nom))
        return self.memoire_ecrite

    def relire_memoire(self, nom, point):
        self.appels.append(('relire_memoire', nom, point))
        return self.memoire_relue

    def position_amcl(self):
        return self.position

    def position_slam(self):
        return {'x': 5.0, 'y': 6.0, 'theta': 1.0}

    def depart_slam(self):
        return {'x': 0.5, 'y': 0.5, 'theta': 0.0}

    def trajets(self):
        return [appel[1] for appel in self.appels if appel[0] == 'aller_vers']

    # Rôle Manuel : roues et tête
    angles = (30.0, 5.0)     # angles de la tête (°, gauche +, haut +)
    mur = math.inf           # distance au mur devant le robot (m) ; None = LiDAR muet

    def obstacle(self, en_avant):
        return self.mur
    cap = 0.0                # cap du corps (rad)

    def conduire(self, avance, rotation):
        self.appels.append(('conduire', round(avance, 3), round(rotation, 3)))

    def arreter_roues(self):
        self.appels.append(('arreter_roues',))

    def viser_tete(self, gauche, haut):
        self.appels.append(('viser_tete', round(gauche, 1), round(haut, 1)))

    def angles_tete(self):
        return self.angles

    def cap_corps(self):
        return self.cap

    def niveaux(self):
        return [niveau for niveau, _ in self.messages]


@pytest.fixture
def robot(tmp_path):
    return FauxRobot(str(tmp_path))


# --- Cartes -------------------------------------------------------------------

def test_cartes_chargement(robot):
    cartes = robot.cartes
    assert cartes.actuelle == 'test'
    assert list(cartes.points) == ['base', 'alpha', 'beta']
    # Le point de patrouille inconnu est écarté et signalé.
    assert cartes.patrouille == ['alpha', 'beta']
    assert robot.ignores == ['fantome']
    assert cartes.lister() == ['test']
    assert cartes.existe('test') and not cartes.existe('autre') and not cartes.existe('../test')


def test_cartes_points_relus_apres_sauvegarde(robot):
    cartes = robot.cartes
    cartes.ajouter('chambre_101', {'x': 7.0, 'y': 8.0, 'theta': 0.0})
    cartes.definir_patrouille(['beta', 'chambre_101'])
    cartes.supprimer('beta')
    relues = Cartes(cartes.chemin_points())
    assert relues.charger() == []
    assert list(relues.points) == ['base', 'alpha', 'chambre_101']
    assert relues.patrouille == ['chambre_101']


def test_cartes_refus(robot):
    cartes = robot.cartes
    with pytest.raises(ValueError):
        cartes.ajouter('Chambre 101', {'x': 0.0, 'y': 0.0, 'theta': 0.0})
    with pytest.raises(ValueError):
        cartes.supprimer('inconnu')
    with pytest.raises(ValueError):
        cartes.definir_patrouille(['alpha', 'inconnu'])
    assert cartes.patrouille == ['alpha', 'beta']


# --- Service ------------------------------------------------------------------

def test_appel_reussi_puis_repos(robot):
    service = Service(robot)
    service.commande(['appel', 'alpha'])
    assert service.etat() == 'APPEL alpha'
    assert robot.trajets() == ['alpha']
    service.fin_de_tache('reussi')
    assert service.etat() is None


def test_appel_echoue_garde_le_point(robot):
    service = Service(robot)
    service.commande(['appel', 'alpha'])
    service.fin_de_tache('echec')
    assert service.etat() == 'ECHEC alpha'


def test_appel_point_inconnu_ne_touche_a_rien(robot):
    service = Service(robot)
    service.commande(['appel', 'alpha'])
    service.commande(['appel', 'nulle_part'])
    assert service.etat() == 'APPEL alpha'
    assert robot.trajets() == ['alpha']
    assert robot.niveaux() == ['avertissement']


def test_base_est_un_appel(robot):
    service = Service(robot)
    service.commande(['base'])
    assert service.etat() == 'APPEL base'


def test_destination_refusee(robot):
    robot.nav2_accepte = False
    service = Service(robot)
    service.commande(['appel', 'alpha'])
    assert service.etat() == 'ECHEC alpha'
    assert robot.niveaux() == ['erreur']


def test_trajet_annule_de_l_exterieur(robot):
    service = Service(robot)
    service.commande(['patrouille'])
    service.fin_de_tache('annule')
    assert service.etat() is None


def test_patrouille_boucle_et_saute_un_point_inaccessible(robot):
    service = Service(robot)
    service.commande(['patrouille'])
    assert service.etat() == 'PATROUILLE alpha'
    service.fin_de_tache('reussi')
    assert service.etat() == 'PATROUILLE beta'
    service.fin_de_tache('echec')       # beta inaccessible : on continue
    assert service.etat() == 'PATROUILLE alpha'
    service.fin_de_tache('reussi')
    assert robot.trajets() == ['alpha', 'beta', 'alpha', 'beta']


def test_patrouille_tous_inaccessibles(robot):
    service = Service(robot)
    service.commande(['patrouille'])
    service.fin_de_tache('echec')
    service.fin_de_tache('echec')
    assert service.etat() == 'ECHEC beta'
    assert robot.trajets() == ['alpha', 'beta']


def test_patrouille_non_definie(robot):
    robot.cartes.definir_patrouille([])
    service = Service(robot)
    service.commande(['patrouille'])
    assert service.etat() is None
    assert robot.trajets() == []


def test_patrouille_videe_en_cours_de_route(robot):
    service = Service(robot)
    service.commande(['patrouille'])
    robot.cartes.definir_patrouille([])
    service.points_modifies()
    assert service.etat() is None
    assert ('annuler',) in robot.appels


def test_point_de_patrouille_supprime_en_cours_de_route(robot):
    service = Service(robot)
    service.commande(['patrouille'])
    service.fin_de_tache('reussi')      # en route vers beta
    robot.cartes.supprimer('beta')
    service.points_modifies()
    service.fin_de_tache('reussi')
    assert service.etat() == 'PATROUILLE alpha'


def test_sortir_annule_le_trajet(robot):
    service = Service(robot)
    service.commande(['appel', 'alpha'])
    service.sortir()
    assert service.etat() is None
    assert robot.appels[-1] == ('annuler',)


# --- Cartographie -------------------------------------------------------------

def cartographie(robot, *mots):
    """Rôle Cartographie démarré comme le fait le répartiteur : entrer, puis la commande."""
    carto = Cartographie(robot)
    assert carto.entrer()
    carto.commande(list(mots) or ['cartographier'])
    return carto


def memoire(robot, nom='test'):
    """Crée les fichiers d'une carte enregistrée avec sa mémoire de SLAM."""
    for extension in ('.pgm', '.posegraph', '.data'):
        with open(robot.cartes.chemin_memoire(nom) + extension, 'w') as fichier:
            fichier.write(nom + extension)


def test_cartographie_enregistrer(robot):
    carto = cartographie(robot)
    assert carto.etat() == 'CARTOGRAPHIE'
    carto.commande(['enregistrer', 'etage_2'])
    assert carto.etat() is None
    noms = [appel[0] for appel in robot.appels]
    # L'ordre compte : sauvegarder (carte et mémoire de SLAM) avant d'arrêter SLAM,
    # charger la carte avant de placer.
    assert noms == ['demarrer_slam', 'sauvegarder_carte', 'ecrire_memoire', 'arreter_slam',
                    'afficher_carte', 'placer', 'publier_points']
    assert robot.cartes.actuelle == 'etage_2'
    assert robot.cartes.points == {'base': {'x': 0.5, 'y': 0.5, 'theta': 0.0}}
    assert ('placer', {'x': 5.0, 'y': 6.0, 'theta': 1.0}) in robot.appels
    assert os.path.isfile(robot.cartes.chemin_points('etage_2'))


def test_cartographie_memoire_ratee_carte_gardee(robot):
    robot.memoire_ecrite = False
    carto = cartographie(robot)
    carto.commande(['enregistrer', 'etage_2'])
    assert carto.etat() is None
    assert robot.cartes.actuelle == 'etage_2'
    assert robot.niveaux() == ['avertissement', 'info']


def test_cartographie_refuse_un_nom_pris_ou_invalide(robot):
    carto = cartographie(robot)
    carto.commande(['enregistrer', 'test'])
    carto.commande(['enregistrer', 'Mon-Étage'])
    carto.commande(['enregistrer'])
    assert carto.etat() == 'CARTOGRAPHIE'
    assert robot.niveaux() == ['avertissement'] * 3
    assert ('sauvegarder_carte', 'test') not in robot.appels


def test_cartographie_sauvegarde_ratee_on_peut_reessayer(robot):
    robot.sauvegarde_reussit = False
    carto = cartographie(robot)
    carto.commande(['enregistrer', 'etage_2'])
    assert carto.etat() == 'CARTOGRAPHIE'
    assert ('arreter_slam',) not in robot.appels
    assert robot.cartes.actuelle == 'test'


def test_cartographie_abandonner_revient_a_l_ancienne_carte(robot):
    carto = cartographie(robot)
    carto.commande(['abandonner'])
    assert carto.etat() is None
    assert robot.appels[-2:] == [('arreter_slam',), ('afficher_carte', 'test')]
    carto.sortir()                       # déjà arrêtée : ne refait rien
    assert robot.appels.count(('arreter_slam',)) == 1


def test_cartographie_localisation_non_redemarree(robot):
    # Panne vue en simulation le 2026-11-13 : la localisation ne redémarre pas.
    # Le robot doit le dire et ne jamais rester bloqué.
    robot.slam_arrete = False
    robot.carte_chargee = False
    carto = cartographie(robot)
    carto.commande(['enregistrer', 'etage_2'])
    assert carto.etat() is None
    assert robot.niveaux() == ['erreur']
    assert ('placer', {'x': 5.0, 'y': 6.0, 'theta': 1.0}) not in robot.appels
    assert robot.appels[-1] == ('publier_points',)


def test_cartographie_demarrage_impossible(robot):
    robot.slam_demarre = False
    carto = cartographie(robot)
    assert carto.etat() is None          # le répartiteur repasse au repos
    assert robot.niveaux() == ['erreur']


# --- Compléter la carte actuelle ------------------------------------------------

def test_completer_puis_enregistrer_ecrase_et_garde_l_ancienne(robot):
    memoire(robot)
    carto = cartographie(robot, 'completer')
    assert carto.etat() == 'CARTOGRAPHIE test'
    # SLAM reprend la mémoire de la carte, depuis la position donnée par AMCL.
    assert robot.appels[:2] == [('demarrer_slam',),
                                ('relire_memoire', 'test', {'x': 1.0, 'y': 2.0, 'theta': 0.5})]
    carto.commande(['cartographier'])    # déjà en cours : sans effet
    carto.commande(['enregistrer', 'autre'])
    assert robot.niveaux()[-1] == 'avertissement'
    assert carto.etat() == 'CARTOGRAPHIE test'

    carto.commande(['enregistrer'])
    assert carto.etat() is None
    noms = [appel[0] for appel in robot.appels]
    assert noms == ['demarrer_slam', 'relire_memoire', 'sauvegarder_carte', 'ecrire_memoire',
                    'arreter_slam', 'afficher_carte', 'placer', 'publier_points']
    assert ('sauvegarder_carte', 'test') in robot.appels
    # Ancienne version gardée, avec ses points ; ceux de la carte ne changent pas.
    cartes = robot.cartes
    assert cartes.actuelle == 'test' and 'test_avant' in cartes.lister()
    assert list(cartes.points) == ['base', 'alpha', 'beta']
    assert cartes.a_memoire('test_avant')
    with open(cartes.chemin_carte('test_avant')) as fichier:
        assert fichier.read() == 'image: test_avant.pgm\n'
    assert os.path.isfile(cartes.chemin_points('test_avant'))
    assert robot.messages[-1] == ('info', 'Carte test complétée et chargée. '
                                          'Ancienne version : test_avant.')


def test_completer_refuse_sans_placement_ou_sans_memoire(robot):
    robot.position = None
    memoire(robot)
    assert cartographie(robot, 'completer').etat() is None
    robot.position = {'x': 0.0, 'y': 0.0, 'theta': 0.0}
    for extension in ('.posegraph', '.data'):
        os.remove(robot.cartes.chemin_memoire('test') + extension)
    assert cartographie(robot, 'completer').etat() is None
    assert robot.niveaux() == ['avertissement'] * 2
    assert ('demarrer_slam',) not in robot.appels       # SLAM jamais démarré


def test_completer_memoire_non_relue_revient_a_la_carte(robot):
    memoire(robot)
    robot.memoire_relue = False
    carto = cartographie(robot, 'completer')
    assert carto.etat() is None
    assert robot.appels[-2:] == [('arreter_slam',), ('afficher_carte', 'test')]
    assert robot.niveaux()[0] == 'erreur'


def test_completer_sauvegarde_ratee_ancienne_carte_intacte(robot):
    memoire(robot)
    robot.sauvegarde_reussit = False
    carto = cartographie(robot, 'completer')
    carto.commande(['enregistrer'])
    assert carto.etat() == 'CARTOGRAPHIE test'           # on peut réessayer
    assert 'test_avant' in robot.messages[-1][1]
    assert ('arreter_slam',) not in robot.appels


# --- Rôle Manuel : un test par bouton de la page ---------------------------------

def test_manuel_prendre_les_commandes(robot):
    """« Prendre les commandes » : Nav2 lâche les roues, le robot freine, état MANUEL."""
    manuel = Manuel(robot)
    assert manuel.entrer()
    assert robot.appels == [('annuler',), ('arreter_roues',)]
    assert manuel.etat() == 'MANUEL'


def test_manuel_conduite_bornee_et_stop(robot):
    """Croix, joystick et STOP : ordres relayés tels quels, bornés à la vitesse maximale."""
    manuel = Manuel(robot)
    manuel.entrer()
    robot.appels.clear()
    manuel.conduite(0.3, -0.5)
    manuel.conduite(1.5, -3.0)         # au-delà des limites
    manuel.conduite(0.0, 0.0)          # STOP : ordre 0 = freinage
    assert robot.appels == [('conduire', 0.3, -0.5), ('conduire', 0.7, -2.0),
                            ('conduire', 0.0, 0.0)]


def test_manuel_avec_lidar_ralentit_devant_un_mur(robot):
    manuel = Manuel(robot)
    manuel.entrer()
    robot.mur = 0.2                      # mur tout près : libre, rien ne freine
    robot.appels.clear()
    manuel.conduite(0.5, 0.0)
    assert robot.appels == [('conduire', 0.5, 0.0)]
    manuel.commande(['manuel', 'lidar'])
    assert manuel.etat() == 'MANUEL lidar'
    robot.appels.clear()
    manuel.conduite(0.5, 1.0)            # avance arrêtée, rotation libre
    robot.mur = math.inf
    manuel.conduite(0.5, 0.0)            # plus rien devant : pleine vitesse
    assert robot.appels == [('conduire', 0.0, 1.0), ('conduire', 0.5, 0.0)]
    # LiDAR muet : avance bloquée, signalé une seule fois.
    robot.mur = None
    manuel.conduite(0.5, 0.0)
    manuel.conduite(0.5, 0.0)
    assert robot.appels[-1] == ('conduire', 0.0, 0.0)
    assert robot.niveaux() == ['avertissement']
    manuel.commande(['manuel', 'libre'])
    assert manuel.etat() == 'MANUEL'


def test_manuel_aligner(robot):
    """« Aligner » : le corps tourne vers la tête, la tête compense, regard fixe."""
    manuel = Manuel(robot)
    manuel.entrer()
    robot.appels.clear()
    manuel.commande(['aligner'])                     # tête à 30° à gauche, 5° en haut
    manuel.tic()
    assert robot.appels[0] == ('viser_tete', 30.0, 5.0)
    assert robot.appels[1] == ('conduire', 0.0, 1.0)  # rotation bornée à 1 rad/s
    robot.appels.clear()
    manuel.conduite(0.5, 0.0)                         # ignoré pendant l'alignement
    robot.cap = math.radians(20)                      # le corps a tourné de 20°
    manuel.tic()
    assert robot.appels[0] == ('viser_tete', 10.0, 5.0)
    assert robot.appels[1][0] == 'conduire' and 0 < robot.appels[1][2] < 1.0
    robot.appels.clear()
    robot.cap = math.radians(29.5)                    # presque aligné
    manuel.tic()
    assert robot.appels == [('viser_tete', 0.0, 5.0), ('arreter_roues',)]
    assert robot.messages[-1] == ('info', 'Corps aligné sur la tête.')
    robot.appels.clear()
    manuel.conduite(0.5, 0.0)                         # de nouveau obéi
    assert robot.appels == [('conduire', 0.5, 0.0)]


def test_manuel_aligner_sans_angle_de_tete(robot):
    """Tête jamais annoncée : refus clair, rien ne bouge."""
    robot.angles = None
    manuel = Manuel(robot)
    manuel.entrer()
    robot.appels.clear()
    manuel.commande(['aligner'])
    manuel.tic()
    assert robot.appels == []
    assert robot.messages[-1][0] == 'avertissement'


def test_manuel_rendre_la_main(robot):
    """« Repos » ou autre rôle : sortir freine les roues et oublie l'alignement."""
    manuel = Manuel(robot)
    manuel.entrer()
    manuel.commande(['aligner'])
    robot.appels.clear()
    manuel.sortir()
    manuel.tic()
    assert robot.appels == [('arreter_roues',)]


def test_manuel_stop_annule_l_alignement(robot):
    """STOP pendant « aligner » : l'alignement s'arrête et les roues freinent."""
    manuel = Manuel(robot)
    manuel.entrer()
    manuel.commande(['aligner'])
    manuel.tic()
    robot.appels.clear()
    manuel.conduite(0.0, 0.0)
    manuel.tic()
    assert robot.appels == [('arreter_roues',)]
    assert robot.messages[-1] == ('info', 'Alignement annulé (STOP).')


def test_manuel_alignement_arrete_si_odometrie_muette_ou_trop_long(robot):
    """Sécurité : odométrie muette, ou corps qui ne tourne pas (roue bloquée)."""
    manuel = Manuel(robot)
    manuel.entrer()
    manuel.commande(['aligner'])
    robot.cap = None                       # odométrie muette
    robot.appels.clear()
    manuel.tic()
    assert robot.appels == [('arreter_roues',)] and robot.messages[-1][0] == 'erreur'
    robot.cap = 0.0
    manuel.commande(['aligner'])
    for _ in range(200):                   # le corps ne tourne jamais
        manuel.tic()
    assert manuel.alignement is None
    assert 'trop long' in robot.messages[-1][1]
