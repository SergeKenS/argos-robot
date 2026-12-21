"""Outils ROS du suivi d'une personne : Nav2 sans carte, et ce que voit le regard.

Un rôle n'importe pas ROS : le répartiteur crée cet objet et le prête au rôle Suivi
(robot.nav_libre). Nav2 sans carte (étape 7a, autonomie.launch.py) :
  /suivi/compute_path_to_pose : planificateur du suivi, carte du LiDAR autour du robot ;
                                démarré au début d'un suivi, arrêté à la fin
  follow_path                 : contrôleur (MPPI), le même que pour le Service
  cmd_vel_nav                 : rotation sur place (chercher, pivoter), par le lisseur et
                                l'anti-collision, comme les ordres du contrôleur
Reçu pendant un suivi seulement : /argos/regard/cible (nœud « regard »). Envoyé au regard :
la personne choisie sur la page (/argos/regard/designer).

Rien n'attend : chaque demande part, sa réponse arrive plus tard (rappel), pendant que la
boucle du répartiteur fait tourner ROS. STOP reste donc immédiat. Chaque arrêt change de
session : une réponse d'une session finie est ignorée (chemin calculé), ou annulée aussitôt
(trajet accepté en retard). Après STOP, rien ne fait repartir le robot.
"""
import json
import math
import time

from geometry_msgs.msg import PoseStamped, Twist
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.action import ComputePathToPose, FollowPath
from nav_msgs.msg import Path
import numpy as np
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.action import ActionClient
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from argos_mission.competences.suivre import (CHARGEMENT, CHERCHE, CHOIX, PANNE, SUIT,
                                              TOPIC_DESIGNER)

MODES = (CHARGEMENT, PANNE, CHOIX, CHERCHE, SUIT)
PLANIFICATEUR = '/suivi/planner_server'
CALCUL = '/suivi/compute_path_to_pose'   # action de ce planificateur (essai 3, étape 7a)
CARTE_LOCALE = '/local_costmap/local_costmap'
MARGE_SUIVI = 0.5           # m : marge douce de l'essai 3 (0,25 : passe à 6 cm des cartons)
VITESSE_SUIVI = 0.7         # m/s : plafond des roues (argos_base/config/base.yaml) ; Service 0,5
# Réglages de Nav2 changés pendant le suivi, puis rendus : (nœud, paramètre, valeur, case).
# case : indice dans une liste (lisseur : avance, côté, rotation), sinon None (un nombre).
REGLAGES = (
    (CARTE_LOCALE, 'inflation_layer.inflation_radius', MARGE_SUIVI, None),
    ('/controller_server', 'FollowPath.vx_max', VITESSE_SUIVI, None),
    ('/velocity_smoother', 'max_velocity', VITESSE_SUIVI, 0),
)
TOPIC_CIBLE = '/argos/regard/cible'      # argos_vision/cible.py


class NavLibre:
    """Planificateur et contrôleur de Nav2 sans carte, pilotés sans attendre."""

    def __init__(self, noeud):
        """noeud : le répartiteur (odométrie, scan brut, place du LiDAR)."""
        self.noeud = noeud
        self.planificateur = ActionClient(noeud, ComputePathToPose, CALCUL)
        self.controleur = ActionClient(noeud, FollowPath, 'follow_path')
        self.pub_vitesse = noeud.create_publisher(Twist, 'cmd_vel_nav', 10)
        self.pub_designer = noeud.create_publisher(String, TOPIC_DESIGNER, 10)
        self.etat_planif = noeud.create_client(GetState, f'{PLANIFICATEUR}/get_state')
        self.change_planif = noeud.create_client(ChangeState, f'{PLANIFICATEUR}/change_state')
        self.reglages = [(noeud.create_client(GetParameters, f'{n}/get_parameters'),
                          noeud.create_client(SetParameters, f'{n}/set_parameters'))
                         for n, _, _, _ in REGLAGES]
        self.session = 0            # change à chaque arrêt des roues (trajets en retard)
        self.numero = 0             # change à chaque début et fin de suivi (planificateur)
        self.actif = False
        self.pret = False           # planificateur du suivi actif
        self.trajet = None          # trajet suivi par le contrôleur (poignée de l'action)
        self.envoye = False         # un trajet est demandé, pas encore accepté
        self.calcul = False         # un chemin est en cours de calcul
        self.avant = [None] * len(REGLAGES)     # valeurs des réglages avant le suivi
        self.cible, self.heure_cible = None, None
        self.abonnements = []

    # --- Début et fin d'un suivi ---------------------------------------------------
    def demarrer(self):
        """Écoute le regard, démarre le planificateur, règle marge et vitesse."""
        self.arreter_roues()
        self.actif, self.pret = True, False
        self.cible = self.heure_cible = None
        self.abonnements = [
            self.noeud.create_subscription(String, TOPIC_CIBLE, self.recevoir_cible, 10),
        ]
        self.numero += 1
        numero = self.numero
        self.appeler(self.etat_planif, GetState.Request(),
                     lambda r: self.planificateur_lu(r, numero))
        for i, (_, nom, _, _) in enumerate(REGLAGES):
            self.appeler(self.reglages[i][0], GetParameters.Request(names=[nom]),
                         lambda r, i=i: self.reglage_lu(i, r, numero))

    def arreter(self):
        """Fin du suivi : robot arrêté, planificateur éteint, réglages rendus."""
        self.freiner()
        self.numero += 1            # un démarrage du planificateur en cours l'éteindra
        if self.pret:
            self.eteindre()
        self.actif, self.pret = False, False
        for abonnement in self.abonnements:
            self.noeud.destroy_subscription(abonnement)
        self.abonnements = []
        for i, valeur in enumerate(self.avant):
            if valeur is not None:
                self.regler(i, valeur)
        self.avant = [None] * len(REGLAGES)

    def planificateur_lu(self, reponse, numero):
        """Configure et active le planificateur selon son état (il a pu rester actif)."""
        if reponse is None or numero != self.numero:
            return
        etat = reponse.current_state.id
        if etat == State.PRIMARY_STATE_ACTIVE:
            self.pret = True
        elif etat == State.PRIMARY_STATE_INACTIVE:
            self.activer(numero)
        elif etat == State.PRIMARY_STATE_UNCONFIGURED:
            self.transition(Transition.TRANSITION_CONFIGURE,
                            lambda ok: ok and self.activer(numero))

    def activer(self, numero):
        """Active le planificateur configuré ; suivi fini entre-temps : le vide."""
        if numero != self.numero:
            self.transition(Transition.TRANSITION_CLEANUP)
            return
        self.transition(Transition.TRANSITION_ACTIVATE,
                        lambda ok: self.planificateur_active(ok, numero))

    def planificateur_active(self, ok, numero):
        if numero == self.numero:
            self.pret = ok
        elif ok:
            self.eteindre()         # suivi fini pendant l'activation

    def eteindre(self):
        """Désactivé puis vidé : il ne calcule plus et rend sa mémoire (carte de 10 m)."""
        self.transition(Transition.TRANSITION_DEACTIVATE,
                        lambda ok: ok and self.transition(Transition.TRANSITION_CLEANUP))

    def transition(self, numero, rappel=None):
        requete = ChangeState.Request()
        requete.transition.id = numero
        self.appeler(self.change_planif, requete,
                     lambda r: rappel and rappel(r is not None and r.success))
        return True

    def reglage_lu(self, i, reponse, numero):
        """Valeur d'avant le suivi gardée, puis celle du suivi écrite (lue d'abord : une
        liste n'est changée qu'à sa case). Suivi déjà fini : rien n'a changé, rien à faire."""
        if reponse is None or not reponse.values or numero != self.numero:
            return
        avant, (_, _, suivi, case) = reponse.values[0], REGLAGES[i]
        self.avant[i] = avant
        if case is None:
            valeur = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=suivi)
        else:
            liste = list(avant.double_array_value)
            liste[case] = suivi
            valeur = ParameterValue(type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                                    double_array_value=liste)
        self.regler(i, valeur)

    def regler(self, i, valeur):
        self.appeler(self.reglages[i][1], SetParameters.Request(
            parameters=[Parameter(name=REGLAGES[i][1], value=valeur)]), lambda r: None)

    def appeler(self, client, requete, rappel):
        """Appel de service sans attendre ; rappel(None) si le service est absent."""
        if not client.service_is_ready():
            rappel(None)
            return
        client.call_async(requete).add_done_callback(lambda futur: rappel(futur.result()))

    # --- Ce que voit le regard -----------------------------------------------------------
    def recevoir_cible(self, message):
        try:
            cible = json.loads(message.data)
        except ValueError:
            return
        # Même contrôle que argos_vision/cible.lire (argos_mission n'en dépend pas).
        if (isinstance(cible, dict) and cible.get('mode') in MODES
                and isinstance(cible.get('t'), (int, float))):
            self.cible, self.heure_cible = cible, time.time()

    def designer(self, texte):
        """Au regard : numéro de la personne choisie, ou RECOMMENCER (en choisir une autre)."""
        self.pub_designer.publish(String(data=str(texte)))

    def heure(self):
        """Horloge du regard (time.time, la même sur le robot)."""
        return time.time()

    # --- Le robot : où il est, ce que voit le LiDAR -------------------------------------
    def pose(self):
        """(x, y, cap) du robot dans odom, ou None."""
        return self.noeud.odom

    def points(self):
        """Points vus par le LiDAR, dans odom (n x 2) ; décodés seulement quand on les demande."""
        brut, pose = self.noeud.scan_brut, self.noeud.odom
        if brut is None or pose is None:
            return None
        scan = deserialize_message(brut, LaserScan)
        portees = np.array(scan.ranges)
        angles = scan.angle_min + np.arange(len(portees)) * scan.angle_increment
        ok = np.isfinite(portees) & (portees > scan.range_min)
        lx, ly, lcap = self.noeud.lidar               # LiDAR sur le robot (base_link)
        bx = lx + portees[ok] * np.cos(angles[ok] + lcap)
        by = ly + portees[ok] * np.sin(angles[ok] + lcap)
        x, y, cap = pose
        c, s = math.cos(cap), math.sin(cap)
        return np.column_stack([x + c * bx - s * by, y + s * bx + c * by])

    # --- Conduite -----------------------------------------------------------------------
    def en_route(self):
        return self.trajet is not None or self.envoye

    def calcul_en_cours(self):
        return self.calcul

    def suivre(self, points):
        """Donne (ou remplace) le chemin (liste de (x, y, cap) en odom) au contrôleur."""
        if not points or not self.actif:
            return
        chemin = Path()
        chemin.header.frame_id = 'odom'
        chemin.header.stamp = self.noeud.get_clock().now().to_msg()
        for x, y, cap in points:
            p = PoseStamped(header=chemin.header)
            p.pose.position.x, p.pose.position.y = float(x), float(y)
            p.pose.orientation.z, p.pose.orientation.w = math.sin(cap / 2), math.cos(cap / 2)
            chemin.poses.append(p)
        if not self.controleur.server_is_ready():
            return
        session, self.envoye = self.session, True
        self.controleur.send_goal_async(FollowPath.Goal(
            path=chemin, controller_id='FollowPath', goal_checker_id='general_goal_checker',
            progress_checker_id='progress_checker')).add_done_callback(
                lambda futur: self.trajet_accepte(futur, session))

    def trajet_accepte(self, futur, session):
        poignee = futur.result()
        if poignee is None or not poignee.accepted:
            if session == self.session:
                self.envoye = False
            return
        if session != self.session:             # arrêté entre-temps : on l'annule aussitôt
            poignee.cancel_goal_async()
            return
        self.envoye, self.trajet = False, poignee
        poignee.get_result_async().add_done_callback(lambda r: self.trajet_fini(poignee))

    def trajet_fini(self, poignee):
        if self.trajet is poignee:              # remplacé par un plus récent : rien à faire
            self.trajet = None

    def planifier(self, but, rappel):
        """Demande un chemin jusqu'à but (x, y) ; rappel(liste de (x, y)) s'il en trouve un."""
        if not self.pret or self.calcul or not self.planificateur.server_is_ready():
            return False
        requete = ComputePathToPose.Goal(planner_id='GridBased', use_start=False)
        requete.goal.header.frame_id = 'odom'
        requete.goal.pose.position.x, requete.goal.pose.position.y = map(float, but)
        requete.goal.pose.orientation.w = 1.0
        session, self.calcul = self.session, True
        self.planificateur.send_goal_async(requete).add_done_callback(
            lambda futur: self.calcul_accepte(futur, session, rappel))
        return True

    def calcul_accepte(self, futur, session, rappel):
        poignee = futur.result()
        if poignee is None or not poignee.accepted:
            self.calcul = False
            return
        poignee.get_result_async().add_done_callback(
            lambda r: self.calcule(r.result(), session, rappel))

    def calcule(self, reponse, session, rappel):
        self.calcul = False
        if session != self.session or not self.actif or reponse is None:
            return                              # demandé avant un arrêt : ignoré
        poses = reponse.result.path.poses
        if poses:
            rappel([(p.pose.position.x, p.pose.position.y) for p in poses])

    def tourner(self, rotation):
        """Rotation sur place (rad/s), à répéter : le lisseur s'arrête seul sans ordre."""
        self.annuler_trajet()
        ordre = Twist()
        ordre.angular.z = float(rotation)
        self.pub_vitesse.publish(ordre)

    def freiner(self):
        """Arrêt : nouvelle session (réponses en retard ignorées), trajet annulé, vitesse 0."""
        self.annuler_trajet()
        self.arreter_roues()

    def annuler_trajet(self):
        self.session += 1
        self.envoye = False
        if self.trajet is not None:
            self.trajet.cancel_goal_async()
            self.trajet = None

    def arreter_roues(self):
        self.pub_vitesse.publish(Twist())
