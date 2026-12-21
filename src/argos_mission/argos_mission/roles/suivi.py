"""Rôle Suivi : le robot suit une personne, n'importe où (ni carte ni placement).

Entrée : « suivre » ; sortie : « repos » (STOP de la page) ou un autre rôle. État publié :
« SUIVI choix » puis « SUIVI » ; le premier mot réveille le nœud « regard » (argos_vision),
qui garde la personne au centre de l'image avec la tête et publie où elle est
(/argos/regard/cible).

Choix de la personne (étape 7e) : le regard montre les personnes vues, numérotées ; la page
les affiche sur l'image et on touche la bonne : « choisir <numéro> ». Le robot ne roule pas
avant. « suivre » pendant un suivi : en choisir une autre. Personne choisi en CHOIX_MAX s :
fin du suivi. Ce rôle décide où aller (competences/suivre.py) toutes les 0,2 s, et
Nav2 sans carte conduit (competences/nav_libre.py, prêté par le répartiteur).

Le robot est autonome : une fois lancé, le suivi ne dépend pas de la page. La personne est
le signe de présence : le robot ne roule que vers elle, s'arrête quand elle s'arrête ou au
moindre doute. Le suivi s'arrête seul, robot freiné, si :
  - la personne est perdue de vue (recherche finie) ;
  - le regard se tait (DEMARRAGE s au départ, MUET s ensuite ; dès SILENCE s : freiné) ;
  - le regard est en panne (ncnn ou modèle absent).
Après un suivi, le robot a bougé : AMCL suit le mouvement si le robot était placé, mais
vérifier sa position sur la carte avant un trajet du Service.
"""
from argos_mission.competences.suivre import (CHARGEMENT, CHOIX, DEMARRAGE, PANNE,
                                              RECOMMENCER, SILENCE, Suivre, couper)
from argos_mission.roles import Role

DECISION = 0.2          # s entre deux décisions (comme l'essai 3)
MUET = 3.0              # s sans message du regard : fin du suivi
REPLANIFIER = 1.0       # s au moins entre deux chemins demandés au planificateur
ROTATION = 0.5          # rad/s pour chercher et pivoter (essai 3)
CHOIX_MAX = 60.0        # s pour choisir la personne sur la page, puis fin du suivi


class Suivi(Role):
    """Suit la personne vue par le regard ; s'arrête au moindre doute."""

    nom = 'Suivi'
    commandes = ('suivre', 'choisir')
    entrees = ('suivre',)

    def __init__(self, robot):
        """Au départ : aucun suivi en cours."""
        super().__init__(robot)
        self.actif = False
        self.fini = True
        self.decision = Suivre()
        self.debut = self.heure_decision = self.heure_plan = 0.0
        self.phase = None           # dernière action faite (pour ne pas la répéter)
        self.debut_choix = None     # depuis quand on attend que la personne soit choisie

    def entrer(self):
        self.robot.annuler()        # un trajet du Service s'arrête
        self.robot.nav_libre.demarrer()
        self.actif, self.fini = True, False
        self.decision = Suivre()
        self.debut = self.robot.nav_libre.heure()
        self.heure_decision = self.heure_plan = 0.0
        self.phase = None
        self.debut_choix = self.debut
        self.robot.signaler('info', 'Suivi : choisissez sur la page la personne à suivre.')
        return True

    def commande(self, mots):
        """« suivre » : en choisir une autre ; « choisir <numéro> » : la personne à suivre."""
        nav = self.robot.nav_libre
        if mots[0] == 'suivre':
            if self.en_choix():
                return                  # entrée tout juste faite, ou déjà en train de choisir
            self.agir('freiner')
            self.decision = Suivre()
            nav.designer(RECOMMENCER)
            self.debut_choix = nav.heure()
            self.robot.signaler('info', 'Suivi : choisissez la personne à suivre.')
        elif len(mots) != 2 or not mots[1].isdigit():
            self.robot.signaler('avertissement', 'Choisir : « choisir <numéro> ».')
        elif not self.en_choix():
            self.robot.signaler('avertissement',
                                'Personne déjà suivie : « Changer de personne » d\'abord.')
        else:
            nav.designer(int(mots[1]))
            self.robot.signaler('info', 'Suivi : personne choisie, je la suis.')

    def en_choix(self):
        """Vrai tant qu'aucune personne n'est désignée (le regard le dit)."""
        cible = self.robot.nav_libre.cible
        return cible is None or cible['mode'] in (CHARGEMENT, CHOIX)

    def tic(self):
        nav = self.robot.nav_libre
        t = nav.heure()
        if self.fini or t - self.heure_decision < DECISION:
            return
        self.heure_decision = t
        fin = self.surveiller(t)
        if fin:
            self.terminer(*fin)
            return
        cible, pose = nav.cible, nav.pose()
        if self.en_choix():
            if self.debut_choix is None:
                self.debut_choix = t
            self.agir('freiner')    # personne n'est choisi : on ne roule pas
            return
        self.debut_choix = None
        if pose is None or t - nav.heure_cible > SILENCE:
            self.agir('freiner')    # regard en retard, odométrie absente
            return
        action = self.decision.decider(t, cible, pose, nav.points(), nav.en_route())
        if action is not None:
            self.agir(*action)

    def surveiller(self, t):
        """(niveau, texte) si le suivi doit finir, sinon None."""
        nav = self.robot.nav_libre
        if nav.cible is None:
            if t - self.debut > DEMARRAGE:
                return 'erreur', 'Suivi arrêté : le regard ne répond pas (nœud lancé ?).'
        elif t - nav.heure_cible > MUET:
            return 'erreur', 'Suivi arrêté : le regard ne répond plus.'
        elif nav.cible['mode'] == PANNE:
            return 'erreur', 'Suivi arrêté : regard en panne (détail dans le journal).'
        if self.debut_choix is not None and t - self.debut_choix > CHOIX_MAX:
            return 'avertissement', 'Suivi arrêté : personne n\'a été choisi.'
        return None

    def agir(self, action, *details):
        """Fait l'action décidée ; les arrêts et messages seulement quand elle change."""
        nav = self.robot.nav_libre
        precedente, self.phase = self.phase, action
        if action in ('droit', 'reculer'):
            nav.suivre(details[0])
            if action == 'reculer' and precedente != 'reculer':
                self.robot.signaler('info', 'Suivi : trop près, je recule.')
        elif action == 'planifier':
            but, garde = details
            if not nav.pret:
                self.phase = 'freiner'          # planificateur pas encore actif
                if precedente != 'freiner':
                    nav.freiner()
            elif nav.heure() - self.heure_plan >= REPLANIFIER and nav.planifier(
                    but, lambda chemin: self.chemin_calcule(chemin, but, garde)):
                self.heure_plan = nav.heure()
        elif action in ('chercher', 'pivoter'):
            nav.tourner(ROTATION * details[0])
            if action == 'chercher' and precedente != 'chercher':
                self.robot.signaler('info', 'Suivi : je ne la vois plus, je la cherche.')
        elif action == 'arreter' and details[0] == 'perdue':
            self.terminer('avertissement', 'Suivi arrêté : personne perdue de vue.')
        elif action == 'arreter' and details[0] == 'coincé':
            if precedente != 'coince':
                nav.freiner()
                self.robot.signaler('avertissement',
                                    'Suivi : trop près et pas de place pour reculer.')
            self.phase = 'coince'
        else:                                   # 'freiner', ou 'arreter' (près, doute)
            self.phase = 'freiner'
            if precedente != 'freiner':
                nav.freiner()

    def chemin_calcule(self, chemin, but, garde):
        """Chemin du planificateur : suivi seulement s'il est encore voulu."""
        if self.actif and self.phase == 'planifier':
            self.robot.nav_libre.suivre(couper(chemin, but, garde))

    def terminer(self, niveau, texte):
        self.robot.signaler(niveau, texte)
        self.fini = True            # le répartiteur appelle sortir() et repasse au REPOS

    def sortir(self):
        if self.actif:
            self.robot.nav_libre.arreter()
            self.robot.signaler('info', 'Suivi terminé : vérifier la position du robot '
                                'sur la carte avant un trajet du Service.')
        self.actif, self.fini = False, True

    def etat(self):
        if self.fini:
            return None
        return 'SUIVI choix' if self.en_choix() else 'SUIVI'
