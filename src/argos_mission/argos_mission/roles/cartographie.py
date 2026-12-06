"""Rôle Cartographie : dessiner une nouvelle carte, ou compléter la carte actuelle.

États publiés : « CARTOGRAPHIE » (nouvelle carte), « CARTOGRAPHIE <carte> »
(carte complétée). Le robot se promène au pilotage manuel (page web).
Elle démarre avec :
  « cartographier » : nouvelle carte, vierge
  « completer »     : reprend la carte actuelle (robot placé dessus, carte
                      enregistrée avec sa mémoire de SLAM) et l'agrandit
Tant qu'elle est active, on ne peut que la terminer :
  « enregistrer <nom> » : nouvelle carte : la sauvegarde, y place un point « base »
                          au point de départ, et repasse en navigation dessus
  « enregistrer »       : carte complétée : l'écrase (l'ancienne est gardée sous
                          <nom>_avant), ses points restent valables
  « abandonner »        : revient à la carte d'avant, sans rien sauvegarder

Le démarrage et l'arrêt de SLAM Toolbox sont des outils du robot (voir
cycle_de_vie.py) : ce fichier ne décide que de l'enchaînement.
"""
from argos_mission.roles import Role


class Cartographie(Role):
    """Création ou agrandissement d'une carte."""

    nom = 'Cartographie'
    commandes = ('cartographier', 'completer', 'enregistrer', 'abandonner')
    entrees = ('cartographier', 'completer')
    exclusive = 'Cartographie en cours : enregistrer ou abandonner.'

    def __init__(self, robot):
        """Au départ : pas de cartographie en cours."""
        super().__init__(robot)
        self.en_cours = False
        self.completee = None   # nom de la carte complétée ; None pour une nouvelle carte

    # Le démarrage dépend de la commande (cartographier ou completer) : il se fait
    # dans commande(). S'il échoue, etat() vaut None et le robot revient au repos.

    def commande(self, mots):
        action = mots[0]
        if action in self.entrees:
            if self.en_cours:
                if action == 'completer':
                    self.robot.signaler('avertissement', self.exclusive)
            elif action == 'cartographier':
                self.commencer()
            else:
                self.completer()
        elif action == 'enregistrer':
            if self.completee is not None:
                self.enregistrer_completee(mots[1:])
            elif len(mots) == 2:
                self.enregistrer(mots[1])
            else:
                self.robot.signaler('avertissement', 'Enregistrer : il manque le nom de la carte.')
        elif action == 'abandonner':
            self.abandonner()

    def commencer(self):
        if not self.robot.demarrer_slam():
            self.robot.signaler('erreur', 'Impossible de démarrer la cartographie.')
            return
        self.en_cours = True

    def completer(self):
        robot, cartes = self.robot, self.robot.cartes
        nom = cartes.actuelle
        # Position sur la carte actuelle, à prendre avant l'arrêt d'AMCL.
        position = robot.position_amcl()
        if position is None:
            robot.signaler('avertissement', 'Compléter : placer d\'abord le robot sur la carte.')
            return
        if not cartes.a_memoire(nom):
            robot.signaler('avertissement', f'La carte {nom} a été enregistrée sans mémoire '
                           'de SLAM : la refaire une fois (Cartographier) pour pouvoir '
                           'la compléter ensuite.')
            return
        if not robot.demarrer_slam():
            robot.signaler('erreur', 'Impossible de démarrer la cartographie.')
            return
        self.en_cours = True
        if not robot.relire_memoire(nom, position):
            robot.signaler('erreur', f'SLAM n\'a pas repris la carte {nom}.')
            self.abandonner()
            return
        self.completee = nom
        robot.signaler('info', f'Carte {nom} reprise : promener le robot dans les '
                       'nouvelles zones, puis Enregistrer.')

    def enregistrer(self, nom):
        robot, cartes = self.robot, self.robot.cartes
        if not cartes.nom_valide(nom):
            robot.signaler('avertissement',
                           f'Nom de carte invalide : {nom} (minuscules, chiffres, _)')
            return
        if cartes.existe(nom):
            robot.signaler('avertissement', f'La carte {nom} existe déjà : choisir un autre nom.')
            return
        if not robot.sauvegarder_carte(nom):
            # On reste en cartographie : rien n'est perdu, on peut réessayer.
            robot.signaler('erreur', f'Échec de la sauvegarde de la carte {nom}.')
            return
        self.sauver_memoire(nom)

        # Positions à retenir avant d'arrêter SLAM Toolbox.
        position, depart = robot.position_slam(), robot.depart_slam()
        self.arreter()

        # Nouvelle carte, avec un point « base » là où la cartographie a commencé.
        try:
            cartes.creer(nom, depart)
        except OSError as erreur:
            robot.signaler('erreur', f"Impossible d'écrire les points de {nom} : {erreur}")
        self.charger(nom, position, f'Carte {nom} enregistrée et chargée.')

    def enregistrer_completee(self, arguments):
        robot, nom = self.robot, self.completee
        if arguments not in ([], [nom]):
            robot.signaler('avertissement', f'Carte {nom} en cours de complément : '
                           'Enregistrer sans nom (elle sera écrasée).')
            return
        # Copie de secours d'abord : si la suite échoue, l'ancienne carte est intacte.
        try:
            copie = robot.cartes.garder_copie(nom)
        except OSError as erreur:
            robot.signaler('erreur', f'Copie de secours de {nom} impossible : {erreur}')
            return
        if not robot.sauvegarder_carte(nom):
            robot.signaler('erreur', f'Échec de la sauvegarde de la carte {nom} '
                           f'(ancienne version : {copie}).')
            return
        self.sauver_memoire(nom)

        position = robot.position_slam()
        self.arreter()
        # Mêmes points : le repère de la carte n'a pas changé.
        self.charger(nom, position, f'Carte {nom} complétée et chargée. '
                     f'Ancienne version : {copie}.')

    def sauver_memoire(self, nom):
        """Mémoire de SLAM : sans elle la carte marche, mais ne pourra pas être complétée."""
        if not self.robot.ecrire_memoire(nom):
            self.robot.signaler('avertissement', f'Mémoire de SLAM non enregistrée : la carte '
                                f'{nom} ne pourra pas être complétée.')

    def arreter(self):
        if not self.robot.arreter_slam():
            self.robot.signaler('erreur', 'Retour à la navigation incomplet : si le robot '
                                'refuse les destinations, le relancer.')
        self.en_cours = False
        self.completee = None

    def charger(self, nom, position, message):
        """Repasse en navigation sur la carte « nom », robot placé à « position »."""
        robot = self.robot
        if not robot.afficher_carte(nom):
            robot.publier_points()
            return
        # SLAM connaissait la position exacte du robot sur cette carte : on la
        # donne à la navigation, ainsi pas besoin de « Placer le robot ».
        robot.placer(position)
        robot.publier_points()
        robot.signaler('info', message)

    def abandonner(self):
        self.arreter()
        # Recharger l'ancienne carte la republie (la page et Nav2 l'affichent à nouveau).
        self.robot.afficher_carte(self.robot.cartes.actuelle)
        self.robot.signaler('info', 'Cartographie abandonnée : replacer le robot sur la carte.')

    def sortir(self):
        if self.en_cours:
            self.abandonner()

    def etat(self):
        if not self.en_cours:
            return None
        return f'CARTOGRAPHIE {self.completee}' if self.completee else 'CARTOGRAPHIE'
