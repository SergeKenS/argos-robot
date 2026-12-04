"""Charge du processeur et température du Pi, pour la santé affichée sur la page.

Deux petites lectures de fichier de Linux par appel (/proc/stat et la sonde de
température), une fois par seconde et seulement si une page regarde.
Hors Linux (robot factice sous Windows) : None, la page n'affiche rien.
Sans import ROS : se teste seul (test/test_processeur.py).
"""

STAT = '/proc/stat'
SONDE = '/sys/class/thermal/thermal_zone0/temp'


class Processeur:
    """Mesure la charge entre deux appels (comme top), et lit la température."""

    def __init__(self, stat=STAT, sonde=SONDE):
        """Chemins des fichiers lus (changés seulement par les tests)."""
        self.stat = stat
        self.sonde = sonde
        self.precedent = None        # (temps total, temps inactif) du dernier appel

    def charge(self):
        """Part du Pi entier (tous cœurs) utilisée depuis l'appel précédent, en %.

        None au premier appel (rien à comparer) ou si le fichier est illisible.
        """
        try:
            with open(self.stat) as fichier:
                # Ligne « cpu » : temps cumulés de tous les cœurs, par catégorie ;
                # 4e et 5e : inactif et attente du disque.
                temps = [int(x) for x in fichier.readline().split()[1:]]
        except (OSError, ValueError):
            return None
        if len(temps) < 5:
            return None
        total, inactif = sum(temps), temps[3] + temps[4]
        precedent, self.precedent = self.precedent, (total, inactif)
        if precedent is None or total <= precedent[0]:
            return None
        return round(100 * (1 - (inactif - precedent[1]) / (total - precedent[0])))

    def temperature(self):
        """Température du processeur en °C (entier), None si illisible."""
        try:
            with open(self.sonde) as fichier:
                return round(int(fichier.read()) / 1000)
        except (OSError, ValueError):
            return None
