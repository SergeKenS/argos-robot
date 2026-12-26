"""Liaison avec l'ESP32 de la tête (croquis firmware/tourelle/suivi_fluide/).

Protocole, vérifié aux essais (essais/tourelle/README.md) : 115 200 bauds, texte.
  envoyé : « bas,haut\\n »         angles visés des deux servos, en degrés
  reçu   : « P,temps_ms,bas,haut » position annoncée pendant le mouvement
  envoyé : « R,1\\n » ou « R,0\\n » relâche les servos (veille) ou les reprend
  envoyé : « Q,0\\n »              sonde : le croquis répond « Réglages : ... » sans
                                   rien changer (lettre inconnue de traiterLigne)
Au repos, l'ESP32 se tait : la sonde permet de savoir s'il est toujours là.
L'ESP32 fait lui-même le mouvement en douceur (profil de vitesse). Chaque ordre
remplace le précédent (signal MCPWM, jusqu'à 500 ordres/s) ; le nœud n'en envoie
qu'un par tour de boucle.
L'ouverture du port le redémarre : environ 2 s avant qu'il obéisse.

Ce fichier ne dépend pas de ROS : il se teste seul (test/test_liaison_tourelle.py).
"""
import threading
import time

import serial
from serial.tools import list_ports

# Puce USB de l'ESP32 : CH340, 1a86:7523 (la carte moteurs est 1a86:7522, même fabricant)
VID, PID = 0x1A86, 0x7523

# L'ouverture du port redémarre l'ESP32 : ordres ignorés pendant ce temps (s).
DEMARRAGE = 2.0

# Une écriture qui ne passe pas en ce temps (s) : l'ESP32 ne lit plus, la liaison
# est déclarée perdue (le nœud redémarre) au lieu de figer le nœud sans fin.
DELAI_ECRITURE = 0.5

# Sonde : ligne sans effet sur la tête, à laquelle le croquis répond toujours.
SONDE = b'Q,0\n'


def trouver_port():
    """Port série de l'ESP32 (ex. /dev/ttyUSB2), reconnu à sa puce USB ; None si absent."""
    for port in list_ports.comports():
        if port.vid == VID and port.pid == PID:
            return port.device
    return None


def lire_position(ligne):
    """« P,temps_ms,bas,haut » → (bas, haut) en degrés ; toute autre ligne → None."""
    morceaux = ligne.strip().split(',')
    if len(morceaux) != 4 or morceaux[0] != 'P':
        return None
    try:
        return float(morceaux[2]), float(morceaux[3])
    except ValueError:
        return None   # ligne abîmée


class LiaisonTourelle:
    """Envoie les angles visés à l'ESP32 et garde la dernière position annoncée.

    Un fil d'exécution à part lit l'ESP32 sans arrêt : la position est toujours à
    jour, sans jamais attendre.
    """

    def __init__(self, port, liaison=None, demarrage=DEMARRAGE):
        """Ouvre le port (ou utilise « liaison », pour les tests) et lance la lecture."""
        if liaison is None:
            # Lecture bloquante jusqu'à 0,5 s : le fil ne se réveille que 2 fois par
            # seconde au repos (les positions, elles, arrivent sans attendre).
            liaison = serial.Serial(port, 115200, timeout=0.5, write_timeout=DELAI_ECRITURE)
        self.liaison = liaison
        self.verrou = threading.Lock()
        self.position = None   # dernière position annoncée (bas, haut), None au départ
        self.heure_ligne = None   # heure (time.monotonic) de la dernière ligne reçue
        self.perdue = False    # port perdu (ESP32 débranché) : le nœud doit redémarrer
        self.actif = True
        self.fil = threading.Thread(target=self._ecouter, daemon=True)
        self.fil.start()
        time.sleep(demarrage)

    def viser(self, bas, haut):
        """Demande à la tête d'aller à ces angles (degrés, servo du bas et du haut)."""
        self._ecrire(f'{bas:.2f},{haut:.2f}\n'.encode())

    def relacher(self, oui):
        """Relâche les servos (plus d'impulsions : ils ne forcent plus) ou les reprend.

        Une cible (viser) les reprend aussi. Sert à la veille du robot (batterie).
        """
        self._ecrire(b'R,1\n' if oui else b'R,0\n')

    def sonder(self):
        """Demande à l'ESP32 de répondre (voir SONDE), sans bouger la tête."""
        self._ecrire(SONDE)

    def _ecrire(self, octets):
        try:
            self.liaison.write(octets)
        except (serial.SerialException, OSError):
            # Comprend serial.SerialTimeoutException (écriture bloquée DELAI_ECRITURE s).
            self.perdue = True

    def derniere_ligne(self):
        """Heure (time.monotonic) de la dernière ligne reçue de l'ESP32, ou None."""
        with self.verrou:
            return self.heure_ligne

    def derniere_position(self):
        """Dernière position annoncée (bas, haut), ou None si rien encore."""
        with self.verrou:
            return self.position

    def _ecouter(self):
        tampon = b''
        while self.actif:
            try:
                # Ce qui est déjà là, sans attendre plus : read(256) attendait 256 octets,
                # la position arrivait alors par paquets, avec jusqu'à 0,2 s de retard.
                tampon += self.liaison.read(max(1, self.liaison.in_waiting))
            except (serial.SerialException, OSError):
                self.perdue = True   # ESP32 débranché : inutile d'insister sur un port mort
                return
            while b'\n' in tampon:
                ligne, tampon = tampon.split(b'\n', 1)
                position = lire_position(ligne.decode(errors='replace'))
                with self.verrou:
                    self.heure_ligne = time.monotonic()   # toute ligne prouve que l'ESP32 vit
                    if position is not None:
                        self.position = position

    def fermer(self):
        """Arrête la lecture et ferme le port."""
        self.actif = False
        self.fil.join(timeout=1)
        try:
            self.liaison.close()
        except (serial.SerialException, OSError):
            pass
