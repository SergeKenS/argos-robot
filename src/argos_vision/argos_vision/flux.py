"""Images de la caméra, datées, lues dans le flux du nœud « camera » (sans ROS).

Repris de essais/suivi_personne/regard/flux.py. Pas de topic image : le nœud « camera »
envoie déjà du JPEG (pour la page), rien n'est décodé ni réencodé en route.

La caméra n'a qu'un propriétaire, le nœud « camera » : la page continue de marcher pendant
le suivi. Ce fichier garde seulement la dernière image, avec l'heure de sa réception.
"""
import threading
import time
import urllib.request

FLUX = 'http://127.0.0.1:8081/flux'


class Flux:
    """Lit le flux dans un fil à part ; la caméra reste ouverte tant qu'il n'est pas fermé."""

    def __init__(self, adresse=FLUX):
        self.adresse = adresse
        self.condition = threading.Condition()
        self.image, self.numero, self.actif = None, 0, True
        self.fil = threading.Thread(target=self._lire, daemon=True)
        self.fil.start()

    def _lire(self):
        while self.actif:
            try:
                with urllib.request.urlopen(self.adresse, timeout=5) as flux:
                    while self.actif:
                        ligne = flux.readline()
                        if not ligne:
                            break
                        if not ligne.lower().startswith(b'content-length:'):
                            continue
                        flux.readline()                     # ligne vide avant l'image
                        jpeg = flux.read(int(ligne.split(b':')[1]))
                        with self.condition:
                            self.image, self.numero = (time.time(), jpeg), self.numero + 1
                            self.condition.notify()
            except (OSError, ValueError):
                time.sleep(0.5)                             # nœud redémarré : on insiste

    def suivante(self, vue, attente=1.0):
        """Image plus récente que « vue » : (numéro, heure, jpeg), ou None."""
        with self.condition:
            if not self.condition.wait_for(lambda: self.numero != vue, timeout=attente):
                return None
            return (self.numero, *self.image)

    def fermer(self):
        """Sans attendre : le fil de lecture s'arrête à la prochaine ligne reçue."""
        self.actif = False
