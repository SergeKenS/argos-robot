"""Nœud « camera » : diffuse l'image de la tête à la page web (flux MJPEG).

Sobre, car le robot roule sur batterie (mesures : essais/tourelle/README.md,
« Diffusion de l'image ») :
  - la caméra n'est ouverte que tant que quelqu'un regarde (puis DELAI_FERMETURE s,
    pour qu'une page rechargée retrouve l'image tout de suite) ;
  - ses images JPEG partent telles quelles, ni décodées ni recompressées
    (0,6 % d'un cœur, contre 11 % en recompressant) ;
  - « images_par_seconde » sont envoyées. En 1280 x 720, la caméra n'en propose
    que 60 par seconde : les autres sont jetées, ce qui ne coûte presque rien.

L'image ne passe pas par ROS (rosbridge est lent avec de gros messages) : la page
la lit directement sur http://<adresse du robot>:<port>/flux.

Usage :
  ros2 run argos_base camera
  (paramètres : peripherique, largeur, hauteur, images_par_seconde, port,
   frequence_secteur, cadence_fixe ; valeurs par défaut ci-dessous, mesurées sur
   le robot)
"""
import fcntl
import os
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

# Caméra de la tête, nommée par son modèle USB : le nom ne change pas d'un démarrage
# à l'autre, contrairement à /dev/video0.
PERIPHERIQUE = '/dev/v4l/by-id/usb-HD_Camera_Manufacturer_USB_2.0_Camera-video-index0'

# Plus personne ne regarde depuis ce temps (s) : la caméra est fermée.
DELAI_FERMETURE = 2.0

# Filtre anti-scintillement des lampes : la caméra est réglée sur 50 Hz (Europe),
# le courant est à 60 Hz au Canada. Réglage par l'appel système VIDIOC_S_CTRL de
# Linux, sur le contrôle V4L2_CID_POWER_LINE_FREQUENCY (1 = 50 Hz, 2 = 60 Hz).
VIDIOC_S_CTRL = 0xC008561C
CID_FREQUENCE_SECTEUR = 0x00980918
VALEURS_SECTEUR = {50: 1, 60: 2}

# Dans la pénombre, la caméra ralentit d'elle-même pour allonger son temps de pose
# (V4L2_CID_EXPOSURE_AUTO_PRIORITY, « exposure_dynamic_framerate » pour v4l2-ctl,
# trouvé à 1 sur le robot) : l'image devient floue dès que le robot tourne, et la
# reconnaissance de la personne s'effondre. À 0, la cadence est tenue : pose courte.
CID_CADENCE_VARIABLE = 0x009A0903


def regler_controle(peripherique, controle, valeur):
    """Règle un contrôle V4L2 de la caméra ; False si impossible."""
    try:
        descripteur = os.open(peripherique, os.O_RDWR)
        try:
            fcntl.ioctl(descripteur, VIDIOC_S_CTRL, struct.pack('Ii', controle, valeur))
        finally:
            os.close(descripteur)
        return True
    except OSError:
        return False


def regler_frequence_secteur(peripherique, hertz):
    """Règle le filtre anti-scintillement (50 ou 60 Hz) ; False si impossible."""
    return hertz in VALEURS_SECTEUR and regler_controle(
        peripherique, CID_FREQUENCE_SECTEUR, VALEURS_SECTEUR[hertz])


def nom_format(capture):
    """Format choisi par la caméra, en 4 lettres (ex. « MJPG »)."""
    code = int(capture.get(cv2.CAP_PROP_FOURCC))
    return ''.join(chr((code >> 8 * i) & 0xFF) for i in range(4))


class FluxCamera:
    """Serveur MJPEG qui n'ouvre la caméra que pendant qu'on la regarde.

    Sans ROS : « journal(texte, niveau) » reçoit les messages ; « ouvrir() »
    peut être remplacé (essais sans caméra).
    """

    def __init__(self, peripherique, largeur, hauteur, images_par_seconde, port,
                 frequence_secteur=60, cadence_fixe=True, journal=print, ouvrir=None):
        self.peripherique = peripherique
        self.taille = (largeur, hauteur)
        self.intervalle = 1 / images_par_seconde
        self.frequence_secteur = frequence_secteur
        self.cadence_fixe = cadence_fixe
        self.journal = journal
        self.ouvrir = ouvrir or self._ouvrir_camera
        self.condition = threading.Condition()   # protège tout ce qui suit
        self.jpeg, self.numero = None, 0         # dernière image et son numéro
        self.spectateurs = 0
        self.heure_depart = 0.0                  # départ du dernier spectateur
        self.fil = None                          # fil qui lit la caméra, None si fermée
        self.actif = True

        flux = self

        class Requete(BaseHTTPRequestHandler):
            # Spectateur disparu sans fermer la connexion (Wi-Fi perdu, téléphone en
            # veille) : l'envoi échoue au bout de 5 s au lieu d'environ 15 min, et la
            # caméra peut se fermer.
            timeout = 5

            def do_GET(self):
                # Le chemin peut porter un paramètre (ex. /flux?t=123, contre le cache)
                if self.path.split('?')[0] == '/flux':
                    flux.envoyer(self)
                else:
                    self.send_error(404)

            def log_message(self, *arguments):
                pass  # pas une ligne dans le terminal à chaque requête

        self.serveur = ThreadingHTTPServer(('', port), Requete)
        self.serveur.daemon_threads = True
        threading.Thread(target=self.serveur.serve_forever, daemon=True).start()

    # ----- Caméra -----
    def _ouvrir_camera(self):
        """Ouvre la caméra en JPEG, sans décoder ses images ; None si impossible."""
        capture = cv2.VideoCapture(self.peripherique, cv2.CAP_V4L2)
        if not capture.isOpened():
            return None
        capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, self.taille[0])
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.taille[1])
        capture.set(cv2.CAP_PROP_CONVERT_RGB, 0)   # garder le JPEG brut
        format_recu = nom_format(capture)
        taille = (int(capture.get(cv2.CAP_PROP_FRAME_WIDTH)),
                  int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        if format_recu != 'MJPG':
            # Sans JPEG, on enverrait des images brutes que le navigateur ne sait pas lire
            self.journal(f'Caméra : format {format_recu} au lieu de MJPG', 'erreur')
            capture.release()
            return None
        if not regler_frequence_secteur(self.peripherique, self.frequence_secteur):
            self.journal('Caméra : filtre anti-scintillement non réglé', 'avertissement')
        if not regler_controle(self.peripherique, CID_CADENCE_VARIABLE,
                               0 if self.cadence_fixe else 1):
            self.journal('Caméra : cadence (pose dans la pénombre) non réglée', 'avertissement')
        self.journal(f'Caméra ouverte : {taille[0]} x {taille[1]}, JPEG, '
                     f'{1 / self.intervalle:.0f} images/s envoyées.')
        return capture

    def _lire(self):
        """Lit la caméra tant que quelqu'un regarde ; garde une image sur quelques-unes."""
        capture = None
        prochaine = 0.0   # heure du prochain envoi
        echecs = 0        # ouvertures ratées d'affilée
        try:
            while self.actif:
                with self.condition:
                    if (self.spectateurs == 0
                            and time.monotonic() - self.heure_depart > DELAI_FERMETURE):
                        # Caméra libérée AVANT d'annoncer la fin du fil : un spectateur
                        # qui arrive maintenant lance un nouveau fil qui la trouve libre.
                        if capture is not None:
                            capture.release()
                            capture = None
                            self.journal('Caméra fermée : plus personne ne regarde.')
                        self.fil = None
                        return
                if capture is None:
                    capture = self.ouvrir()
                    if capture is None:
                        echecs += 1
                        if echecs == 1:
                            self.journal(f'Caméra introuvable ou occupée ({self.peripherique}) ; '
                                         'nouvel essai chaque seconde.', 'avertissement')
                        time.sleep(1.0)
                        continue
                    echecs = 0
                ok, image = capture.read()
                if not ok:
                    self.journal('Caméra : plus d\'image, réouverture', 'avertissement')
                    capture.release()
                    capture = None
                    continue
                maintenant = time.monotonic()
                # Image en trop : jetée. Tolérance de 8 ms (une demi-image de la caméra) :
                # sans elle, l'irrégularité de la caméra fait tomber à environ 13 images/s.
                if maintenant < prochaine - 0.008:
                    continue
                # Cadence moyenne tenue même si la caméra ralentit (pièce sombre)
                prochaine = max(prochaine + self.intervalle, maintenant - self.intervalle)
                with self.condition:
                    self.jpeg, self.numero = image.tobytes(), self.numero + 1
                    self.condition.notify_all()
        finally:
            if capture is not None:
                capture.release()
                self.journal('Caméra fermée.')
            # Sortie sur une erreur imprévue : sans cela, aucun fil ne serait relancé
            # et l'image ne reviendrait qu'en redémarrant le nœud.
            with self.condition:
                if self.fil is threading.current_thread():
                    self.fil = None

    # ----- Spectateurs -----
    def envoyer(self, requete):
        """Envoie les images à un spectateur, jusqu'à ce qu'il ferme la page."""
        requete.send_response(200)
        requete.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=image')
        requete.send_header('Cache-Control', 'no-cache')
        # La page est servie par un autre port (8080) : sans cet en-tête, Chrome
        # refuse d'afficher le flux (problème 1 de essais/appli/README.md).
        requete.send_header('Access-Control-Allow-Origin', '*')
        requete.end_headers()
        with self.condition:
            self.spectateurs += 1
            vu = self.numero   # attendre une image neuve, pas la dernière d'avant
            if self.fil is None:
                self.fil = threading.Thread(target=self._lire, daemon=True)
                self.fil.start()
        try:
            while self.actif:
                with self.condition:
                    self.condition.wait_for(lambda: self.numero != vu or not self.actif, timeout=1)
                    if self.numero == vu:
                        continue
                    jpeg, vu = self.jpeg, self.numero
                requete.wfile.write(b'--image\r\nContent-Type: image/jpeg\r\n'
                                    b'Content-Length: ' + str(len(jpeg)).encode() + b'\r\n\r\n')
                requete.wfile.write(jpeg + b'\r\n')
        except OSError:
            pass  # spectateur parti (page fermée, connexion coupée ou muette)
        finally:
            with self.condition:
                self.spectateurs -= 1
                self.heure_depart = time.monotonic()

    def fermer(self):
        """Arrête le serveur, libère les spectateurs et la caméra."""
        with self.condition:
            self.actif = False
            self.condition.notify_all()
            fil = self.fil
        self.serveur.shutdown()
        self.serveur.server_close()
        if fil is not None:
            fil.join(timeout=2)


class Camera(Node):
    """Lit ses paramètres et lance le flux ; les messages vont au journal de ROS."""

    def __init__(self):
        super().__init__('camera')
        p = self.declare_parameter
        port = p('port', 8081).value
        try:
            self.flux = FluxCamera(
                peripherique=p('peripherique', PERIPHERIQUE).value,
                largeur=p('largeur', 1280).value,
                hauteur=p('hauteur', 720).value,
                images_par_seconde=p('images_par_seconde', 15).value,
                port=port,
                frequence_secteur=p('frequence_secteur', 60).value,
                cadence_fixe=p('cadence_fixe', True).value,
                journal=self.journal)
        except OSError as erreur:
            self.journal(f'Port {port} indisponible ({erreur.strerror}) : un autre '
                         'programme diffuse-t-il déjà la caméra ?', 'erreur')
            raise SystemExit(1)
        self.journal(f'Flux prêt sur le port {port} (/flux) ; caméra fermée tant '
                     'que personne ne regarde.')

    def journal(self, texte, niveau='info'):
        journal = self.get_logger()
        {'info': journal.info, 'avertissement': journal.warning,
         'erreur': journal.error}[niveau](texte)

    def fermer(self):
        self.flux.fermer()


def main():
    rclpy.init()
    noeud = None
    try:
        noeud = Camera()
        rclpy.spin(noeud)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if noeud is not None:
            noeud.fermer()
            noeud.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
