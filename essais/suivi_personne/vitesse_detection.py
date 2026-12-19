"""Essai 2 : le Pi détecte-t-il une personne assez vite, et assez souvent ?

Lit la caméra de la tête, cherche les personnes (YOLO26n, moteur NCNN) et affiche, à
la fin : images/s, retard de la réponse, part des images où une personne est vue, sa
direction, la cadence de Nav2 et la température. Aucune image n'est enregistrée, rien
n'est commandé au robot.

Sur le Pi, page du robot fermée (un seul programme peut tenir la caméra) :
  source /opt/ros/jazzy/setup.bash
  ~/argos_ia/venv/bin/python vitesse_detection.py --modele 384x640 --coeurs 2

Installation : README.md. La détection (classe Detecteur) n'utilise ni ROS ni la
caméra : elle se teste sur un PC.
"""
import argparse
import math
import os
import statistics
import threading
import time

import cv2
import ncnn
import numpy as np

PERIPHERIQUE = '/dev/v4l/by-id/usb-HD_Camera_Manufacturer_USB_2.0_Camera-video-index0'
LARGEUR, HAUTEUR = 1280, 720     # format de la caméra, comme le nœud « camera »
# Focale en pixels pour 1280 de large : 7,6 px par degré mesurés en 640 de large
# (essais/tourelle), doublés. Supposé identique en 16:9, à vérifier avec le LiDAR.
FOCALE = 2 * 7.6 * 180 / math.pi
GRIS = (114, 114, 114)           # couleur des bandes ajoutées, comme à l'entraînement
RECOUVREMENT = 0.45              # deux cadres qui se recouvrent plus : même personne


class Detecteur:
    """Cherche des personnes dans une image JPEG de 1280 x 720."""

    def __init__(self, dossier, coeurs, seuil):
        hauteur, largeur = os.path.basename(os.path.normpath(dossier)).split('_')[-1].split('x')
        self.hauteur, self.largeur = int(hauteur), int(largeur)
        self.seuil = seuil
        self.reseau = ncnn.Net()
        self.reseau.opt.num_threads = coeurs
        # Par défaut, les cœurs tournent à vide 20 ms après chaque calcul : batterie.
        self.reseau.opt.openmp_blocktime = 0
        for charger, nom in ((self.reseau.load_param, 'model.ncnn.param'),
                             (self.reseau.load_model, 'model.ncnn.bin')):
            if charger(os.path.join(dossier, nom)) != 0:
                raise SystemExit(f'Modèle illisible : {os.path.join(dossier, nom)}')
        # Décoder le JPEG déjà réduit (1/2 ou 1/4) coûte moins que le réduire ensuite.
        self.lecture = (cv2.IMREAD_REDUCED_COLOR_4 if self.largeur <= LARGEUR // 4
                        else cv2.IMREAD_REDUCED_COLOR_2)

    def chercher(self, jpeg):
        """Personnes vues : liste de (x, y, largeur, hauteur, confiance), sur 1280 x 720."""
        image = cv2.imdecode(jpeg, self.lecture)
        if image is None:            # image abîmée en route
            return []
        if image.shape[1] > self.largeur:      # taille intermédiaire (ex. 256x448)
            image = cv2.resize(image, (self.largeur, self.largeur * HAUTEUR // LARGEUR),
                               interpolation=cv2.INTER_AREA)
        h, la = image.shape[:2]
        # Bandes grises en haut et en bas : le modèle veut des multiples de 32.
        haut, gauche = (self.hauteur - h) // 2, (self.largeur - la) // 2
        image = cv2.copyMakeBorder(image, haut, self.hauteur - h - haut,
                                   gauche, self.largeur - la - gauche,
                                   cv2.BORDER_CONSTANT, value=GRIS)
        entree = ncnn.Mat.from_pixels(image, ncnn.Mat.PixelType.PIXEL_BGR2RGB,
                                      self.largeur, self.hauteur)
        entree.substract_mean_normalize([], [1 / 255] * 3)
        calcul = self.reseau.create_extractor()
        calcul.input('in0', entree)
        # 84 lignes : centre x, centre y, largeur, hauteur, puis 80 confiances (0 = personne).
        sortie = np.array(calcul.extract('out0')[1])
        garde = sortie[4] >= self.seuil
        cx, cy, lc, hc = sortie[:4, garde]
        confiances = sortie[4, garde]
        echelle = LARGEUR / la
        cadres = np.stack([(cx - lc / 2 - gauche) * echelle, (cy - hc / 2 - haut) * echelle,
                           lc * echelle, hc * echelle], axis=1)
        choisis = cv2.dnn.NMSBoxes(cadres.tolist(), confiances.tolist(),
                                   self.seuil, RECOUVREMENT)
        return [(*cadres[i], confiances[i]) for i in np.array(choisis, dtype=int).flatten()]


def direction(personne):
    """Angle (°) du milieu de la personne par rapport à l'axe de la caméra, gauche +."""
    return -math.degrees(math.atan2(personne[0] + personne[2] / 2 - LARGEUR / 2, FOCALE))


class Camera:
    """Garde seulement la dernière image JPEG de la caméra, avec l'heure de sa prise."""

    def __init__(self):
        self.capture = cv2.VideoCapture(PERIPHERIQUE, cv2.CAP_V4L2)
        if not self.capture.isOpened():
            raise SystemExit('Caméra occupée ou absente : fermer la page du robot.')
        self.capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, LARGEUR)
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, HAUTEUR)
        self.capture.set(cv2.CAP_PROP_CONVERT_RGB, 0)     # garder le JPEG brut
        self.nouvelle = threading.Condition()
        self.derniere, self.numero, self.actif = None, 0, True
        self.heure_linux = False     # heure de prise donnée par Linux, sinon de réception
        self.fil = threading.Thread(target=self._lire, daemon=True)
        self.fil.start()

    def _lire(self):
        while self.actif:
            ok, jpeg = self.capture.read()
            recue = time.monotonic()
            if not ok:
                time.sleep(0.01)
                continue
            prise = self.capture.get(cv2.CAP_PROP_POS_MSEC) / 1000
            self.heure_linux = 0 <= recue - prise < 1
            with self.nouvelle:
                self.derniere = (jpeg, prise if self.heure_linux else recue)
                self.numero += 1
                self.nouvelle.notify()

    def suivante(self, vue):
        """Attend une image plus récente que « vue » : (numéro, jpeg, heure) ou None."""
        with self.nouvelle:
            if not self.nouvelle.wait_for(lambda: self.numero != vue, timeout=2.0):
                return None
            return (self.numero, *self.derniere)

    def fermer(self):
        self.actif = False
        self.fil.join(timeout=2)
        self.capture.release()


class Nav2:
    """Compte les ordres de vitesse de Nav2 (/cmd_vel_nav) : il doit tenir 10 Hz."""

    def __init__(self):
        import rclpy
        from geometry_msgs.msg import Twist
        self.rclpy, self.heures = rclpy, []
        rclpy.init()
        self.noeud = rclpy.create_node('vitesse_detection')
        self.noeud.create_subscription(
            Twist, '/cmd_vel_nav', lambda _: self.heures.append(time.monotonic()), 10)
        self.actif = True
        self.fil = threading.Thread(target=self._tourner, daemon=True)
        self.fil.start()

    def _tourner(self):
        while self.actif:
            self.rclpy.spin_once(self.noeud, timeout_sec=0.2)

    def bilan(self):
        self.actif = False
        self.fil.join(timeout=2)
        self.noeud.destroy_node()
        self.rclpy.shutdown()
        # Pauses de plus de 1 s : entre deux trajets, pas un retard.
        ecarts = [b - a for a, b in zip(self.heures, self.heures[1:]) if b - a < 1]
        if not ecarts:
            return 'Nav2 : à l\'arrêt'
        return (f'Nav2 : {1 / statistics.mean(ecarts):.1f} Hz, '
                f'plus long écart {1000 * max(ecarts):.0f} ms')


def temperature():
    """Température du processeur (°C)."""
    with open('/sys/class/thermal/thermal_zone0/temp') as f:
        return int(f.read()) / 1000


def mesurer(detecteur, camera, duree, cadence):
    """Détecte pendant la durée donnée : (résultats, durée réelle, température maximale)."""
    resultats, chaud, numero = [], temperature(), 0
    debut = prochaine = time.monotonic()
    while time.monotonic() - debut < duree:
        if cadence:                  # pas de calcul inutile au-delà de la cadence voulue
            time.sleep(max(0.0, prochaine - time.monotonic()))
            prochaine = max(prochaine + 1 / cadence, time.monotonic())
        image = camera.suivante(numero)
        if image is None:
            raise SystemExit('La caméra ne donne plus d\'image.')
        numero, jpeg, prise = image
        depart = time.monotonic()
        personnes = detecteur.chercher(jpeg)
        fin = time.monotonic()
        resultats.append((fin - depart, fin - prise, personnes))
        chaud = max(chaud, temperature())
    return resultats, time.monotonic() - debut, chaud


def main():
    options = argparse.ArgumentParser(description='Vitesse de détection d\'une personne')
    options.add_argument('--modele', default='384x640', help='384x640, 256x448 ou 192x320')
    options.add_argument('--coeurs', type=int, default=2, help='cœurs du processeur (1 à 4)')
    options.add_argument('--cadence', type=float, default=10.0,
                         help='images/s voulues (0 = le plus vite possible)')
    options.add_argument('--duree', type=float, default=30.0, help='durée (s)')
    options.add_argument('--seuil', type=float, default=0.4, help='confiance minimale (0 à 1)')
    options.add_argument('--cas', default='', help='ce qui est essayé (ex. « 1 m, de dos »)')
    o = options.parse_args()

    detecteur = Detecteur(os.path.expanduser(f'~/argos_ia/modeles/yolo26n_{o.modele}'),
                          o.coeurs, o.seuil)
    camera = Camera()
    nav2 = Nav2()
    try:
        camera.suivante(0)
        time.sleep(1.0)              # la caméra règle sa lumière
        cpu = time.process_time()
        resultats, duree, chaud = mesurer(detecteur, camera, o.duree, o.cadence)
        cpu = (time.process_time() - cpu) / duree
    finally:
        camera.fermer()
        cadence_nav2 = nav2.bilan()

    calculs = [1000 * r[0] for r in resultats]
    retards = sorted(1000 * r[1] for r in resultats)
    vues = [r[2] for r in resultats if r[2]]
    print(f'--- {o.cas or "sans nom"} : {o.modele}, {o.coeurs} cœur(s)')
    print(f'{len(resultats) / duree:.1f} images/s ; calcul {statistics.median(calculs):.0f} ms ; '
          f'processeur : {cpu:.2f} cœur')
    print(f'retard de la réponse : {statistics.median(retards):.0f} ms, 95 % sous '
          f'{retards[int(0.95 * (len(retards) - 1))]:.0f} ms '
          f'(depuis la {"prise" if camera.heure_linux else "réception"} de l\'image)')
    print(f'personne vue : {100 * len(vues) / len(resultats):.0f} % des images ; '
          f'au plus {max(len(r[2]) for r in resultats)} à la fois')
    if vues:
        # La personne la plus grande à l'image : la plus proche.
        proches = [max(v, key=lambda p: p[2] * p[3]) for v in vues]
        angles = [direction(p) for p in proches]
        print(f'direction : {statistics.median(angles):+.1f}° '
              f'(de {min(angles):+.1f} à {max(angles):+.1f}, gauche +) ; '
              f'confiance {statistics.median(p[4] for p in proches):.2f} ; cadre de '
              f'{statistics.median(p[1] for p in proches):.0f} à '
              f'{statistics.median(p[1] + p[3] for p in proches):.0f} px sur {HAUTEUR} de haut')
    print(f'{cadence_nav2} ; température au plus {chaud:.0f} °C')


if __name__ == '__main__':
    main()
