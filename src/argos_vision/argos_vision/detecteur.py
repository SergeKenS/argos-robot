"""Cherche les personnes dans une image (YOLO26n, moteur NCNN), sans ROS.

Repris de essais/suivi_personne/vitesse_detection.py (essai 2 : 10 images/s sur le Pi en
256x448, 2 cœurs). ncnn n'est importé qu'à la création : les tests tournent sans lui.
"""
import os

from argos_vision.geometrie import HAUTEUR, LARGEUR
import cv2
import numpy as np

GRIS = (114, 114, 114)           # couleur des bandes ajoutées, comme à l'entraînement
RECOUVREMENT = 0.45              # deux cadres qui se recouvrent plus : même personne


class Detecteur:
    """Cherche des personnes dans une image JPEG de 1280 x 720."""

    def __init__(self, dossier, coeurs, seuil):
        hauteur, largeur = os.path.basename(os.path.normpath(dossier)).split('_')[-1].split('x')
        self.hauteur, self.largeur = int(hauteur), int(largeur)
        self.seuil = seuil
        import ncnn                         # absent : ImportError, signalé par le nœud
        self.ncnn = ncnn
        self.reseau = ncnn.Net()
        self.reseau.opt.num_threads = coeurs
        # Par défaut, les cœurs tournent à vide 20 ms après chaque calcul : batterie.
        self.reseau.opt.openmp_blocktime = 0
        for charger, nom in ((self.reseau.load_param, 'model.ncnn.param'),
                             (self.reseau.load_model, 'model.ncnn.bin')):
            if charger(os.path.join(dossier, nom)) != 0:
                raise RuntimeError(f'Modèle illisible : {os.path.join(dossier, nom)}')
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
        entree = self.ncnn.Mat.from_pixels(image, self.ncnn.Mat.PixelType.PIXEL_BGR2RGB,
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
