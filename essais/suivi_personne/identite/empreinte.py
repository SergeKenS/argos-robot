"""Empreinte d'une personne : 512 nombres qui résument son apparence (OSNet x0,25, NCNN).

Modèle hors du dépôt, sur le robot : ~/argos_ia/modeles/osnet_x0_25 (5 ms par personne).
"""
import os

import cv2
import ncnn
import numpy as np

MODELE = os.path.expanduser('~/argos_ia/modeles/osnet_x0_25')
# Moyennes et échelles des images d'entraînement (ImageNet, rouge vert bleu)
MOYENNE = [123.675, 116.28, 103.53]
ECHELLE = [1 / 58.395, 1 / 57.12, 1 / 57.375]


class Empreinte:
    def __init__(self, dossier=MODELE):
        self.reseau = ncnn.Net()
        self.reseau.opt.num_threads = 1
        self.reseau.opt.openmp_blocktime = 0        # pas de cœur qui tourne à vide
        for charger, nom in ((self.reseau.load_param, 'osnet_x0_25.ncnn.param'),
                             (self.reseau.load_model, 'osnet_x0_25.ncnn.bin')):
            if charger(os.path.join(dossier, nom)) != 0:
                raise SystemExit(f'Modèle illisible : {os.path.join(dossier, nom)}')

    def calculer(self, image, cadre):
        """Empreinte (longueur 1) de la personne dans « cadre » (x1, y1, x2, y2)."""
        x1, y1, x2, y2 = cadre
        vignette = cv2.resize(image[y1:y2, x1:x2], (128, 256))
        entree = ncnn.Mat.from_pixels(vignette, ncnn.Mat.PixelType.PIXEL_BGR2RGB, 128, 256)
        entree.substract_mean_normalize(MOYENNE, ECHELLE)
        calcul = self.reseau.create_extractor()
        calcul.input('in0', entree)
        e = np.array(calcul.extract('out0')[1]).ravel()
        return e / np.linalg.norm(e)
