"""Empreinte d'une personne : 512 nombres qui résument son apparence (OSNet x0,25, NCNN).

Repris de essais/suivi_personne/identite/empreinte.py. 5 ms par personne sur le Pi.
ncnn n'est importé qu'à la création : les tests tournent sur un PC qui ne l'a pas.
"""
import os

import cv2
import numpy as np

# Moyennes et échelles des images d'entraînement (ImageNet, rouge vert bleu)
MOYENNE = [123.675, 116.28, 103.53]
ECHELLE = [1 / 58.395, 1 / 57.12, 1 / 57.375]


class Empreinte:
    """Réseau OSNet chargé une fois ; calculer() donne l'empreinte d'un cadre."""

    def __init__(self, dossier):
        import ncnn                                 # absent : ImportError, signalé par le nœud
        self.ncnn = ncnn
        self.reseau = ncnn.Net()
        self.reseau.opt.num_threads = 1
        self.reseau.opt.openmp_blocktime = 0        # pas de cœur qui tourne à vide
        nom = os.path.basename(os.path.normpath(dossier))
        for charger, fichier in ((self.reseau.load_param, f'{nom}.ncnn.param'),
                                 (self.reseau.load_model, f'{nom}.ncnn.bin')):
            if charger(os.path.join(dossier, fichier)) != 0:
                raise RuntimeError(f'Modèle illisible : {os.path.join(dossier, fichier)}')

    def calculer(self, image, cadre):
        """Empreinte (longueur 1) de la personne dans « cadre » (x1, y1, x2, y2)."""
        x1, y1, x2, y2 = cadre
        vignette = cv2.resize(image[y1:y2, x1:x2], (128, 256))
        entree = self.ncnn.Mat.from_pixels(vignette, self.ncnn.Mat.PixelType.PIXEL_BGR2RGB,
                                           128, 256)
        entree.substract_mean_normalize(MOYENNE, ECHELLE)
        calcul = self.reseau.create_extractor()
        calcul.input('in0', entree)
        e = np.array(calcul.extract('out0')[1]).ravel()
        return e / np.linalg.norm(e)
