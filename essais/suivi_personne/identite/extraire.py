"""Étape 5 : ce que le robot aurait vu, scène par scène (une seule fois, c'est long).

Lit un enregistrement (enregistrer.py), détecte les personnes avec le modèle du robot
(YOLO26n, 256 x 448) sur 10 images par seconde et garde, pour chaque image : les cadres,
une vignette de chaque personne et le tour de LiDAR le plus proche.

Sur un PC, sans ROS (pip install rosbags ncnn opencv-python) :
  python extraire.py C:/Users/kenfa/argos_essais/suivi/*_porte
Résultat : ~/argos_essais/detections/<scène>.pkl, HORS du dépôt (on y voit des personnes).
"""
import os
from pathlib import Path
import pickle
import sys

import cv2
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import get_typestore, Stores

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'src' / 'argos_vision'))
from argos_vision.detecteur import Detecteur  # noqa: E402
from argos_vision.geometrie import HAUTEUR, LARGEUR  # noqa: E402

MODELE = os.path.expanduser('~/argos_ia/modeles/yolo26n_256x448')
SORTIE = Path(os.path.expanduser('~/argos_essais/detections'))
SEUIL = 0.25              # bas : le tri se fait ensuite (le robot utilise 0,4)
CADENCE = 10.0            # images/s, comme sur le robot
VIGNETTE = (128, 256)     # largeur, hauteur : taille attendue par OSNet


def extraire(dossier, detecteur):
    scans, images = [], []
    with AnyReader([Path(dossier)], default_typestore=get_typestore(Stores.ROS2_JAZZY)) as bag:
        suivante = 0.0
        for lien, _, brut in bag.messages():
            if lien.topic not in ('/scan', '/argos/essai/image'):
                continue
            m = bag.deserialize(brut, lien.msgtype)
            t = m.header.stamp.sec + m.header.stamp.nanosec / 1e9
            if lien.topic == '/scan':
                angles = m.angle_min + np.arange(len(m.ranges)) * m.angle_increment
                scans.append((t, angles.astype(np.float32), m.ranges.copy()))
            elif t >= suivante - 0.01:
                suivante = max(suivante + 1 / CADENCE, t)
                jpeg = np.frombuffer(m.data, np.uint8)
                image, vus = cv2.imdecode(jpeg, cv2.IMREAD_COLOR), []
                for x, y, la, h, confiance in detecteur.chercher(jpeg):
                    x1, y1 = max(0, int(x)), max(0, int(y))
                    x2, y2 = min(LARGEUR, int(x + la)), min(HAUTEUR, int(y + h))
                    if x2 - x1 > 8 and y2 - y1 > 8:
                        vignette = cv2.resize(image[y1:y2, x1:x2], VIGNETTE)
                        vus.append({'cadre': (x1, y1, x2, y2), 'confiance': float(confiance),
                                    'vignette': cv2.imencode('.jpg', vignette)[1]})
                images.append({'t': t, 'vus': vus})
    heures = np.array([s[0] for s in scans])
    for i in images:
        i['scan'] = scans[int(np.argmin(np.abs(heures - i['t'])))]
    return images


def main():
    detecteur = Detecteur(MODELE, 4, SEUIL)
    SORTIE.mkdir(parents=True, exist_ok=True)
    for dossier in sys.argv[1:]:
        nom = Path(dossier).name.split('_', 2)[2]
        images = extraire(dossier, detecteur)
        with open(SORTIE / f'{nom}.pkl', 'wb') as f:
            pickle.dump(images, f)
        n = [len(i['vus']) for i in images]
        duree = images[-1]['t'] - images[0]['t']
        print(f'{nom:13} {len(images)} images ({len(images) / duree:.1f}/s), personnes vues : '
              + ', '.join(f'{k} dans {100 * n.count(k) / len(n):.0f} %' for k in sorted(set(n))),
              flush=True)


if __name__ == '__main__':
    main()
