"""Compare les méthodes sur les scènes enregistrées : python juger.py [scène ...]

Pour chaque méthode et chaque scène : part du temps où la bonne personne est suivie quand
elle est visible, secondes passées sur une mauvaise personne (la plus longue entre parenthèses),
et, parmi elles, secondes où la méthode se croyait sûre (sinon, le robot n'avance pas).
Étiquettes faites à la main : A la bonne personne, B une autre (ou un objet), ? indécis
(deux personnes dans un même cadre) : ni juste, ni faux. Dans etiquettes.json : un groupe de
lettres par image, « - » si personne n'est détecté.
"""
import json
import os
from pathlib import Path
import pickle
import sys

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'src' / 'argos_vision'))
from argos_vision.bonne_personne import BonnePersonne, recouvrement  # noqa: E402
from argos_vision.geometrie import distance  # noqa: E402

DOSSIER = Path(os.path.expanduser('~/argos_essais/detections'))
SCENES = ['seul', 'tourne', 'porte', 'derriere', 'croisement', 'ensemble', 'remplacement',
          'semblables']
DEPART = 1.5              # s : la caméra règle d'abord sa lumière



class PlusProche:
    """Méthode témoin, sans apparence : la même piste, puis le cadre le plus proche."""

    sure = True

    def __init__(self):
        self.cadre = None

    def choisir(self, t, vus, designee=None):
        if designee is not None and self.cadre is None:
            self.cadre = vus[designee][0]
        if self.cadre is None or not vus:
            return None
        milieu = (self.cadre[0] + self.cadre[2]) / 2
        i = max(range(len(vus)), key=lambda i: (
            recouvrement(self.cadre, vus[i][0]),
            -abs((vus[i][0][0] + vus[i][0][2]) / 2 - milieu)))
        self.cadre = vus[i][0]
        return i

def couleurs(vignette):
    """Empreinte simple : couleurs de 4 bandes de haut en bas (sans réseau de neurones)."""
    lab = cv2.cvtColor(cv2.resize(vignette, (32, 64)), cv2.COLOR_BGR2LAB)[:, 6:26]
    bandes = [cv2.calcHist([lab[i:i + 16]], [0, 1, 2], None, [6, 8, 8],
                           [0, 256, 96, 160, 96, 160]).ravel() for i in range(0, 64, 16)]
    h = np.sqrt(np.concatenate([b / max(1, b.sum()) for b in bandes]))
    return h / np.linalg.norm(h)


METHODES = {
    'position': (None, PlusProche),
    'couleurs': ('couleurs', lambda: BonnePersonne(0.55, 0.70, 0.03, 0.75)),
    'OSNet 0,25': ('x0_25', lambda: BonnePersonne(0.60, 0.69, 0.03, 0.68)),
    'OSNet 1,0': ('x1_0', lambda: BonnePersonne(0.52, 0.66, 0.03, 0.60)),
}


def essayer(images, etiquettes, empreinte, methode):
    suiveur, debut, journal = methode(), images[0]['t'], []
    designee = False
    for image, e in zip(images, etiquettes):
        t = image['t'] - debut
        if t < DEPART:
            continue
        vus = [(v['cadre'], v.get(empreinte), v['distance']) for v in image['vus']]
        qui = e.index('A') if not designee and 'A' in e else None
        designee = designee or qui is not None
        i = suiveur.choisir(t, vus, qui)
        journal.append((None if i is None else e[i], 'A' in e, suiveur.sure))
    return journal


def bilan(journal):
    visible = [c for c, la, _ in journal if la]
    faux = [c == 'B' for c, _, _ in journal]
    pire = n = 0
    for f in faux:
        n = n + 1 if f else 0
        pire = max(pire, n)
    return {'suivie': 100 * sum(c == 'A' for c in visible) / max(1, len(visible)),
            'faux': sum(faux) / 10, 'pire': pire / 10,
            'certain': sum(c == 'B' and sure for c, _, sure in journal) / 10}


def main():
    scenes = sys.argv[1:] or SCENES
    texte = (Path(__file__).parent / 'etiquettes.json').read_text()
    toutes = {nom: ['' if q == '-' else q for q in v.split()]
              for nom, v in json.loads(texte).items()}
    print(f"{'':13}" + ''.join(f'{m:>22}' for m in METHODES))
    print(f"{'scène':13}" + ''.join(f"{'suivie   faux (pire)':>22}" for _ in METHODES))
    totaux, certains = {m: 0.0 for m in METHODES}, {m: 0.0 for m in METHODES}
    for nom in scenes:
        with open(DOSSIER / f'{nom}.pkl', 'rb') as f:     # fichier produit par extraire.py
            images = pickle.load(f)
        for image in images:
            for v in image['vus']:
                v['distance'] = distance(v['cadre'], image['scan'])
                v['couleurs'] = couleurs(cv2.imdecode(v['vignette'], 1))
        ligne = f'{nom:13}'
        for m, (empreinte, methode) in METHODES.items():
            b = bilan(essayer(images, toutes[nom], empreinte, methode))
            totaux[m] += b['faux']
            certains[m] += b['certain']
            ligne += f"{b['suivie']:8.0f} %{b['faux']:5.1f} s ({b['pire']:.1f})"
        print(ligne, flush=True)
    print(f"{'total faux':13}" + ''.join(f'{v:20.1f} s' for v in totaux.values()))
    print(f"{'  dont sûr':13}" + ''.join(f'{v:20.1f} s' for v in certains.values()))


if __name__ == '__main__':
    main()
