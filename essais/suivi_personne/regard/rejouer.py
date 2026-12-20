"""Rejoue les scènes enregistrées avec une tête simulée : la garde-t-elle au centre ?

  python rejouer.py            (PC, sans ROS ; détections de ../identite/extraire.py)

La personne est la vraie (direction et distance mesurées, 10 images/s, avec leurs trous).
La tête et le corps sont simulés d'après les mesures faites sur Argos : profil de l'ESP32,
tourelle à 20 ordres/s, servo 0,02 s derrière l'angle annoncé (en tout, 0,12 s de l'ordre au
mouvement), réponse 0,126 s après l'image, odométrie à 20 Hz. Corps immobile, puis en
va-et-vient de ±20° à 60°/s.
Écart = angle entre la personne et le centre de l'image. « Vérité » : mesures lissées (sans
retard) ; elle ne dit donc rien de l'erreur de calage.
"""
import json
import math
import os
from pathlib import Path
import pickle
import sys

import numpy as np
from scipy.signal import savgol_filter

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'src' / 'argos_vision'))
from argos_vision.visee import (AVANCE, BUTEE, Historique, place_camera,  # noqa: E402
                                SERVO_PAR_DEGRE, Visee)

from argos_vision.geometrie import DECALAGE, direction, distance  # noqa: E402

DETECTIONS = Path(os.path.expanduser('~/argos_essais/detections'))
ETIQUETTES = Path(__file__).resolve().parent.parent / 'identite' / 'etiquettes.json'
PAS = 0.005             # s : pas de la simulation
REPONSE = 0.126         # s entre l'image et sa réponse (40 ms d'arrivée, 86 de calcul)
ODOMETRIE = 0.055       # s : le cap connu du robot a ce retard (essai pivot40)
SERVO = 0.02            # s : le servo suit l'angle annoncé par l'ESP32 avec ce retard
CHAMP = 27.0            # ° : au-delà, la personne sort de l'image


def charger(nom):
    """Heures, directions (rad) et distances de la bonne personne."""
    etiquettes = json.loads(ETIQUETTES.read_text())[nom].split()
    with open(DETECTIONS / f'{nom}.pkl', 'rb') as f:        # fichier produit par extraire.py
        images = pickle.load(f)
    vues = []
    for image, e in zip(images, etiquettes):
        if 'A' in e:
            x1, y1, x2, y2 = cadre = image['vus'][e.index('A')]['cadre']
            vues.append((image['t'] - images[0]['t'],
                         direction((x1 + x2) / 2, (y1 + y2) / 2, math.radians(20)),
                         distance(cadre, image['scan'])))
    return vues


def verite(vues):
    """Morceaux continus (heures, directions, distances lissées) de plus de 2 s."""
    morceaux, debut = [], 0
    for i in range(1, len(vues) + 1):
        if i == len(vues) or vues[i][0] - vues[i - 1][0] > 0.35:
            m = vues[debut:i]
            debut = i
            connues = [(v[0], v[2]) for v in m if v[2] is not None]
            if len(m) > 20 and connues:
                t = np.array([v[0] for v in m])
                d = np.interp(t, *np.array(connues).T)
                morceaux.append((m, t, savgol_filter([v[1] for v in m], 7, 2),
                                 savgol_filter(d, 11, 1)))
    return morceaux


class Tete:
    """Profil de l'ESP32 (suivi_fluide.ino) : 300°/s, 2000°/s², gain 15, un tour par 20 ms."""

    def __init__(self, angle):
        self.cible = self.angle = angle
        self.vitesse, self.suivant = 0.0, 0.0
        self.passe = Historique(0.5)

    def avancer(self, t):
        while self.suivant <= t:
            ecart, zone = self.cible - self.angle, 2000 / 15 ** 2
            voulue = (15 * abs(ecart) if abs(ecart) <= zone
                      else math.sqrt(4000 * (abs(ecart) - zone / 2)))
            voulue = math.copysign(min(voulue, 300), ecart)
            self.vitesse += max(-40, min(40, voulue - self.vitesse))
            self.angle += self.vitesse * 0.02
            self.passe.ajouter(self.suivant, [self.angle])
            self.suivant += 0.02


def corps(t, pivote):
    """Cap (rad) et rotation (rad/s) : va-et-vient de ±20°, 60°/s, retournement en 0,15 s."""
    if not pivote:
        return 0.0, 0.0
    cycle = 4 * 20 / 60
    phase = (t % cycle) / cycle * 4
    triangle = phase if phase < 1 else 2 - phase if phase < 3 else phase - 4
    sens = 1 if phase < 1 or phase >= 3 else -1
    # coins arrondis : moyenne glissante du triangle sur 0,15 s
    return math.radians(20 * triangle), math.radians(60 * sens)


def lisse(t, pivote):
    v = [corps(t + d, pivote) for d in np.linspace(-0.075, 0.075, 7)]
    return np.mean([a for a, _ in v]), np.mean([b for _, b in v])


class Attendre:
    """Témoin : vise là où l'image l'a montrée, sans prédire ni compenser le corps."""

    def __init__(self):
        self.angle = None

    def voir(self, t, robot, tete, dans_image, distance):
        self.angle = math.degrees(tete + dans_image - DECALAGE) * SERVO_PAR_DEGRE

    def viser(self, t, robot, vitesse):
        return None if self.angle is None else (max(-BUTEE, min(BUTEE, self.angle)), 20.0)


def simuler(morceau, methode, pivote, decalage_horloge=0.0):
    """Écarts (°, en valeur absolue) toutes les 20 ms, et part du temps hors de l'image."""
    vues, heures, caps, distances = morceau
    t0, t1 = heures[0], heures[-1]
    tete = Tete(math.degrees(caps[0]) * SERVO_PAR_DEGRE)
    tete.suivant = t0 - 0.3
    tete.avancer(t0)
    roues, annonces = Historique(), Historique()
    ecarts, angles, attente, ordre = [], [], [], None
    i = 0

    def vrai(t):
        """Direction de la personne au sol, depuis la caméra du robot à l'arrêt."""
        return np.interp(t, heures, caps), np.interp(t, heures, distances)

    def cote(t):
        """Direction de la personne vue du corps (le corps pivote : la caméra bouge aussi)."""
        cap, _ = lisse(t, pivote)
        a, d = vrai(t)
        p = place_camera((0, 0, 0)) + d * np.array([math.cos(a), math.sin(a)])
        dx, dy = p - place_camera((0, 0, cap))
        return math.atan2(dy, dx) - cap

    for n in range(int((t1 - t0) / PAS)):
        t = t0 + n * PAS
        tete.avancer(t)
        reel = math.radians(tete.passe.a(t - SERVO)[0] / SERVO_PAR_DEGRE)
        ecart = math.degrees(cote(t) - DECALAGE - reel)
        if n % 4 == 0 and t - t0 > 1.0:
            ecarts.append(abs(ecart))
            angles.append(tete.angle)
        while i < len(vues) and vues[i][0] <= t:            # une image est prise
            if abs(ecart) < CHAMP:
                bruit = vues[i][1] - np.interp(vues[i][0], heures, caps)
                attente.append((t + REPONSE, t, cote(t) - reel + bruit, vues[i][2]))
            i += 1
        if n % 10 == 5 and ordre is not None:               # tourelle : 20 ordres/s, décalée
            tete.cible = ordre[0]
        if n % 10 == 0:                                     # odométrie et regard : 20 Hz
            cap, rotation = lisse(t - 0.025, pivote)        # elle date déjà d'un demi-tour
            roues.ajouter(t - 0.025, [0, 0, cap])
            annonces.ajouter(t, [tete.angle])
            while attente and attente[0][0] <= t:
                _, prise, dans_image, d = attente.pop(0)
                prise += decalage_horloge
                angle = math.radians(annonces.a(prise - SERVO)[0] / SERVO_PAR_DEGRE)
                methode.voir(prise, roues.a(prise), angle, dans_image, d)
            cap, rotation = lisse(t - ODOMETRIE, pivote)
            ordre = methode.viser(t, (0, 0, cap), (0, rotation))
    return ecarts, angles


METHODES = {
    'attendre': Attendre,
    'regard': Visee,
}


def essayer(scenes, creer, pivote, horloge=0.0):
    ecarts, angles = [], []
    for morceaux in scenes.values():
        for m in morceaux:
            e, a = simuler(m, creer(), pivote, horloge)
            ecarts += e
            angles.append(a)
    tremble = np.concatenate([np.abs(np.diff(a, 2)) for a in angles])
    butee = np.mean(np.abs(np.concatenate(angles)) > BUTEE - 0.5)
    return (np.median(ecarts), np.percentile(ecarts, 95), 100 * np.mean(np.array(ecarts) > CHAMP),
            100 * butee, np.mean(tremble))


def main():
    sys.stdout.reconfigure(encoding='utf-8')
    scenes = {nom: verite(charger(nom)) for nom in json.loads(ETIQUETTES.read_text())}
    duree = sum(m[1][-1] - m[1][0] for s in scenes.values() for m in s)
    vitesses = np.concatenate([np.abs(np.degrees(np.gradient(m[2], m[1])))
                               for s in scenes.values() for m in s])
    print(f'{duree:.0f} s de marche, personne à {np.median(vitesses):.0f} °/s (médiane), '
          f'{np.percentile(vitesses, 95):.0f} (95 %), {vitesses.max():.0f} au plus')
    print(f"{'':22}{'écart médian':>14}{'95 % sous':>11}{'hors image':>12}{'butée':>8}"
          f"{'tremblement':>13}")
    for pivote in (False, True):
        for nom, creer in METHODES.items():
            m, p, h, b, s = essayer(scenes, creer, pivote)
            print(f"{nom + (', corps 60°/s' if pivote else ''):22}{m:12.1f} °{p:9.1f} °"
                  f'{h:10.1f} %{b:6.1f} %{s:13.3f}')
    if '--reglages' in sys.argv:
        for acc in (0.6, 1.0, 1.5, 2.5, 4.0, 6.0):
            for avance in (AVANCE - 0.04, AVANCE, AVANCE + 0.04):
                r = [essayer(scenes, lambda: Visee(acc, avance, avance + ODOMETRIE), p)
                     for p in (False, True)]
                print(f'accélération {acc}, avance {avance:.2f} : immobile {r[0][0]:.1f} / '
                      f'{r[0][1]:.1f} (tremble {r[0][4]:.3f}) ; pivote {r[1][0]:.1f} / '
                      f'{r[1][1]:.1f}')
        for h in (-0.06, -0.03, 0.03, 0.06):
            r = essayer(scenes, Visee, True, h)
            print(f'image datée {1000 * h:+.0f} ms à côté, corps 60°/s : {r[0]:.1f} / {r[1]:.1f}')


if __name__ == '__main__':
    main()
