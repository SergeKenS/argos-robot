"""Mesure le processeur du robot dans une situation fixe et l'ajoute à la feuille.

Toujours les mêmes situations, pour que deux mesures se comparent :
  repos       robot placé, au repos, immobile ; 30 s
  navigation  pendant un tour de tous les points puis la base (le robot ROULE)
  manuel      rôle Manuel, flux de la caméra regardé, robot immobile ; 30 s
  veille      commande « veille » : navigation en pause, LiDAR arrêté ; 30 s
Dans tous les cas, une « page » est simulée (santé et état écoutés), comme
quand quelqu'un regarde le robot. À la fin, le robot repasse au repos.

Mesure faite sur le Pi en lisant /proc (temps de calcul de chaque programme entre
le début et la fin), sans rien installer. Le Pi a 4 cœurs : « total » est la part
du Pi entier ; chaque programme est donné en % d'UN cœur (100 % = un cœur plein).

Usage (depuis la racine du dépôt, robot démarré et placé) :
  python outils/mesure_processeur.py repos navigation manuel --note "état de départ"
  python outils/mesure_processeur.py repos --note "répartiteur : suivi de Nav2 ignoré"
  python outils/mesure_processeur.py repos veille --note "veille"
Ligne ajoutée à : essais/processeur/MESURES.md
"""
import argparse
import base64
import datetime
import json
import os
import subprocess
import sys
import threading
import time
import urllib.request

sys.path.insert(0, os.path.dirname(__file__))
from deployer import DEPOT_PI, SSH  # noqa: E402
from essai_navigation import Essai  # noqa: E402

RACINE = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
FEUILLE = os.path.join(RACINE, 'essais', 'processeur', 'MESURES.md')
DUREE = 30.0      # s : repos et manuel
STABILISER = 5.0  # s : attente après le changement de mode, avant de mesurer

# Programme du robot → colonne de la feuille (reconnu dans sa ligne de commande).
GROUPES = [
    ('component_container', 'Nav2'),
    ('repartiteur', 'Répartiteur'),
    ('pont_moteurs', 'Roues'),
    ('sllidar', 'LiDAR'),
    ('tourelle', 'Tête'),
    ('argos_base/camera', 'Caméra'),
    ('rosbridge', 'Page'),
    ('serveur_page', 'Page'),
    ('slam_toolbox', 'SLAM'),
]
COLONNES = ['Nav2', 'Répartiteur', 'Roues', 'LiDAR', 'Tête', 'Caméra', 'Page', 'SLAM']

# Exécuté sur le Pi : relevé au début, attend une ligne sur l'entrée, relevé à la fin.
SUR_LE_PI = '''
import json, os, sys
def releve():
    with open('/proc/stat') as f:
        v = [int(x) for x in f.readline().split()[1:]]
    procs = {}
    for p in os.listdir('/proc'):
        if not p.isdigit():
            continue
        try:
            with open('/proc/%s/stat' % p) as f:
                s = f.read()
            with open('/proc/%s/cmdline' % p, 'rb') as f:
                cmd = f.read().replace(b'\\0', b' ').decode(errors='replace')
        except OSError:
            continue
        champs = s[s.rfind(')') + 2:].split()
        procs[p] = (int(champs[11]) + int(champs[12]), cmd)
    return sum(v), v[3] + v[4], procs
t0, r0, p0 = releve()
print('pret', flush=True)
sys.stdin.readline()
t1, r1, p1 = releve()
with open('/sys/class/thermal/thermal_zone0/temp') as f:
    temperature = int(f.read()) / 1000
print(json.dumps({'tic': os.sysconf('SC_CLK_TCK'), 'coeurs': os.cpu_count(),
                  'total': t1 - t0, 'repos': r1 - r0, 'temperature': temperature,
                  'procs': {p: [p1[p][0] - p0[p][0], p1[p][1]] for p in p1 if p in p0}}))
'''


class Releve:
    """Un relevé du processeur sur le Pi, ouvert par SSH le temps de la mesure."""

    def commencer(self):
        code = base64.b64encode(SUR_LE_PI.encode()).decode()
        self.ssh = subprocess.Popen(
            SSH + [f'python3 -c "import base64; exec(base64.b64decode(\'{code}\'))"'],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        if self.ssh.stdout.readline().strip() != 'pret':
            sys.exit('Relevé impossible sur le Pi.')
        self.debut = time.monotonic()

    def finir(self):
        """Renvoie (durée, total en % du Pi, {colonne: % d'un cœur}, température)."""
        duree = time.monotonic() - self.debut
        sortie, _ = self.ssh.communicate('fin\n', timeout=30)
        d = json.loads(sortie)
        occupe = d['total'] - d['repos']       # tics de calcul, tous cœurs confondus
        total = 100 * occupe / d['total']
        groupes = dict.fromkeys(COLONNES, 0.0)
        for tics, commande in d['procs'].values():
            for motif, colonne in GROUPES:
                if motif in commande:
                    groupes[colonne] += 100 * tics / d['tic'] / duree
                    break
        # Tout le reste (ROS 2, système, SSH) : ce qui manque pour arriver au total.
        groupes['Autres'] = max(0.0, 100 * occupe / d['tic'] / duree - sum(groupes.values()))
        return duree, total, groupes, d['temperature']


def version_du_pi():
    resultat = subprocess.run(SSH + [f'git -C {DEPOT_PI} rev-parse --short HEAD'],
                              capture_output=True, text=True)
    return resultat.stdout.strip() or '?'


def regarder_camera(hote, arret):
    """Lit le flux de la caméra (comme la page) jusqu'à l'arrêt."""
    try:
        with urllib.request.urlopen(f'http://{hote}:8081/flux', timeout=10) as flux:
            while not arret.is_set():
                flux.read(65536)
    except OSError as erreur:
        print(f'  caméra : {erreur}')


def mesurer(situation, essai, hote):
    """Met le robot dans la situation, mesure, et renvoie la ligne de la feuille."""
    remarque = ''
    statut, texte = essai.commande(situation if situation in ('manuel', 'veille')
                                   else 'repos')
    if statut != 'ok':
        sys.exit(f'Robot refuse « {situation} » : {texte}')
    arret = threading.Event()
    if situation == 'manuel':
        threading.Thread(target=regarder_camera, args=(hote, arret), daemon=True).start()
    time.sleep(STABILISER)
    releve = Releve()
    releve.commencer()
    if situation == 'navigation':
        points = essai.liste_points()
        rates = [nom for nom in [n for n in points if n != 'base'] + ['base']
                 if not essai.trajet(nom, points[nom])['reussi']]
        if rates:
            remarque = f' (trajets ratés : {", ".join(rates)})'
    else:
        time.sleep(DUREE)
    duree, total, groupes, temperature = releve.finir()
    arret.set()
    essai.commande('repos')
    cases = ' | '.join(f'{groupes[c]:.0f}' for c in COLONNES + ['Autres'])
    return (f'| {datetime.date.today()} | {version_du_pi()} | {situation} | {duree:.0f} s | '
            f'**{total:.1f} %** | {cases} | {temperature:.0f} °C |'), remarque


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('situations', nargs='+',
                        choices=['repos', 'navigation', 'manuel', 'veille'])
    parser.add_argument('--note', required=True, help='changement essayé (ou « état de départ »)')
    parser.add_argument('--hote', default='argos-pi.local')
    options = parser.parse_args()
    sys.stdout.reconfigure(encoding='utf-8')
    if not os.path.exists(FEUILLE):
        sys.exit(f'Feuille absente : {FEUILLE}')
    essai = Essai(options.hote)
    essai.ros.abonner('/argos/sante', 'std_msgs/msg/String')   # une page qui regarde
    try:
        for situation in options.situations:
            print(f'Mesure « {situation} »…', flush=True)
            ligne, remarque = mesurer(situation, essai, options.hote)
            ligne += f' {options.note}{remarque} |'
            print(ligne)
            with open(FEUILLE, 'a', encoding='utf-8') as feuille:
                feuille.write(ligne + '\n')
    finally:
        essai.commande('repos')
        essai.ros.fermer()


if __name__ == '__main__':
    main()
