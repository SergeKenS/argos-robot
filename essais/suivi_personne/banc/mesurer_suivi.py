"""Mesure un vrai suivi sur Argos (étape 8), sans rien commander.

Ce script n'envoie rien : ni commande, ni vitesse, ni ordre à la tête. Il écoute seulement.
Le suivi se lance depuis la page (« Suis-moi », puis le choix de la personne) et s'arrête
par STOP, ou seul. La mesure couvre le suivi, du choix de la personne à sa fin, puis le
script affiche le bilan. Aucune image n'est enregistrée : un journal de chiffres est écrit
dans ~/argos_essais/suivi (hors du dépôt).

Mesuré :
  - la personne : distance (vue par le robot), part des images où elle est suivie et sûre ;
  - la reconnaissance : pendant une recherche, part des images où quelqu'un est vu sans être
    reconnu, et sa meilleure preuve (positive = reconnue ; seuil de reprise, bonne_personne),
    avec ses ressemblances à l'album de la bonne et à celui des autres ;
  - la tête : écart au centre de l'image, temps en butée ;
  - le corps : vitesses, accélération (98 %), va-et-vient de la vitesse (une personne qui
    marche puis s'arrête en donne un ; plus = le robot hésite), inversions de rotation ;
  - l'arrêt : temps entre la fin du suivi (STOP, personne perdue) et le robot immobile ;
  - Nav2 : écart entre deux ordres du contrôleur en roulant (10 Hz visés), alertes
    « missed its desired rate » dans le journal du service argos ;
  - le Pi : cœurs occupés (sur 4), en tout et pour le nœud « regard ».

Sur le Pi, programme du robot en marche (service argos) :
  source /opt/ros/jazzy/setup.bash && source ~/Documents/Projet/argos_ws/install/setup.bash
  python3 mesurer_suivi.py --cas "salle vide, marche"
"""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import threading
import time

from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry, Path as Chemin
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'src' / 'argos_vision'))
from argos_vision import cible  # noqa: E402
from argos_vision.visee import BUTEE  # noqa: E402

JOURNAUX = os.path.expanduser('~/argos_essais/suivi')
REGARD = 'lib/argos_vision/regar[d]'        # processus du nœud « regard »
ARRETE = (0.02, 0.05)       # m/s, rad/s : en dessous, le robot est arrêté
ROULE = 0.05                # m/s : au-dessus, le robot roule (cadence de Nav2 mesurée)
INVERSION = 0.15            # rad/s : rotation comptée dans un sens au-delà
VA_ET_VIENT = 0.1           # m/s : une vitesse qui monte puis redescend d'autant au moins
APRES = 4.0                 # s mesurées après la fin du suivi (arrêt du robot)


class Ecoute:
    """Note ce que publient le répartiteur, le regard, la tête, Nav2 et les roues."""

    def __init__(self, noeud):
        self.etats, self.cibles, self.tete, self.odom, self.ordres = [], [], [], [], []
        self.chemins, self.journal, self.poses = [], [], []
        dernier = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        noeud.create_subscription(String, '/argos/etat', self.recevoir_etat, dernier)
        noeud.create_subscription(String, '/argos/journal', self.recevoir_journal, 50)
        noeud.create_subscription(String, cible.TOPIC, self.recevoir_cible, 10)
        noeud.create_subscription(Vector3, '/argos/tete/angles', self.recevoir_tete, dernier)
        noeud.create_subscription(Odometry, '/odom', self.recevoir_odom, 10)
        # Ordres du contrôleur de Nav2 (avant le lisseur) : leur cadence.
        noeud.create_subscription(Twist, 'cmd_vel_nav',
                                  lambda m: self.ordres.append(time.time()), 10)
        noeud.create_subscription(Chemin, '/suivi/plan',
                                  lambda m: self.chemins.append(time.time()), 10)

    def recevoir_etat(self, m):
        self.etats.append((time.time(), m.data))
        print(f'  état : {m.data}', flush=True)

    def recevoir_journal(self, m):
        try:
            texte = json.loads(m.data)['texte']
        except (ValueError, KeyError, TypeError):
            texte = m.data
        self.journal.append((time.time(), texte))
        print(f'  journal : {texte}', flush=True)

    def recevoir_cible(self, m):
        message = cible.lire(m.data)
        if message is not None:
            self.cibles.append((time.time(), message))

    def recevoir_tete(self, m):
        self.tete.append((time.time(), m.x))

    def recevoir_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.odom.append((time.time(), m.twist.twist.linear.x, m.twist.twist.angular.z))
        self.poses.append((time.time(), p.x, p.y, 2 * math.atan2(q.z, q.w)))

    def etat(self):
        return self.etats[-1][1] if self.etats else None


def processeur():
    """(cœurs occupés en tout, depuis le démarrage, en s ; temps du nœud « regard », en s)."""
    with open('/proc/stat') as f:
        champs = [int(v) for v in f.readline().split()[1:]]
    tic = os.sysconf('SC_CLK_TCK')
    occupe = (sum(champs) - champs[3] - champs[4]) / tic      # sans idle ni iowait
    try:
        pid = subprocess.check_output(['pgrep', '-f', REGARD], text=True).split()[0]
        with open(f'/proc/{pid}/stat') as f:
            p = f.read().rsplit(')', 1)[1].split()
        regard = (int(p[11]) + int(p[12])) / tic
    except (subprocess.CalledProcessError, IndexError, OSError):
        regard = None
    return occupe, regard


def alertes_nav2(debut, fin):
    """Nombre d'alertes « missed its desired rate » du service argos entre debut et fin."""
    try:
        texte = subprocess.check_output(
            ['journalctl', '-u', 'argos', '--no-pager', '-o', 'cat',
             '--since', f'@{debut:.0f}', '--until', f'@{fin + 1:.0f}'],
            text=True, stderr=subprocess.DEVNULL)
    except (subprocess.CalledProcessError, OSError):
        return None
    return sum(1 for ligne in texte.splitlines() if 'missed its desired rate' in ligne)


def attendre(condition, limite):
    fin = time.time() + limite
    while not condition() and time.time() < fin:
        time.sleep(0.05)
    return condition()


def entre(liste, debut, fin):
    return [v for v in liste if debut <= v[0] <= fin]


def va_et_vient(valeurs, ampleur):
    """Nombre de bosses : la valeur monte puis redescend d'au moins ampleur."""
    sens, repere, bosses = 0, valeurs[0], 0     # sens : 1 monte, -1 descend, 0 pas encore
    for v in valeurs[1:]:
        if sens >= 0 and v > repere or sens < 0 and v < repere:
            if sens != 0:
                repere = v                      # la tendance continue : nouveau sommet
            elif v - repere >= ampleur:
                sens, repere = 1, v
        elif abs(v - repere) >= ampleur:        # demi-tour d'au moins ampleur
            bosses += sens > 0
            sens, repere = -sens if sens else -1, v
    return bosses


def bilan(e, debut, fin, cpu):
    """Les chiffres du suivi, de debut (personne choisie) à fin (suivi terminé)."""
    r = {'duree_s': round(fin - debut, 1)}
    analyses = [c for t, c in entre(e.cibles, debut, fin)
                if c['mode'] in (cible.SUIT, cible.CHERCHE)]
    suivies = [c for c in analyses if c['mode'] == cible.SUIT]
    if analyses:
        r['suivie_pct'] = round(100 * len(suivies) / len(analyses))
    if suivies:
        r['sure_pct'] = round(100 * sum(1 for c in suivies if c.get('sure')) / len(suivies))
        d = [c['distance'] for c in suivies if isinstance(c.get('distance'), (int, float))]
        if d:
            r['distance_mediane'] = round(float(np.median(d)), 2)
            r['distance_min'] = round(min(d), 2)
        ecarts = np.abs([c['ecart'] for c in suivies if isinstance(c.get('ecart'), (int, float))])
        if len(ecarts):
            r['ecart_median_deg'] = round(float(np.median(ecarts)), 1)
            r['ecart_95_deg'] = round(float(np.percentile(ecarts, 95)), 1)
    # Personne perdue : suites de messages « cherche ».
    pertes, en_cours = [], None
    for t, c in entre(e.cibles, debut, fin):
        if c['mode'] == cible.CHERCHE and en_cours is None:
            en_cours = t
        elif c['mode'] == cible.SUIT and en_cours is not None:
            pertes.append(t - en_cours)
            en_cours = None
    r['pertes'] = len(pertes) + (en_cours is not None)
    # Recherche : quelqu'un est dans l'image, mais pas reconnu ?
    cherche = [c for c in analyses if c['mode'] == cible.CHERCHE]
    vus = [c for c in cherche if c.get('personnes')]
    if cherche:
        r['cherche_quelqu_un_vu_pct'] = round(100 * len(vus) / len(cherche))
    preuves = [c['preuve'] for c in vus if isinstance(c.get('preuve'), (int, float))]
    if preuves:
        r['cherche_preuve_mediane'] = round(float(np.median(preuves)), 3)
        r['cherche_preuve_max'] = round(max(preuves), 3)
    suivies_preuve = [c['preuve'] for c in suivies if isinstance(c.get('preuve'), (int, float))]
    if suivies_preuve:
        r['suit_preuve_mediane'] = round(float(np.median(suivies_preuve)), 3)
    # Ressemblances à l'album de la bonne et à celui des autres, séparément : une recherche
    # où « autre » rattrape « bonne » montre un album des autres qui contient la bonne.
    for etat, lot in (('suit', suivies), ('cherche', vus)):
        for nom in ('bonne', 'autre'):
            notes = [c[nom] for c in lot if isinstance(c.get(nom), (int, float))]
            if notes:
                r[f'{etat}_{nom}_mediane'] = round(float(np.median(notes)), 3)
    if pertes:
        r['perte_max_s'] = round(max(pertes), 1)
    silences = np.diff([t for t, _ in entre(e.cibles, debut, fin)])
    if len(silences):
        r['silence_regard_max_ms'] = round(1000 * float(silences.max()))
    # Tête
    angles = np.array([a for _, a in entre(e.tete, debut, fin)])
    if len(angles):
        r['tete_deg'] = [round(float(angles.min())), round(float(angles.max()))]
        r['tete_butee_pct'] = round(float(100 * np.mean(np.abs(angles) > BUTEE - 1)), 1)
    # Corps
    odom = entre(e.odom, debut, fin)
    if len(odom) > 2:
        t, v, w = np.array(odom).T
        r['vitesse_max'] = round(float(np.abs(v).max()), 2)
        r['rotation_max_deg_s'] = round(math.degrees(float(np.abs(w).max())))
        r['acceleration_98'] = round(float(np.percentile(np.abs(np.gradient(v, t)), 98)), 2)
        r['va_et_vient'] = va_et_vient(v, VA_ET_VIENT)
        sens = np.sign(w[np.abs(w) > INVERSION])
        r['inversions_rotation'] = int(np.sum(sens[1:] != sens[:-1]))
        # Nav2 : écart entre deux ordres du contrôleur, robot qui roule
        ordres = np.array([o for o in e.ordres if debut <= o <= fin])
        if len(ordres):
            ordres = ordres[np.interp(ordres, t, np.abs(v)) > ROULE]
        ecarts = np.diff(ordres)
        ecarts = ecarts[ecarts < 1.0]           # deux passages séparés ne comptent pas
        if len(ecarts):
            r['nav2_ordre_median_ms'] = round(1000 * float(np.median(ecarts)))
            r['nav2_ordre_pire_ms'] = round(1000 * float(ecarts.max()))
    r['chemins_calcules'] = len(entre([(t,) for t in e.chemins], debut, fin))
    r['alertes_nav2'] = alertes_nav2(debut, fin)
    # Arrêt : après la fin du suivi, dernier instant où le robot bougeait encore
    apres = entre(e.odom, fin, fin + APRES)
    bouge = [t for t, v, w in apres if abs(v) > ARRETE[0] or abs(w) > ARRETE[1]]
    r['arret_apres_s'] = round(bouge[-1] - fin + 0.05, 2) if bouge else 0.0
    r['roule_a_la_fin'] = bool(apres) and (
        abs(apres[-1][1]) > ARRETE[0] or abs(apres[-1][2]) > ARRETE[1])
    if cpu:
        r.update(cpu)
    return r


def ecrire_journal(e, debut, fin, cas, resultat):
    """Chiffres seulement (aucune image), hors du dépôt."""
    os.makedirs(JOURNAUX, exist_ok=True)
    nom = re.sub(r'[^\w-]+', '_', cas)                # « / » ou espace : pas dans un nom
    base = os.path.join(JOURNAUX, f'{time.strftime("%Y%m%d_%H%M%S")}_{nom}')
    with open(base + '_bilan.json', 'w') as f:
        json.dump({'cas': cas, **resultat}, f, ensure_ascii=False, indent=1)
    with open(base + '_regard.csv', 'w', newline='') as f:
        lignes = [{'recue': round(t - debut, 3), **{k: v for k, v in c.items() if k != 'pistes'}}
                  for t, c in entre(e.cibles, debut - 2.0, fin + APRES)]
        if lignes:
            sortie = csv.DictWriter(f, list(dict.fromkeys(k for q in lignes for k in q)))
            sortie.writeheader()
            sortie.writerows(lignes)
    # Roues et tête, au même temps (s depuis le choix) : pour revoir un essai.
    with open(base + '_corps.csv', 'w', newline='') as f:
        sortie = csv.writer(f)
        sortie.writerow(['recue', 'quoi', 'v_ou_x', 'w_ou_angle_ou_y', 'cap'])
        for t, v, w in entre(e.odom, debut - 2.0, fin + APRES):
            sortie.writerow([round(t - debut, 3), 'roues', round(v, 3), round(w, 3)])
        for t, a in entre(e.tete, debut - 2.0, fin + APRES):
            sortie.writerow([round(t - debut, 3), 'tete', '', round(a, 1)])
        for t, x, y, cap in entre(e.poses, debut - 2.0, fin + APRES)[::5]:     # 4 par s
            sortie.writerow([round(t - debut, 3), 'pose', round(x, 3), round(y, 3),
                             round(cap, 3)])
    return base


def main():
    options = argparse.ArgumentParser(description='Mesure un vrai suivi (n\'envoie rien)')
    options.add_argument('--cas', default='essai', help='ce qui est essayé')
    options.add_argument('--attente', type=float, default=300.0,
                         help='s au plus pour que le suivi commence')
    options.add_argument('--duree', type=float, default=300.0, help='s au plus de suivi')
    o = options.parse_args()
    rclpy.init()
    noeud = rclpy.create_node('mesure_suivi')
    e = Ecoute(noeud)

    def tourner():
        try:
            rclpy.spin(noeud)
        except ExternalShutdownException:
            pass
    fil = threading.Thread(target=tourner, daemon=True)
    fil.start()
    try:
        print('Lancez « Suis-moi » sur la page, puis choisissez la personne.', flush=True)
        # Le suivi commence au choix : état « SUIVI » tout court.
        if not attendre(lambda: e.etat() == 'SUIVI', o.attente):
            raise SystemExit('Pas de suivi commencé : rien à mesurer.')
        debut = time.time()
        cpu0 = processeur()
        print('Mesure en cours (STOP sur la page pour finir)...', flush=True)
        attendre(lambda: not (e.etat() or '').startswith('SUIVI'), o.duree)
        fin = time.time()
        cpu1 = processeur()
        print(f'Fin du suivi ({e.etat()}). {APRES:.0f} s pour l\'arrêt...', flush=True)
        time.sleep(APRES)
        duree = fin - debut
        cpu = {'coeurs_total': round((cpu1[0] - cpu0[0]) / duree, 2)}
        if cpu0[1] is not None and cpu1[1] is not None:
            cpu['coeurs_regard'] = round((cpu1[1] - cpu0[1]) / duree, 2)
        resultat = bilan(e, debut, fin, cpu)
        print(json.dumps({'cas': o.cas, **resultat}, ensure_ascii=False))
        print(f'Journal : {ecrire_journal(e, debut, fin, o.cas, resultat)}_*')
    finally:
        rclpy.shutdown()                    # arrête aussi le fil de ROS proprement
        fil.join(timeout=2.0)


if __name__ == '__main__':
    main()
