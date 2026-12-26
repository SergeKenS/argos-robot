"""Recette du robot réel : chaque maillon vérifié depuis le PC, résultat écrit.

Passe par rosbridge (port 9090), comme la page : ce qui est vert ici marche
pour la page. Sans option, AUCUN mouvement : liaison, page, répartiteur,
santé, carte, LiDAR, odométrie, caméra, ESP32 de la tête, page dans un vrai
navigateur. Avec --tete : la tête bouge de quelques degrés (comme Manuel et
Service). Avec --roues : le robot avance de quelques centimètres (espace
dégagé ou robot sur cales ; une confirmation est demandée).

Usage (depuis la racine du dépôt, robot allumé et démarré) :
  python outils/recette_robot.py                   vérifications sans mouvement
  python outils/recette_robot.py --tete            + tête (petits angles)
  python outils/recette_robot.py --tete --roues    + roues (quelques cm)
  python outils/recette_robot.py --hote 192.168.2.50
Rapport : essais/recettes/<date>_<heure>.md (vert ✔ / rouge ✘ par maillon,
avec ce qu'il faut faire quand c'est rouge). Code de sortie 0 si tout est vert.
Dépendances : pip install websockets (playwright en plus pour l'essai de la page).
"""
import argparse
import datetime
import json
import math
import os
import queue
import sys
import threading
import time
import urllib.request

from websockets.sync.client import connect

RACINE = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
DOSSIER_RAPPORTS = os.path.join(RACINE, 'essais', 'recettes')
VECTEUR = 'geometry_msgs/msg/Vector3'
CHAINE = 'std_msgs/msg/String'


# =============================================================================
# Petit client rosbridge (protocole v2, comme roslib.js)
# =============================================================================

class Rosbridge:
    """Connexion rosbridge : abonnements (files de messages), publications."""

    def __init__(self, url):
        """Se connecte ; lève OSError si le robot ne répond pas."""
        self.ws = connect(url, open_timeout=5, max_size=None)
        self.files = {}
        self.annonces = set()
        self.numero = 0
        self.verrou = threading.Lock()
        threading.Thread(target=self._lire, daemon=True).start()

    def _lire(self):
        try:
            for texte in self.ws:
                message = json.loads(texte)
                if message.get('op') == 'publish':
                    file = self.files.get(message['topic'])
                    if file is not None:
                        file.put((time.monotonic(), message['msg']))
                elif message.get('op') == 'service_response':
                    file = self.files.get('service:' + str(message.get('id')))
                    if file is not None:
                        file.put((time.monotonic(), message))
        except Exception:  # connexion fermée : les attentes finiront en délai dépassé
            pass

    def _envoyer(self, message):
        with self.verrou:
            self.ws.send(json.dumps(message))

    def abonner(self, topic, type_, throttle=0):
        """File des messages reçus sur ce topic à partir de maintenant."""
        if topic not in self.files:
            self.files[topic] = queue.Queue()
            self._envoyer({'op': 'subscribe', 'topic': topic, 'type': type_,
                           'throttle_rate': throttle})
        return self.files[topic]

    def publier(self, topic, type_, message):
        if topic not in self.annonces:
            self.annonces.add(topic)
            self._envoyer({'op': 'advertise', 'topic': topic, 'type': type_})
            time.sleep(0.3)        # laisse rosbridge créer l'éditeur
        self._envoyer({'op': 'publish', 'topic': topic, 'msg': message})

    def service(self, nom, type_, arguments, delai=5.0):
        self.numero += 1
        ident = f'recette-service-{self.numero}'
        file = self.files['service:' + ident] = queue.Queue()
        self._envoyer({'op': 'call_service', 'id': ident, 'service': nom, 'type': type_,
                       'args': arguments})
        return attendre(file, delai)

    def fermer(self):
        self.ws.close()


def attendre(file, delai, condition=lambda m: True):
    """Premier message de la file qui remplit la condition, ou None après « delai » s."""
    fin = time.monotonic() + delai
    while True:
        reste = fin - time.monotonic()
        if reste <= 0:
            return None
        try:
            _, message = file.get(timeout=reste)
        except queue.Empty:
            return None
        if condition(message):
            return message


# =============================================================================
# Rapport
# =============================================================================

class Rapport:
    """Liste des maillons vérifiés : nom, résultat, détail, quoi faire si rouge."""

    def __init__(self, hote):
        """Rapport vide."""
        self.hote = hote
        self.lignes = []
        self.debut = datetime.datetime.now()

    def noter(self, nom, ok, detail='', remede=''):
        self.lignes.append((nom, ok, detail, '' if ok else remede))
        signe = '✔' if ok else '✘'
        print(f'{signe} {nom} : {detail}' + ('' if ok or not remede else f'\n    → {remede}'))
        return ok

    def sauter(self, nom, raison):
        self.lignes.append((nom, None, raison, ''))
        print(f'· {nom} : {raison}')

    @property
    def vert(self):
        return all(ok is not False for _, ok, _, _ in self.lignes)

    def ecrire(self, options):
        os.makedirs(DOSSIER_RAPPORTS, exist_ok=True)
        chemin = os.path.join(DOSSIER_RAPPORTS, self.debut.strftime('%Y-%m-%d_%H%M') + '.md')
        rouges = sum(1 for _, ok, _, _ in self.lignes if ok is False)
        texte = [f'# Recette du robot, {self.debut:%Y-%m-%d %H:%M}', '',
                 f'Robot : `{self.hote}` · options : {options or "aucune (sans mouvement)"}',
                 f'Résultat : **{"VERT" if self.vert else f"ROUGE ({rouges} maillon(s))"}**', '',
                 '| | Maillon | Détail | Quoi faire |', '|---|---|---|---|']
        for nom, ok, detail, remede in self.lignes:
            signe = '✔' if ok else ('✘' if ok is False else '·')
            texte.append(f'| {signe} | {nom} | {detail} | {remede} |')
        with open(chemin, 'w', encoding='utf-8') as fichier:
            fichier.write('\n'.join(texte) + '\n')
        return chemin


# =============================================================================
# Vérifications
# =============================================================================

def verifier_page_http(r, hote):
    try:
        with urllib.request.urlopen(f'http://{hote}:8080/noyau/commandes.js', timeout=5) as rep:
            ok = rep.status == 200
    except OSError as erreur:
        return r.noter('Page web (port 8080)', False, str(erreur),
                       'Serveur de la page arrêté, ou ancienne page installée : '
                       'recompiler argos_web (colcon build) et relancer le robot.')
    return r.noter('Page web (port 8080)', ok,
                   'nouvelle page servie' if ok else 'réponse inattendue',
                   'Recompiler argos_web et relancer le robot.')


def verifier_repartiteur(r, ros):
    # Carte : republiée sur « actualiser » ; abonnement avant la commande.
    ros.abonner('/argos/carte', 'nav_msgs/msg/OccupancyGrid', 1000)
    reponses = ros.abonner('/argos/reponse', CHAINE)
    etat = ros.abonner('/argos/etat', CHAINE)
    ident = f'recette-{int(time.time())}'
    ros.publier('/argos/commande', CHAINE,
                {'data': json.dumps({'id': ident, 'texte': 'actualiser'})})
    lues = []

    def la_notre(m):
        donnees = json.loads(m['data'])
        if donnees.get('id') == ident:
            lues.append(donnees['statut'])
            return donnees['statut'] not in ('recu',)
        return False
    finale = attendre(reponses, 5.0, la_notre)
    if finale is None:
        return r.noter('Répartiteur (commandes)', False, f'réponses reçues : {lues or "aucune"}',
                       'Le répartiteur ne répond pas : regarder ~/argos_journaux/nav/robot.log '
                       'sur le Pi, relancer le robot.')
    statut = json.loads(finale['data'])['statut']
    r.noter('Répartiteur (commandes)', statut == 'ok' and 'recu' in lues,
            f'« actualiser » : {" puis ".join(lues)}',
            'Réponse inattendue : voir le journal du robot.')
    message = attendre(etat, 3.0)
    r.noter('État du robot (/argos/etat)', message is not None,
            message['data'] if message else 'rien reçu après « actualiser »',
            'Le répartiteur ne republie pas son état.')


def verifier_sante(r, ros):
    sante = attendre(ros.abonner('/argos/sante', CHAINE), 3.0)
    if not r.noter('Santé du robot (/argos/sante)', sante is not None,
                   'reçue' if sante else 'rien en 3 s',
                   'Ancien répartiteur installé (recompiler argos_mission), '
                   'ou répartiteur bloqué.'):
        return None
    s = json.loads(sante['data'])
    r.noter('Navigation (Nav2)', s['navigation'] in ('active', 'inactive'), str(s['navigation']),
            'Nav2 absent : attendre 1 min après le démarrage, '
            'sinon relancer le robot (robot.launch.py).')
    r.noter('Roues (odométrie fraîche)', s['roues'], 'oui' if s['roues'] else 'non',
            'Carte moteurs : alimentation, câble USB, nœud pont_moteurs.')
    r.noter('LiDAR (mesures fraîches)', s['lidar'], 'oui' if s['lidar'] else 'non',
            'Câble du LiDAR, nœud rplidar, alimentation.')
    r.noter('Tête (ESP32 répond)', s['tete'] == 'ok', str(s['tete']),
            'muette : câble USB de l\'ESP32 / croquis ; absente : nœud tourelle arrêté '
            '(journal du robot).')
    if s['place']:
        r.noter('Robot placé sur la carte', True, 'oui')
    else:
        r.sauter('Robot placé sur la carte',
                 'non : à placer depuis la page (Service, « Placer le robot »)')
    return s


def verifier_flux(r, ros):
    carte = attendre(ros.abonner('/argos/carte', 'nav_msgs/msg/OccupancyGrid', 1000), 5.0)
    r.noter('Carte (/argos/carte)', carte is not None,
            f'{carte["info"]["width"]} x {carte["info"]["height"]} cellules' if carte is not None
            else 'rien en 5 s',
            'map_server ou répartiteur : voir le journal.')
    scan = attendre(ros.abonner('/scan', 'sensor_msgs/msg/LaserScan', 500), 3.0)
    r.noter('LiDAR (/scan via rosbridge)', scan is not None and len(scan.get('ranges', [])) > 0,
            f'{len(scan.get("ranges", []))} mesures' if scan is not None else 'rien en 3 s',
            'Voir le témoin LiDAR.')
    odom = attendre(ros.abonner('/odom', 'nav_msgs/msg/Odometry', 200), 3.0)
    r.noter('Odométrie (/odom via rosbridge)', odom is not None,
            'reçue' if odom else 'rien en 3 s', 'Voir le témoin Roues.')
    etat_tete = attendre(ros.abonner('/argos/tete/etat', CHAINE), 6.0)
    r.noter('Tête (/argos/tete/etat)', etat_tete is not None and etat_tete['data'] == 'ok',
            etat_tete['data'] if etat_tete else 'rien en 6 s',
            'Nœud tourelle absent ou ancien (recompiler argos_base).')


def verifier_camera(r, hote):
    try:
        with urllib.request.urlopen(f'http://{hote}:8081/flux', timeout=8) as rep:
            type_ = rep.headers.get('Content-Type', '')
            debut = rep.read(4096)
        ok = 'multipart' in type_ and b'\xff\xd8' in debut
        r.noter('Caméra (flux MJPEG, port 8081)', ok,
                f'{type_}, image JPEG {"reçue" if ok else "absente"}',
                'Caméra débranchée ou nœud camera arrêté.')
    except OSError as erreur:
        r.noter('Caméra (flux MJPEG, port 8081)', False, str(erreur),
                'Nœud camera arrêté (journal du robot) ou caméra débranchée.')


def angles_vers(ros, file, cible, delai=3.0, tolerance=1.5):
    """Dernier angle reçu une fois la cible atteinte (ou None)."""
    return attendre(file, delai, lambda m: abs(m['x'] - cible[0]) <= tolerance
                    and abs(m['y'] - cible[1]) <= tolerance)


def verifier_tete(r, ros):
    angles = ros.abonner('/argos/tete/angles', VECTEUR)
    # 1. Angles visés (bouton Recentrer, suivi).
    for cible in ((15.0, 0.0), (-15.0, 0.0), (0.0, 10.0), (0.0, 0.0)):
        ros.publier('/argos/tete/viser', VECTEUR, {'x': cible[0], 'y': cible[1], 'z': 0.0})
        atteint = angles_vers(ros, angles, cible)
        r.noter(f'Tête : viser {cible[0]:+.0f}°, {cible[1]:+.0f}°', atteint is not None,
                (f'atteint ({atteint["x"]:.1f}°, {atteint["y"]:.1f}°)' if atteint
                 else 'non atteint en 3 s'),
                'Lignes P absentes : croquis suivi_fluide.ino, câble, ou nœud tourelle.')
    # 2. Vitesse tenue (croix et joystick de Manuel et Service) : 30 °/s pendant 0,6 s.
    while not angles.empty():
        angles.get()
    for _ in range(6):
        ros.publier('/argos/tete/vitesse', VECTEUR, {'x': 30.0, 'y': 0.0, 'z': 0.0})
        time.sleep(0.1)
    bouge = attendre(angles, 2.0, lambda m: m['x'] > 5.0)
    r.noter('Tête : vitesse tenue (comme la croix I J K L)', bouge is not None,
            f'lacet {bouge["x"]:.1f}°' if bouge else 'la tête n\'a pas tourné',
            'Chemin vitesse → tourelle à vérifier (journal du nœud tourelle).')
    ros.publier('/argos/tete/viser', VECTEUR, {'x': 0.0, 'y': 0.0, 'z': 0.0})
    angles_vers(ros, angles, (0.0, 0.0))


def verifier_roues(r, ros):
    reponse = input('Le robot va AVANCER d\'environ 10 cm. Espace dégagé ? (oui/non) ')
    if reponse.strip().lower() != 'oui':
        r.sauter('Roues : avancer', 'refusé par l\'opérateur')
        return
    reponses = ros.abonner('/argos/reponse', CHAINE)
    odom = ros.abonner('/odom', 'nav_msgs/msg/Odometry', 100)

    def commande(texte):
        ident = f'recette-{texte}-{int(time.time() * 1000)}'
        ros.publier('/argos/commande', CHAINE, {'data': json.dumps({'id': ident, 'texte': texte})})
        m = attendre(reponses, 8.0, lambda m: json.loads(m['data']).get('id') == ident
                     and json.loads(m['data'])['statut'] != 'recu')
        return json.loads(m['data'])['statut'] if m else 'sans réponse'

    statut = commande('manuel')
    if not r.noter('Roues : prendre les commandes', statut == 'ok', statut,
                   'Le rôle Manuel refuse : voir le toast de la page.'):
        return
    depart = attendre(odom, 2.0)
    for _ in range(10):        # 0,1 m/s pendant 1 s
        ros.publier('/argos/manuel/corps', 'geometry_msgs/msg/Twist',
                    {'linear': {'x': 0.1, 'y': 0.0, 'z': 0.0},
                     'angular': {'x': 0.0, 'y': 0.0, 'z': 0.0}})
        time.sleep(0.1)
    for _ in range(10):        # freinage
        ros.publier('/argos/manuel/corps', 'geometry_msgs/msg/Twist',
                    {'linear': {'x': 0.0, 'y': 0.0, 'z': 0.0},
                     'angular': {'x': 0.0, 'y': 0.0, 'z': 0.0}})
        time.sleep(0.1)
    while not odom.empty():
        odom.get()
    arrivee = attendre(odom, 2.0)
    commande('repos')
    if depart is None or arrivee is None:
        r.noter('Roues : avancer', False, 'pas d\'odométrie',
                'Carte moteurs : voir le témoin Roues.')
        return
    p0, p1 = depart['pose']['pose']['position'], arrivee['pose']['pose']['position']
    distance = math.hypot(p1['x'] - p0['x'], p1['y'] - p0['y'])
    r.noter('Roues : avancer', distance > 0.03, f'{distance * 100:.1f} cm parcourus',
            'Ordres reçus mais roues immobiles : alimentation moteurs, pont_moteurs.')


def verifier_page_navigateur(r, hote):
    """La vraie page dans un vrai navigateur, contre le vrai rosbridge."""
    try:
        from playwright.sync_api import sync_playwright
    except ImportError:
        r.sauter('Page dans un navigateur', 'playwright absent (pip install playwright)')
        return
    with sync_playwright() as p:
        nav = None
        for canal in ('chrome', 'msedge', None):
            try:
                nav = p.chromium.launch(channel=canal) if canal else p.chromium.launch()
                break
            except Exception:  # navigateur absent : on essaie le suivant
                continue
        if nav is None:
            r.sauter('Page dans un navigateur', 'aucun navigateur Chromium')
            return
        page = nav.new_page()
        erreurs = []
        page.on('pageerror', lambda e: erreurs.append(str(e)))
        page.goto(f'http://{hote}:8080/#service')
        try:
            page.wait_for_function("!document.body.classList.contains('deconnecte') && "
                                   "!document.body.classList.contains('robot-attente')",
                                   timeout=10000)
            relie = True
        except Exception:  # délai dépassé : la page n'a pas eu signe de vie du robot
            relie = False
        time.sleep(2)
        temoins = page.eval_on_selector_all(
            '#sante .temoin', 'ts => ts.map(t => `${t.dataset.nom} ${t.dataset.niveau}`)')
        etiquette = page.inner_text('#etiquette-etat')
        nav.close()
    r.noter('Page : reliée au robot', relie, f'étiquette {etiquette} ; ' + ', '.join(temoins),
            'La page n\'a pas reçu la santé du robot : rosbridge ou répartiteur.')
    r.noter('Page : aucune erreur JavaScript', not erreurs, '; '.join(erreurs) or 'aucune',
            'Erreur dans la page : à corriger avant usage.')


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--hote', default='argos-pi.local', help='adresse du robot')
    parser.add_argument('--tete', action='store_true', help='faire bouger la tête (petits angles)')
    parser.add_argument('--roues', action='store_true', help='faire avancer le robot (~10 cm)')
    options = parser.parse_args()
    sys.stdout.reconfigure(encoding='utf-8')
    r = Rapport(options.hote)

    verifier_page_http(r, options.hote)
    try:
        ros = Rosbridge(f'ws://{options.hote}:9090')
        r.noter('Liaison rosbridge (port 9090)', True, 'connectée')
    except OSError as erreur:
        r.noter('Liaison rosbridge (port 9090)', False, str(erreur),
                'Robot éteint, autre Wi-Fi, ou rosbridge arrêté (relancer le robot).')
        print(f'\nRapport : {r.ecrire(sys.argv[1:])}')
        sys.exit(1)
    verifier_repartiteur(r, ros)
    verifier_sante(r, ros)
    verifier_flux(r, ros)
    verifier_camera(r, options.hote)
    if options.tete:
        verifier_tete(r, ros)
    else:
        r.sauter('Tête en mouvement', 'non demandé (--tete)')
    if options.roues:
        verifier_roues(r, ros)
    else:
        r.sauter('Roues en mouvement', 'non demandé (--roues)')
    ros.fermer()
    verifier_page_navigateur(r, options.hote)

    chemin = r.ecrire(' '.join(sys.argv[1:]))
    print(f'\n{"VERT" if r.vert else "ROUGE"} · rapport : {os.path.relpath(chemin, RACINE)}')
    sys.exit(0 if r.vert else 1)


if __name__ == '__main__':
    main()
