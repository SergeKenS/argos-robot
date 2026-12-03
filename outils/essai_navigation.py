"""Essai de navigation sur le vrai robot : une série de trajets, et des chiffres.

Envoie « appel <point> » (ou « base ») l'un après l'autre, comme la page, et
mesure pour chaque trajet : réussi ou non, durée, écart entre l'arrivée (AMCL) et
le point visé. Sert à comparer deux réglages de Nav2 sur les mêmes trajets.

Le robot ROULE SEUL : espace dégagé, quelqu'un à côté. Ctrl+C = « veille ».

Usage (depuis la racine du dépôt, robot démarré et placé) :
  python outils/essai_navigation.py                       tous les points, 1 tour
  python outils/essai_navigation.py --tours 3 --points couloir salon base
  python outils/essai_navigation.py --hote 192.168.2.50
Rapport : essais/recettes/navigation_<date>_<heure>.md
"""
import argparse
import datetime
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(__file__))
from recette_robot import attendre, CHAINE, DOSSIER_RAPPORTS, Rosbridge  # noqa: E402

DUREE_MAX = 180.0        # s : un trajet plus long est compté en échec


def lire_json(message):
    try:
        return json.loads(message['data'])
    except (ValueError, KeyError, TypeError):
        return None


class Essai:
    """Connexion au robot, envoi des commandes, suivi de l'état et de la position."""

    def __init__(self, hote):
        """Se connecte et s'abonne à ce qu'il faut suivre."""
        self.ros = Rosbridge(f'ws://{hote}:9090')
        self.reponses = self.ros.abonner('/argos/reponse', CHAINE)
        self.etats = self.ros.abonner('/argos/etat', CHAINE)
        self.points = self.ros.abonner('/argos/points', CHAINE)
        self.poses = self.ros.abonner('/amcl_pose', 'geometry_msgs/msg/PoseWithCovarianceStamped')
        self.numero = 0

    def commande(self, texte, delai=15.0):
        """Envoie une commande ; renvoie (statut, texte) de la réponse finale."""
        self.numero += 1
        ident = f'essai-{int(time.time())}-{self.numero}'
        message = {'data': json.dumps({'id': ident, 'texte': texte})}
        self.ros.publier('/argos/commande', CHAINE, message)
        fin = attendre(self.reponses, delai, lambda m: (lire_json(m) or {}).get('id') == ident
                       and lire_json(m)['statut'] != 'recu')
        if fin is None:
            return 'sans réponse', ''
        donnees = lire_json(fin)
        return donnees['statut'], donnees.get('texte', '')

    def liste_points(self):
        self.commande('actualiser')
        message = attendre(self.points, 5.0)
        return (lire_json(message) or {}).get('points', {}) if message else {}

    def derniere_pose(self):
        pose = None
        while not self.poses.empty():
            _, pose = self.poses.get()
        return pose

    def trajet(self, nom, cible):
        """Un trajet ; renvoie un dict de mesures."""
        while not self.etats.empty():
            self.etats.get()
        debut = time.monotonic()
        statut, texte = self.commande('base' if nom == 'base' else f'appel {nom}')
        if statut != 'ok':
            return {'point': nom, 'reussi': False, 'duree': 0.0, 'ecart': None,
                    'detail': f'commande {statut} : {texte}'}
        resultat, detail, pose = None, '', None
        while time.monotonic() - debut < DUREE_MAX:
            message = attendre(self.etats, 1.0)
            pose = self.derniere_pose() or pose
            if message is None:
                continue
            etat = message['data']
            if etat.startswith('ECHEC'):
                resultat, detail = False, etat
                break
            if etat == 'VEILLE':
                resultat, detail = True, 'arrivé'
                break
        if resultat is None:
            self.commande('veille')
            resultat, detail = False, f'plus de {DUREE_MAX:.0f} s'
        time.sleep(1.5)                       # dernière position d'AMCL après l'arrêt
        pose = self.derniere_pose() or pose
        ecart = None
        if pose is not None:
            p = pose['pose']['pose']['position']
            ecart = math.hypot(p['x'] - cible['x'], p['y'] - cible['y'])
        return {'point': nom, 'reussi': resultat, 'duree': time.monotonic() - debut,
                'ecart': ecart, 'detail': detail}


def ecrire_rapport(resultats, options):
    os.makedirs(DOSSIER_RAPPORTS, exist_ok=True)
    maintenant = datetime.datetime.now()
    chemin = os.path.join(DOSSIER_RAPPORTS, f'navigation_{maintenant:%Y-%m-%d_%H%M}.md')
    reussis = sum(1 for r in resultats if r['reussi'])
    lignes = [f'# Essai de navigation, {maintenant:%Y-%m-%d %H:%M}', '',
              f'Note : {options.note or "-"}', '',
              f'**{reussis} / {len(resultats)} trajets réussis**', '',
              '| Point | Résultat | Durée | Écart à l\'arrivée | Détail |',
              '|---|---|---|---|---|']
    for r in resultats:
        ecart = f'{r["ecart"] * 100:.0f} cm' if r['ecart'] is not None else '?'
        lignes.append(f'| {r["point"]} | {"✔" if r["reussi"] else "✘"} | {r["duree"]:.0f} s | '
                      f'{ecart} | {r["detail"]} |')
    with open(chemin, 'w', encoding='utf-8') as fichier:
        fichier.write('\n'.join(lignes) + '\n')
    return chemin


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--hote', default='argos-pi.local')
    parser.add_argument('--points', nargs='*',
                        help='points dans l\'ordre (défaut : tous, puis base)')
    parser.add_argument('--tours', type=int, default=1)
    parser.add_argument('--note', default='', help='réglage essayé (écrit dans le rapport)')
    options = parser.parse_args()
    sys.stdout.reconfigure(encoding='utf-8')
    essai = Essai(options.hote)
    points = essai.liste_points()
    if not points:
        sys.exit('Aucun point reçu du robot.')
    ordre = options.points or [n for n in points if n != 'base'] + ['base']
    inconnus = [n for n in ordre if n not in points]
    if inconnus:
        sys.exit(f'Points inconnus : {", ".join(inconnus)}')
    resultats = []
    try:
        for tour in range(options.tours):
            for nom in ordre:
                r = essai.trajet(nom, points[nom])
                resultats.append(r)
                ecart = f'{r["ecart"] * 100:.0f} cm' if r['ecart'] is not None else '?'
                print(f'{"✔" if r["reussi"] else "✘"} tour {tour + 1} {nom:10s} '
                      f'{r["duree"]:5.0f} s écart {ecart:>6s}  {r["detail"]}', flush=True)
    except KeyboardInterrupt:
        print('\nInterrompu : veille.')
        essai.commande('veille')
    if resultats:
        chemin = ecrire_rapport(resultats, options)
        reussis = sum(1 for r in resultats if r['reussi'])
        print(f'\n{reussis} / {len(resultats)} réussis · rapport : {chemin}')
    essai.ros.fermer()


if __name__ == '__main__':
    main()
