"""Bilan d'un essai de suivi en simulation, à partir de la VÉRITÉ de Gazebo. Sans ROS.

Chaque mesure (10 par seconde, heure de la simulation) est un dict :
  t                  s depuis le début de l'essai
  rx, ry, rcap       où est vraiment le robot (monde)
  px, py             où est vraiment la personne (monde)
  vue                la caméra la voit (vue.py)
  etat               état du robot (/argos/etat)
  v, w               vitesses du robot (odométrie)
  mur                m entre le centre du robot et l'obstacle le plus proche vu par le
                     LiDAR, la personne exclue

Ce qui compte pour un suivi fiable (critères repris des travaux sur le suivi d'une personne
par un robot : garder la distance, ne jamais la heurter, ne pas la perdre, la retrouver) :
  distance_*         robot-personne pendant le suivi (centres), visée 1,5 m
  dans_la_plage      part du suivi entre PLAGE[0] et PLAGE[1] m
  contact            nombre de fois où le robot touche la personne (centres à moins de
                     CONTACT m, contour du robot et jambes compris)
  vue_pct            part du suivi où la caméra la voit
  pertes             fois où elle n'est plus vue pendant plus de PERTE s ; et pour chacune,
                     le temps pour la revoir (None : jamais revue)
  mur_min            le plus près d'un obstacle (m) ; le coin avant est à 0,203 m du centre
  arrivee            distance finale entre le robot et la personne, et réussite : elle est
                     vue à la fin, à moins de PLAGE[1] m
"""
import math

import numpy as np

PLAGE = (1.0, 2.5)      # m : distance acceptable pendant le suivi (visée 1,5 m)
CONTACT = 0.42          # m entre centres : avant du robot (0,19) + jambe (0,16 + 0,06)
PERTE = 0.8             # s sans la voir : comptée comme perdue (= CACHEE du suivi)


def bilan(mesures, journal=()):
    """Résumé (dict) d'une liste de mesures ; journal : textes de /argos/journal."""
    suivi = [m for m in mesures if (m['etat'] or '').startswith('SUIVI')
             and m['etat'] != 'SUIVI choix']
    if not suivi:
        return {'erreur': 'aucune mesure pendant le suivi'}
    d = np.array([math.dist((m['rx'], m['ry']), (m['px'], m['py'])) for m in suivi])
    vue = [m['vue'] for m in suivi]
    pas = np.median(np.diff([m['t'] for m in suivi])) if len(suivi) > 1 else 0.1
    fin = mesures[-1]
    distance_fin = math.dist((fin['rx'], fin['ry']), (fin['px'], fin['py']))
    resultat = {
        'duree_suivi': round(suivi[-1]['t'] - suivi[0]['t'], 1),
        'distance_mediane': round(float(np.median(d)), 2),
        'distance_p90': round(float(np.percentile(d, 90)), 2),
        'distance_min': round(float(d.min()), 2),
        'distance_max': round(float(d.max()), 2),
        'dans_la_plage': round(float(np.mean((d >= PLAGE[0]) & (d <= PLAGE[1]))), 3),
        'contact': int(np.sum(np.diff(np.concatenate([[0], (d < CONTACT).astype(int)])) == 1)),
        'vue_pct': round(float(np.mean(vue)), 3),
        'pertes': pertes([m['t'] for m in suivi], vue, pas),
        'mur_min': round(min(m['mur'] for m in suivi), 3),
        'vitesse_max': round(max(abs(m['v']) for m in suivi), 2),
        'parcouru': round(float(sum(math.dist((a['rx'], a['ry']), (b['rx'], b['ry']))
                                    for a, b in zip(suivi, suivi[1:]))), 1),
        'distance_fin': round(distance_fin, 2),
        'reussite': bool(fin['vue'] and distance_fin <= PLAGE[1]),
        'etat_final': fin['etat'],
        'messages': sorted({texte for texte in journal if texte.startswith('Suivi')}),
    }
    return resultat


def pertes(temps, vue, pas):
    """[(début, durée sans la voir ou None si jamais revue)] pour chaque perte > PERTE s."""
    liste, debut = [], None
    for t, v in zip(temps, vue):
        if not v and debut is None:
            debut = t
        elif v and debut is not None:
            if t - debut > PERTE:
                liste.append((round(debut, 1), round(t - debut, 1)))
            debut = None
    if debut is not None and temps[-1] - debut + pas > PERTE:
        liste.append((round(debut, 1), None))
    return liste
