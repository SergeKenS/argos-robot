"""Format de /argos/regard/cible : ce que voit le regard, en texte JSON (sans ROS).

Le nœud « regard » l'écrit à chaque image analysée, même sans personne ; le rôle Suivi
(étape 7c) le lit, et un faux regard peut l'écrire en simulation. Plus rien depuis SILENCE s :
le regard est arrêté ou bloqué, le lecteur doit s'arrêter. Au démarrage, le premier message
peut attendre DEMARRAGE s (cv2 à charger, première activation) : la règle du silence ne
s'applique qu'après lui.

Champs (absents quand ils n'ont pas de valeur) :
  t          heure de l'image (s, horloge du robot)
  mode       « chargement » : le regard démarre (modèles au premier suivi, ouverture de la
             caméra : 2 à 3 s), aucune image analysée encore ;
             « panne » : ncnn ou un modèle manque (détail dans /argos/journal) ;
             « cherche » : la bonne personne n'est pas dans cette image ;
             « suit » : elle y est
  sure       vrai si l'on est sûr que c'est elle ; faux pendant un doute : la regarder,
             mais ne pas avancer vers elle
  x, y       sa position estimée au sol, repère des roues (odom), en m ; absents tant que
             personne n'a été vu
  vx, vy     sa vitesse (m/s), même repère
  age        s depuis la dernière fois qu'elle a été vue (0 si « suit »)
  distance   mesurée par le LiDAR dans cette image (m)
  ecart      écart de la personne au centre de l'image (°, gauche +), pour les mesures
  personnes  nombre de personnes dans l'image
"""
import json

TOPIC = '/argos/regard/cible'
CHARGEMENT, PANNE, CHERCHE, SUIT = 'chargement', 'panne', 'cherche', 'suit'
MODES = (CHARGEMENT, PANNE, CHERCHE, SUIT)
CHAMPS = ('sure', 'x', 'y', 'vx', 'vy', 'age', 'distance', 'ecart', 'personnes')
SILENCE = 0.5           # s sans message : le regard ne répond plus
DEMARRAGE = 5.0         # s au plus avant le premier message, à l'activation

# État du robot (/argos/etat, premier mot) → tâche du regard. Un seul rôle s'en sert pour
# l'instant ; Observation ajoutera la sienne. Mêmes mots que les rôles d'argos_mission.
TACHES = {'SUIVI': 'suivre'}


def tache(etat):
    """Tâche du regard pour cet état du robot, ou None (le regard ne fait rien)."""
    mots = (etat or '').split()
    return TACHES.get(mots[0]) if mots else None


def ecrire(t, mode, **champs):
    """Texte du message ; les champs à None sont omis, les nombres arrondis au millième."""
    if mode not in MODES:
        raise ValueError(f'mode inconnu : {mode}')
    message = {'t': round(float(t), 3), 'mode': mode}
    for nom, valeur in champs.items():
        if nom not in CHAMPS:
            raise ValueError(f'champ inconnu : {nom}')
        if valeur is not None:
            message[nom] = round(float(valeur), 3) if isinstance(valeur, float) else valeur
    return json.dumps(message)


def lire(texte):
    """Le message en dictionnaire, ou None si le texte n'en est pas un."""
    try:
        message = json.loads(texte)
    except (TypeError, ValueError):
        return None
    if (not isinstance(message, dict) or message.get('mode') not in MODES
            or not isinstance(message.get('t'), (int, float))):
        return None
    return message
