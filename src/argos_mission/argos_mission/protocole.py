"""Protocole des commandes entre la page (ou tout autre client) et le répartiteur.

Ce fichier ne dépend pas de ROS : il se teste seul (test/test_protocole.py).

Commande, sur /argos/commande (std_msgs/String), deux formes acceptées :
  « appel alpha »                              à l'ancienne : aucune réponse liée
  {"id": "p7f3-12", "texte": "appel alpha"}    avec un identifiant : réponses liées

Réponses, sur /argos/reponse (std_msgs/String, JSON), pour une commande avec id :
  {"id", "statut": "recu"}   dès la réception : le répartiteur l'a en main
  {"id", "statut": "ok" | "refus" | "erreur", "texte", "etat"}   après traitement
Le statut final vient des messages signalés pendant le traitement (statut_final).
Les rôles n'ont donc rien de spécial à faire : leurs refus passent déjà par
signaler(). « ok » veut dire « accepté et lancé » : pour un appel, le robot est
parti, pas encore arrivé (l'arrivée se lit sur /argos/etat et /argos/journal).
Exception : « placer » répond quand AMCL a confirmé la position (ou après un délai).
"""
import json

# Une commande qui attend plus longtemps (s) n'est plus exécutée : le robot était
# occupé (changement de carte, redémarrage de la navigation...) et l'utilisateur
# a pu changer d'avis. Un robot qui part seul, longtemps après le clic, est un danger.
PEREMPTION = 10.0

# Au-delà de tant de commandes en attente, les suivantes sont refusées.
TAILLE_FILE = 50

# Jamais périmées : « actualiser » ne fait que republier, « repos » et « veille » arrêtent.
SANS_PEREMPTION = ('actualiser', 'repos', 'veille')

# Arrêts : passent devant les commandes en attente (bouton Veille, Annuler).
ARRETS = ('repos', 'veille')

# Commandes gardées dans la file quand un arrêt arrive : elles ne font pas bouger
# le robot. Toutes les autres, en attente, sont annulées : l'arrêt passe devant.
GARDEES_PAR_REPOS = ('actualiser', 'ajouter', 'supprimer', 'definir_patrouille')


def lire_commande(donnees):
    """Texte reçu → (identifiant ou None, texte de la commande).

    Lève ValueError si le texte ressemble à du JSON mais n'est pas une commande valide.
    """
    if not donnees.lstrip().startswith('{'):
        return None, donnees
    try:
        message = json.loads(donnees)
    except json.JSONDecodeError as erreur:
        raise ValueError(f'commande illisible : {erreur}') from None
    identifiant, texte = message.get('id'), message.get('texte')
    if not isinstance(identifiant, str) or not identifiant or not isinstance(texte, str):
        raise ValueError('commande sans « id » ou sans « texte »')
    return identifiant, texte


def statut_final(niveaux):
    """Niveaux des messages signalés pendant le traitement → statut de la réponse.

    Une erreur l'emporte. Un avertissement seul = refus ; accompagné d'une
    information, la commande a abouti avec une réserve (ex. carte chargée, mais
    points inconnus ignorés) : ok, le texte porte la réserve.
    """
    if 'erreur' in niveaux:
        return 'erreur'
    if 'avertissement' in niveaux and 'info' not in niveaux:
        return 'refus'
    return 'ok'


def premier_mot(texte):
    mots = texte.split()
    return mots[0].lower() if mots else ''


def reponse(identifiant, statut, texte='', etat=None):
    """Réponse prête à publier (texte JSON)."""
    contenu = {'id': identifiant, 'statut': statut, 'texte': texte}
    if etat is not None:
        contenu['etat'] = etat
    return json.dumps(contenu, ensure_ascii=False)


def perimee(texte, attente):
    """True si la commande a trop attendu pour être encore exécutée."""
    mot = premier_mot(texte)
    return attente > PEREMPTION and mot != '' and mot not in SANS_PEREMPTION
