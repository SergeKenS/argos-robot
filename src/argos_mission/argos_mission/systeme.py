"""Redémarrer le programme du robot, ou éteindre le Pi (menu ⏻ de la page).

Le robot tourne dans le service systemd « argos » (essais/raspberry/argos.service).
L'ordre part dans DELAI s, par systemd-run : la réponse à la commande a le temps
d'arriver à la page, et l'ordre ne meurt pas avec le programme qu'il arrête.
Sans le service (simulation, lancement à la main) : refusé.

Sans import ROS : se teste seul (test/test_systeme.py).
"""
import os
import subprocess

SERVICE = '/etc/systemd/system/argos.service'
DELAI = 2      # s avant l'ordre

ORDRES = {
    'redemarrer': ['systemctl', 'restart', 'argos'],
    'eteindre': ['systemctl', 'poweroff'],
}


def disponible():
    """Vrai si le robot est lancé par le service argos (sinon, rien à redémarrer)."""
    return os.path.exists(SERVICE)


def programmer(action):
    """Programme « redemarrer » ou « eteindre » dans DELAI s. Erreur : son message, sinon None."""
    if not disponible():
        return 'Impossible ici : le robot n\'est pas lancé par le service « argos ».'
    commande = ['sudo', '-n', 'systemd-run', f'--on-active={DELAI}'] + ORDRES[action]
    try:
        resultat = subprocess.run(commande, capture_output=True, text=True, timeout=10)
    except (OSError, subprocess.TimeoutExpired) as erreur:
        return f'Ordre refusé par le système : {erreur}'
    if resultat.returncode != 0:
        return f'Ordre refusé par le système : {resultat.stderr.strip()[-200:]}'
    return None
