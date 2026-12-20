"""Installe la branche courante sur le robot et le relance, en une commande.

Étapes (chacune s'arrête net si elle échoue, rien n'est forcé) :
  0. vérifie le code (outils/verifier.py : tests et style, environ 2 min) ;
     rouge : rien n'est envoyé au robot ;
  1. copie les cartes du robot (~/argos_cartes sur le Pi, hors dépôt) dans
     sauvegardes/argos_cartes de ce PC (dossier ignoré par git) ;
  2. envoie la branche au Pi (git push par SSH, sans toucher à GitHub) ;
  3. sur le Pi : fusion « fast-forward » seulement ; si elle devait écraser un
     changement local du Pi, git refuse et le script s'arrête ;
  4. arrête le robot, recompile argos_base, argos_vision, argos_mission, argos_web
     et relance (essais/navigation/nav.sh) ;
  5. attend que la page et le répartiteur répondent.
Ensuite : python outils/recette_robot.py --tete

Usage (depuis la racine du dépôt, robot allumé) :
  python outils/deployer.py                  carte « maison »
  python outils/deployer.py --carte atelier
"""
import argparse
import os
import subprocess
import sys
import time
import urllib.request

HOTE = 'serge@argos-pi.local'
DEPOT_PI = '/home/serge/Documents/Projet/argos_ws'
CLE = os.path.expanduser('~/.ssh/id_ed25519_argos')
SSH = ['ssh', '-i', CLE, '-o', 'ConnectTimeout=10', HOTE]


def lancer(commande, **options):
    print('$ ' + ' '.join(commande), flush=True)
    return subprocess.run(commande, **options)


def sur_le_pi(script):
    """Exécute un script bash sur le Pi ; renvoie (code, sortie)."""
    resultat = lancer(SSH + [f'bash -lc {quoter(script)}'], capture_output=True, text=True,
                      encoding='utf-8', errors='replace')
    sortie = (resultat.stdout + resultat.stderr).strip()
    if sortie:
        print(sortie)
    return resultat.returncode, sortie


def quoter(texte):
    return "'" + texte.replace("'", "'\\''") + "'"


def arreter(message):
    print(f'\n✘ {message}')
    sys.exit(1)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--carte', default='maison', help='carte chargée au démarrage')
    options = parser.parse_args()
    sys.stdout.reconfigure(encoding='utf-8')
    racine = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
    os.chdir(racine)
    branche = subprocess.check_output(['git', 'branch', '--show-current'], text=True).strip()

    # 0. Vérification : jamais de code rouge sur le robot.
    if lancer([sys.executable, os.path.join('outils', 'verifier.py')]).returncode:
        arreter('Vérification rouge (voir le bilan ci-dessus) : rien n\'a été envoyé.')

    # 1. Sauvegarde des cartes du robot, avant tout changement.
    os.makedirs('sauvegardes', exist_ok=True)
    if lancer(['scp', '-q', '-r', '-i', CLE, '-o', 'ConnectTimeout=10',
               f'{HOTE}:argos_cartes', 'sauvegardes']).returncode:
        arreter('Sauvegarde des cartes impossible (robot éteint, ou ~/argos_cartes absent) : '
                'rien n\'a été envoyé.')

    # 2. Envoi de la branche.
    env = dict(os.environ, GIT_SSH_COMMAND=f'ssh -i "{CLE}" -o ConnectTimeout=10')
    if lancer(['git', 'push', f'ssh://{HOTE}{DEPOT_PI}',
               f'{branche}:refs/remotes/windows/{branche}'], env=env).returncode:
        arreter('Envoi impossible : robot éteint, autre Wi-Fi, ou clé SSH absente.')

    # 3. Fusion sur le Pi (fast-forward seulement ; changements locaux gardés).
    code, _ = sur_le_pi(f'cd {DEPOT_PI} && echo "Branche du Pi : $(git branch --show-current)" '
                        f'&& git status --short && git merge --ff-only windows/{branche}')
    if code:
        arreter('Fusion refusée sur le Pi (voir ci-dessus) : rien n\'a été changé.')

    # 4. Arrêt, compilation, relance.
    code, sortie = sur_le_pi(f'cd {DEPOT_PI} && bash essais/navigation/nav.sh stop '
                             f'&& bash essais/navigation/nav.sh start {options.carte}')
    if code or 'Failed' in sortie:
        arreter('Compilation ou lancement en échec : ~/argos_claude/nav/build.log sur le Pi.')

    # 5. Attente : page servie et répartiteur qui publie.
    hote = HOTE.split('@')[1]
    for _ in range(60):
        try:
            with urllib.request.urlopen(f'http://{hote}:8080/noyau/commandes.js', timeout=2):
                print(f'\n✔ Robot relancé. Page : http://{hote}:8080')
                print('Ensuite : python outils/recette_robot.py --tete')
                return
        except OSError:
            time.sleep(2)
    arreter('La page ne répond pas après 2 min : ~/argos_claude/nav/robot.log sur le Pi.')


if __name__ == '__main__':
    main()
