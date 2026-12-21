"""Vérification avant de pousser : tous les tests qui tournent sans robot.

  1. Code du robot, sans ROS (pytest) : répartiteur, rôles, protocole des
     commandes, nœuds de argos_base (tourelle avec faux ESP32...), vision (argos_vision),
     banc de simulation (argos_simulation : parcours, vue, bilan).
  2. Style du code Python (flake8, mêmes règles que colcon test).
  3. Page web dans un vrai navigateur contre le robot factice (Playwright) :
     chaque bouton, la tête, les pannes, la reconnexion.

Usage (depuis la racine du dépôt) : python outils/verifier.py
Code de sortie 0 seulement si tout est vert. Ce qui ne peut pas tourner ici
(Gazebo, matériel) : simulation sur le PC Ubuntu et outils/recette_robot.py.
"""
import os
import subprocess
import sys
import time

RACINE = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
# test_copyright, test_flake8, test_pep257 : générés par ament, ils demandent ROS.
# Le style est vérifié par l'étape 2 à la place.
SANS_AMENT = ['--ignore=src/argos_mission/test/test_copyright.py',
              '--ignore=src/argos_mission/test/test_flake8.py',
              '--ignore=src/argos_mission/test/test_pep257.py']
ETAPES = [
    ('Code du robot (argos_mission)',
     [sys.executable, '-m', 'pytest', '-q', 'src/argos_mission/test', *SANS_AMENT]),
    ('Code du robot (argos_base)', [sys.executable, '-m', 'pytest', '-q', 'src/argos_base/test']),
    ('Vision (argos_vision)', [sys.executable, '-m', 'pytest', '-q', 'src/argos_vision/test']),
    ('Banc de simulation (argos_simulation)',
     [sys.executable, '-m', 'pytest', '-q', 'src/argos_simulation/test']),
    ('Style Python (flake8)',
     # Paquets entiers (lancements, tests, page compris) : comme colcon test sur le Pi.
     [sys.executable, '-m', 'flake8', '--max-line-length', '99', '--exclude', '__pycache__',
      'src/argos_mission', 'src/argos_base', 'src/argos_vision', 'src/argos_web',
      'src/argos_simulation', 'outils']),
    # Processus à part : le robot factice remplace rclpy pour tout le processus.
    ('Page web + robot factice',
     [sys.executable, '-m', 'pytest', '-q', 'src/argos_web/test/test_page.py']),
]


def main():
    sys.stdout.reconfigure(encoding='utf-8')
    resultats = []
    for nom, commande in ETAPES:
        print(f'\n=== {nom} ===', flush=True)
        debut = time.monotonic()
        code = subprocess.call(commande, cwd=RACINE)
        resultats.append((nom, code == 0, time.monotonic() - debut))
    print('\n=== Bilan ===')
    for nom, ok, duree in resultats:
        print(f'{"✔" if ok else "✘"} {nom} ({duree:.0f} s)')
    tout_vert = all(ok for _, ok, _ in resultats)
    print('VERT' if tout_vert else 'ROUGE : ne pas pousser')
    sys.exit(0 if tout_vert else 1)


if __name__ == '__main__':
    main()
