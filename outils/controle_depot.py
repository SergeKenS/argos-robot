"""Contrôles de présentation du dépôt public, lancés par outils/verifier.py.

Refuse : chemins privés, valeurs provisoires, mentions d'outils d'écriture,
tirets longs, liens morts, et nombres de tests de la doc différents des tests réels.
Ne lit que les fichiers suivis par git (ce que voit un visiteur).
"""
import os
import re
import subprocess

RACINE = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))

# Motif interdit -> raison affichée.
MOTIFS = {
    r'[A-Za-z]:[/\\]Users[/\\]': 'chemin privé (Windows)',
    r'/home/\w+/': 'chemin privé (Linux)',
    r'todo\.todo': 'valeur provisoire',
    r'<!--[^>]*à ajouter': 'élément annoncé mais absent',
    r'\b(Claude|Anthropic|ChatGPT|Copilot)\b': "mention d'un outil d'écriture",
    '\u2014|\u2013': 'tiret long',
}
# Fichiers qui visent le robot lui-même : leurs chemins absolus sont voulus.
CHEMINS_PERMIS = {'deploiement/argos.service', 'outils/deployer.py'}
# Ce fichier contient les motifs : il est sauté.
SAUTES = {'outils/controle_depot.py'}


def fichiers_suivis():
    # -z : noms accentués non échappés par git.
    sortie = subprocess.run(['git', 'ls-files', '-z'], cwd=RACINE, capture_output=True,
                            text=True, encoding='utf-8', check=True).stdout
    return [f for f in sortie.split('\0') if f and f not in SAUTES]


def lire(fichier):
    """Texte du fichier, ou None s'il est binaire ou trop gros."""
    chemin = os.path.join(RACINE, fichier)
    if not os.path.isfile(chemin) or os.path.getsize(chemin) > 2_000_000:
        return None
    try:
        with open(chemin, encoding='utf-8') as f:
            return f.read()
    except UnicodeDecodeError:
        return None


def problemes_texte():
    problemes = []
    for fichier in fichiers_suivis():
        texte = lire(fichier)
        if texte is None:
            continue
        for numero, ligne in enumerate(texte.splitlines(), 1):
            for motif, raison in MOTIFS.items():
                if 'chemin privé' in raison and fichier in CHEMINS_PERMIS:
                    continue
                if re.search(motif, ligne):
                    problemes.append(f'{fichier}:{numero} : {raison}')
    return problemes


def liens_morts():
    """Liens relatifs des fichiers .md qui ne mènent à aucun fichier du dépôt."""
    problemes = []
    for fichier in fichiers_suivis():
        if not fichier.endswith('.md'):
            continue
        for numero, ligne in enumerate((lire(fichier) or '').splitlines(), 1):
            for cible in re.findall(r'\]\(([^)\s]+)\)', ligne):
                if re.match(r'(https?:|mailto:|#)', cible):
                    continue
                chemin = os.path.join(RACINE, os.path.dirname(fichier), cible.split('#')[0])
                if not os.path.exists(chemin):
                    problemes.append(f'{fichier}:{numero} : lien mort ({cible})')
    return problemes


def problemes_comptes(comptes):
    """Compare les nombres de tests de la doc aux tests réels.

    comptes : tests réussis par étape, dans l'ordre argos_mission, argos_base,
    argos_vision, argos_simulation, page web.
    """
    mission, base, vision, simulation, page = comptes
    total = sum(comptes)
    attendus = {
        'README.md': rf'{total} tests, dont {page} sur la page web',
        'docs/ARCHITECTURE.md': (rf'Tests sans robot \({total} : {mission} `argos_mission`, '
                                 rf'{base} `argos_base`, {vision} `argos_vision`,\s+'
                                 rf'{simulation} `argos_simulation`, {page} page web\)'),
    }
    problemes = []
    for fichier, motif in attendus.items():
        texte = lire(fichier)
        if texte is None:
            problemes.append(f'{fichier} : fichier absent')
        elif not re.search(motif, texte):
            problemes.append(f'{fichier} : nombre de tests à mettre à jour ({total} tests, '
                             f'dont {page} page web)')
    return problemes
