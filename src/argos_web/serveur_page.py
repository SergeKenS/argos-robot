"""Serveur de la page web (port 8080) : fichiers du dossier web/, sans cache périmé.

Le serveur intégré de Python (python3 -m http.server) laisse le navigateur
réutiliser ses copies sans redemander : après une mise à jour du robot, une
page pourrait mélanger anciens et nouveaux fichiers et ne plus marcher.
Ici, chaque fichier est revérifié à chaque chargement (Cache-Control: no-cache) :
réponse « 304, pas changé » si le navigateur a déjà la bonne version, donc
presque rien à transmettre.

Usage : python3 serveur_page.py <port> <dossier>   (lancé par argos_web.launch.py)
"""
import sys
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer


class Page(SimpleHTTPRequestHandler):
    """Fichiers statiques, à revérifier à chaque chargement."""

    def end_headers(self):
        self.send_header('Cache-Control', 'no-cache')
        super().end_headers()


def main():
    port, dossier = int(sys.argv[1]), sys.argv[2]
    serveur = ThreadingHTTPServer(('', port), partial(Page, directory=dossier))
    print(f'Page web servie sur le port {port} ({dossier})', flush=True)
    serveur.serve_forever()


if __name__ == '__main__':
    main()
