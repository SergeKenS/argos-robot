"""Résume les lignes « RES {...} » de banc.py : python bilan.py resultats.txt."""
import json
import sys

with open(sys.argv[1]) as fichier:
    essais = [json.loads(li[4:]) for li in fichier if li.startswith('RES ')]
print(f"{'cas':10} rejointe  médiane (m)  max (m)  au plus près d'un obstacle  contact")
for cas in dict.fromkeys(e['cas'] for e in essais):
    e = [x for x in essais if x['cas'] == cas]
    contacts = [x['contact'] for x in e if x['contact'] is not None]
    mur = min(x['mur'] for x in e)
    print(f"{cas:10} {sum(x['rejointe'] for x in e):3} / {len(e):<3} "
          f"{sorted(x['mediane'] for x in e)[len(e) // 2]:11.2f} {max(x['max'] for x in e):8.2f} "
          f"{f'{100 * mur:.0f} cm' if mur < 9 else 'aucun':>28}  "
          f"{f'{len(contacts)} (à {max(contacts)} m/s)' if contacts else 'aucun'}")
