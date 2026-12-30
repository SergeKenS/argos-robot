# Essais : non-régression en simulation

Scripts de bout en bout, lancés sur la machine de la simulation (PC Ubuntu). Ils parlent
au répartiteur comme la page web (`/argos/commande`) et vérifient ce qu'il publie
(`/argos/etat`, `/argos/journal`). Usage en tête de chaque script et dans
[ARCHITECTURE.md](../../docs/ARCHITECTURE.md) (liste de non-régression).

```
export ROS_DOMAIN_ID=42                            # domaine de la simulation (pas celui du robot)
python3 essais/architecture/non_regression.py      # toute la liste
python3 essais/architecture/carto_repetee.py 5     # 5 cartographies de suite
```

- `non_regression.py` : passe la liste de non-régression (simulation lancée par
  `ros2 launch argos_mission argos.launch.py gazebo_gui:=false`, carte par défaut
  `maison_sim`, robot non placé). Ajoute le point `cible`, place le robot à la base ;
  sauvegarde les points de la carte avant, les remet après.
- `carto_repetee.py N` : enchaîne N cartographies (enregistrer puis abandonner), pour
  traquer une panne intermittente vue le 2026-11-13.
