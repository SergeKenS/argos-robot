#!/bin/bash
# Tous les cas, N fois (3 par défaut), 8 à la fois. Docker seul suffit, sous Windows aussi
# (Git Bash). Réseau coupé : aucun ordre ne peut atteindre le vrai robot.
#   bash serie.sh 5 > resultats.txt && python bilan.py resultats.txt
export MSYS_NO_PATHCONV=1
cd "$(dirname "$0")"
export DEPOT="$(cd ../../.. && (pwd -W 2> /dev/null || pwd))"
docker build -q -t argos-banc-suivi . > /dev/null || exit 1
for n in $(seq "${1:-3}"); do
  for cas in ligne cartons porte couloir etroit surprise passant demitour; do echo "$cas"; done
done | xargs -P 8 -I CAS docker run --rm --network none -v "$DEPOT:/depot:ro" \
  argos-banc-suivi bash /depot/essais/suivi_personne/banc/lancer.sh CAS
