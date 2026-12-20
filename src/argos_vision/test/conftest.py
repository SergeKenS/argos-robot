"""Réglage commun des tests : rend le paquet argos_vision importable.

Lancer depuis n'importe où, par exemple : python3 -m pytest src/argos_vision/test
Ni ROS ni ncnn ni modèles : ce qui en dépend est remplacé par des faux.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
