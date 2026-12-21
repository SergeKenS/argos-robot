"""Réglage commun des tests : rend le paquet argos_simulation importable (ni ROS ni Gazebo).

  python3 -m pytest src/argos_simulation/test
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
