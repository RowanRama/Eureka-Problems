"""
prm_planner
===========
A Python package implementing PRM path planning and path shortcutting
for 2-D environments, based on the OSR Robotics course.

Public API
----------
- environment_2d.Environment
- prm.PRM
- shortcutting.shortcut_path
"""

from .environment_2d import Environment, TriangularObstacle
from .prm import PRM
from .shortcutting import shortcut_path, path_length

__all__ = [
    "Environment",
    "TriangularObstacle",
    "PRM",
    "shortcut_path",
    "path_length",
]

__version__ = "0.1.0"
