"""
Path shortcutting post-processing for collision-free paths.

Reference: https://osrobotics.org/osr/planning/post_processing.html
"""

import numpy as np
from typing import List, Tuple, Optional

from .environment_2d import Environment


def shortcut_path(
    env: Environment,
    path: List[Tuple[float, float]],
    max_iter: int = 200,
    seed: Optional[int] = None,
) -> List[Tuple[float, float]]:
    """
    Post-process a collision-free waypoint path by repeatedly attempting
    random shortcuts.

    Algorithm (PATH_SHORTCUTTING):
        FOR rep = 1 TO max_iter
            Pick two random waypoint indices i < j
            IF the straight segment [path[i], path[j]] is collision-free THEN
                Replace path[i+1 .. j-1] with the straight segment
                (i.e., remove intermediate waypoints)

    Parameters
    ----------
    env      : Environment              - used for collision checking
    path     : list of (x, y) tuples    - input collision-free path
    max_iter : int                      - number of shortcut attempts
    seed     : int or None              - RNG seed (for reproducibility)

    Returns
    -------
    Shortened collision-free path (list of (x, y) tuples).
    """
    if path is None or len(path) < 3:
        return path  # nothing to shorten

    rng = np.random.default_rng(seed)
    current = list(path)  # mutable copy

    for _ in range(max_iter):
        n = len(current)
        if n < 3:
            break

        # pick two distinct indices i < j
        i = int(rng.integers(0, n - 1))
        j = int(rng.integers(i + 1, n))

        if j - i < 2:
            continue  # no intermediate nodes to remove

        xi, yi = current[i]
        xj, yj = current[j]

        if env.check_segment(xi, yi, xj, yj):
            # shortcut accepted – remove intermediate waypoints
            current = current[:i + 1] + current[j:]

    return current


def path_length(path: List[Tuple[float, float]]) -> float:
    """Euclidean arc-length of a waypoint path."""
    if path is None or len(path) < 2:
        return 0.0
    pts = np.array(path)
    return float(np.sum(np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))))
