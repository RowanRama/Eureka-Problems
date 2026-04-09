"""
Probabilistic Road Map (PRM) path planner for 2-D environments.

Reference: https://www.osrobotics.org/osr/planning/path_planning.html
"""

import numpy as np
import networkx as nx
from typing import Optional, List, Tuple

from .environment_2d import Environment


class PRM:
    """
    Probabilistic Roadmap planner.

    Parameters
    ----------
    env           : Environment   - 2-D environment with collision checking
    n_samples     : int           - number of random samples to draw
    connection_radius : float     - maximum distance to attempt edge connections
    """

    def __init__(
        self,
        env: Environment,
        n_samples: int = 20,
        connection_radius: float = 3.0,
    ):
        self.env = env
        self.n_samples = n_samples
        self.connection_radius = connection_radius

        self.graph: nx.Graph = nx.Graph()
        self.nodes: List[Tuple[float, float]] = []  # (x, y) for each node id

    # ------------------------------------------------------------------
    # Build PRM
    # ------------------------------------------------------------------
    def build(self) -> None:
        """
        Sample the free configuration space and connect nearby nodes.

        Algorithm (BUILD_PRM):
            1. Draw n_samples random configurations.
            2. Discard any sample in collision.
            3. For each free sample, find all existing nodes within
               connection_radius.
            4. Attempt to add a straight-line edge to each neighbour;
               accept only if the segment is collision-free.
        """
        self.graph.clear()
        self.nodes = []

        # --- sampling phase ---
        free_samples: List[Tuple[float, float]] = []
        attempts = 0
        max_attempts = self.n_samples * 20
        while len(free_samples) < self.n_samples and attempts < max_attempts:
            x = np.random.uniform(0, self.env.width)
            y = np.random.uniform(0, self.env.height)
            if not self.env.check_collision(x, y):
                free_samples.append((x, y))
            attempts += 1

        # add nodes to graph
        for idx, (x, y) in enumerate(free_samples):
            self.graph.add_node(idx, pos=(x, y))
            self.nodes.append((x, y))

        # --- connection phase ---
        pts = np.array(self.nodes)
        for i in range(len(pts)):
            xi, yi = pts[i]
            dists = np.hypot(pts[:, 0] - xi, pts[:, 1] - yi)
            neighbours = np.where((dists > 0) & (dists <= self.connection_radius))[0]
            for j in neighbours:
                if self.graph.has_edge(i, int(j)):
                    continue
                xj, yj = pts[j]
                if self.env.check_segment(xi, yi, xj, yj):
                    self.graph.add_edge(
                        i, int(j),
                        weight=float(dists[j])
                    )

    # ------------------------------------------------------------------
    # Query
    # ------------------------------------------------------------------
    def query(
        self,
        x_start: float,
        y_start: float,
        x_goal: float,
        y_goal: float,
    ) -> Optional[List[Tuple[float, float]]]:
        """
        Connect start and goal to the roadmap and find the shortest path.

        Returns
        -------
        List of (x, y) waypoints from start to goal, or None if no path found.
        """
        if self.env.check_collision(x_start, y_start):
            raise ValueError("Start configuration is in collision.")
        if self.env.check_collision(x_goal, y_goal):
            raise ValueError("Goal configuration is in collision.")

        pts = np.array(self.nodes)

        # temporary node ids
        start_id = len(self.nodes)
        goal_id = len(self.nodes) + 1

        self.graph.add_node(start_id, pos=(x_start, y_start))
        self.graph.add_node(goal_id, pos=(x_goal, y_goal))

        # connect start to roadmap
        dists_s = np.hypot(pts[:, 0] - x_start, pts[:, 1] - y_start)
        for idx in np.argsort(dists_s):
            d = dists_s[idx]
            if d > self.connection_radius * 2:
                break
            xn, yn = self.nodes[idx]
            if self.env.check_segment(x_start, y_start, xn, yn):
                self.graph.add_edge(start_id, int(idx), weight=float(d))

        # connect goal to roadmap
        dists_g = np.hypot(pts[:, 0] - x_goal, pts[:, 1] - y_goal)
        for idx in np.argsort(dists_g):
            d = dists_g[idx]
            if d > self.connection_radius * 2:
                break
            xn, yn = self.nodes[idx]
            if self.env.check_segment(x_goal, y_goal, xn, yn):
                self.graph.add_edge(goal_id, int(idx), weight=float(d))

        # shortest path via Dijkstra
        path = None
        try:
            if nx.has_path(self.graph, start_id, goal_id):
                node_path = nx.shortest_path(
                    self.graph, start_id, goal_id, weight='weight'
                )
                path = []
                for nid in node_path:
                    pos = self.graph.nodes[nid]['pos']
                    path.append(pos)
        except nx.NetworkXNoPath:
            path = None
        finally:
            # clean up temporary nodes
            self.graph.remove_node(start_id)
            self.graph.remove_node(goal_id)

        return path

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------
    def path_length(self, path: List[Tuple[float, float]]) -> float:
        """Euclidean length of a waypoint path."""
        if path is None or len(path) < 2:
            return 0.0
        pts = np.array(path)
        return float(np.sum(np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))))

    def plot_roadmap(self, ax=None):
        """Draw PRM nodes and edges on ax."""
        import matplotlib.pyplot as plt
        if ax is None:
            ax = plt.gca()
        pts = np.array(self.nodes)
        if len(pts) == 0:
            return
        # edges
        for u, v in self.graph.edges():
            if u >= len(self.nodes) or v >= len(self.nodes):
                continue
            x_vals = [self.nodes[u][0], self.nodes[v][0]]
            y_vals = [self.nodes[u][1], self.nodes[v][1]]
            ax.plot(x_vals, y_vals, color='#aab4c8', linewidth=0.5, zorder=2)
        # nodes
        ax.scatter(pts[:, 0], pts[:, 1], s=8, color='#5b7fa6', zorder=3)

    def plot_path(self, path: List[Tuple[float, float]], ax=None,
                  color='#e05c2a', linewidth=2.5, label='Path', zorder=6):
        """Draw a waypoint path as a coloured line."""
        import matplotlib.pyplot as plt
        if ax is None:
            ax = plt.gca()
        if path is None or len(path) < 2:
            return
        xs = [p[0] for p in path]
        ys = [p[1] for p in path]
        ax.plot(xs, ys, color=color, linewidth=linewidth,
                label=label, zorder=zorder, solid_capstyle='round')
