import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.patches import Polygon
from matplotlib.collections import PatchCollection


def _cross2d(ax, ay, bx, by):
    return ax * by - ay * bx


def _segments_intersect(ax, ay, bx, by, cx, cy, dx, dy):
    """Return True if segment AB intersects segment CD."""
    abx, aby = bx - ax, by - ay
    d1 = _cross2d(abx, aby, cx - ax, cy - ay)
    d2 = _cross2d(abx, aby, dx - ax, dy - ay)
    cdx, cdy = dx - cx, dy - cy
    d3 = _cross2d(cdx, cdy, ax - cx, ay - cy)
    d4 = _cross2d(cdx, cdy, bx - cx, by - cy)

    if (d1 > 0) != (d2 > 0) and (d3 > 0) != (d4 > 0):
        return True

    def on_seg(px, py, qx, qy, rx, ry):
        return (min(px, rx) <= qx <= max(px, rx) and
                min(py, ry) <= qy <= max(py, ry))

    if d1 == 0 and on_seg(ax, ay, cx, cy, bx, by):
        return True
    if d2 == 0 and on_seg(ax, ay, dx, dy, bx, by):
        return True
    if d3 == 0 and on_seg(cx, cy, ax, ay, dx, dy):
        return True
    if d4 == 0 and on_seg(cx, cy, bx, by, dx, dy):
        return True

    return False


class TriangularObstacle(object):

    def __init__(self, x0, y0, x1, y1, x2, y2):
        self.x0 = x0
        self.y0 = y0
        self.x1 = x1
        self.y1 = y1
        self.x2 = x2
        self.y2 = y2

        self.A = np.zeros((3,2))
        self.C = np.zeros(3)

        a = x1 - x0
        b = y1 - y0
        c = x2 - x0
        d = y2 - y0
        if -b*c + a*d > 0:
            self.A[0, :] = -b, a
        else:
            self.A[0, :] = b, -a
        self.C[0] = np.dot(self.A[0, :], np.array([x0,y0]))

        a = x2 - x1
        b = y2 - y1
        c = x0 - x1
        d = y0 - y1
        if -b*c + a*d > 0:
            self.A[1, :] = -b, a
        else:
            self.A[1, :] = b, -a
        self.C[1] = np.dot(self.A[1, :], np.array([x1,y1]))

        a = x0 - x2
        b = y0 - y2
        c = x1 - x2
        d = y1 - y2
        if -b*c + a*d > 0:
            self.A[2, :] = -b, a
        else:
            self.A[2, :] = b, -a
        self.C[2] = np.dot(self.A[2, :], np.array([x2,y2]))


    def contains(self, x, y):
        r = np.dot(self.A, np.array([x,y])) - self.C
        return all([i>0 for i in r])

    def plot(self, ax, color='gray', alpha=0.6):
        ax.plot([self.x0,self.x1], [self.y0,self.y1], "r" , linewidth = 2)
        ax.plot([self.x1,self.x2], [self.y1,self.y2], "r" , linewidth = 2)
        ax.plot([self.x2,self.x0], [self.y2,self.y0], "r" , linewidth = 2)
        


class Environment(object):

    def __init__(self, width: float = 10.0, height: float = 6.0, n_obs: int = 5):
        self.width = float(width)
        self.height = float(height)
        self.n_obs = n_obs
        self.obstacles: list[TriangularObstacle] = []
        for i in range(n_obs):
            x0 = np.random.rand()*width
            y0 = np.random.rand()*height
            x1 = np.random.rand()*width
            y1 = np.random.rand()*height
            x2 = np.random.rand()*width
            y2 = np.random.rand()*height
            self.obstacles.append(TriangularObstacle(x0, y0, x1, y1, x2, y2))

    def check_collision(self, x: float, y: float) -> bool:
        if x < 0 or x > self.width or y < 0 or y > self.height:
            return True
        for obs in self.obstacles:
            if obs.contains(x, y):
                return True
        return False

    def check_segment(self, x1: float, y1: float,
                      x2: float, y2: float) -> bool:
        if self.check_collision(x1, y1) or self.check_collision(x2, y2):
            return False
        for obs in self.obstacles:
            verts = [(obs.x0, obs.y0), (obs.x1, obs.y1), (obs.x2, obs.y2)]
            for i in range(3):
                ex1, ey1 = verts[i]
                ex2, ey2 = verts[(i + 1) % 3]
                if _segments_intersect(x1, y1, x2, y2, ex1, ey1, ex2, ey2):
                    return False
        return True

    def random_query(self, max_attempts: int = 1000):
        for _ in range(max_attempts):
            xs = np.random.uniform(0, self.width)
            ys = np.random.uniform(0, self.height)
            xg = np.random.uniform(0, self.width)
            yg = np.random.uniform(0, self.height)
            if (not self.check_collision(xs, ys) and
                    not self.check_collision(xg, yg)):
                return xs, ys, xg, yg
        return None

    def plot(self, ax=None):
        if ax is None:
            ax = plt.gca()
        ax.set_xlim(0, self.width)
        ax.set_ylim(0, self.height)
        ax.set_aspect('equal')
        ax.set_facecolor('#f0f4f8')
        # workspace border
        border = plt.Rectangle((0, 0), self.width, self.height,
                                fill=False, edgecolor='black', linewidth=2)
        ax.add_patch(border)
        for obs in self.obstacles:
            obs.plot(ax)

    def plot_query(self, x_start, y_start, x_goal, y_goal, ax=None):
        """Plot start (green) and goal (red) positions."""
        if ax is None:
            ax = plt.gca()
        ax.plot(x_start, y_start, 'go', markersize=10, zorder=5, label='Start')
        ax.plot(x_goal, y_goal, 'r*', markersize=14, zorder=5, label='Goal')
