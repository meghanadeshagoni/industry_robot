"""Map and path planning: occupancy grid, A* search and path smoothing."""
import heapq
import math

import numpy as np

from config import ARENA_HALF, GRID_RES, INFLATE, KNOWN_OBSTACLES, STATIONS, HOME

SQRT2 = math.sqrt(2)
MOVES = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
         (-1, -1, SQRT2), (-1, 1, SQRT2), (1, -1, SQRT2), (1, 1, SQRT2)]


class OccupancyGrid:
    """2-D grid over the arena: 1 = blocked (obstacle + safety margin), 0 = free."""

    def __init__(self, empty=False):
        self.n = int(round(2 * ARENA_HALF / GRID_RES))
        self.grid = np.zeros((self.n, self.n), dtype=np.uint8)
        if empty:
            return
        m = int(math.ceil(INFLATE / GRID_RES))          # keep away from the walls
        self.grid[:m, :] = 1
        self.grid[-m:, :] = 1
        self.grid[:, :m] = 1
        self.grid[:, -m:] = 1
        for ob in KNOWN_OBSTACLES:
            self.add_rect(*ob)

    def copy(self):
        """Return an independent copy of this grid."""
        g = OccupancyGrid(empty=True)
        g.grid = self.grid.copy()
        return g

    def to_cell(self, x, y):
        """Convert a world position (x, y) to a grid cell (row, col)."""
        c = int((x + ARENA_HALF) / GRID_RES)
        r = int((y + ARENA_HALF) / GRID_RES)
        return (min(max(r, 0), self.n - 1), min(max(c, 0), self.n - 1))

    def to_world(self, r, c):
        """Convert a grid cell (row, col) to the world position of its centre."""
        return (-ARENA_HALF + (c + 0.5) * GRID_RES, -ARENA_HALF + (r + 0.5) * GRID_RES)

    def add_rect(self, cx, cy, sx, sy):
        """Mark a rectangle (plus safety margin) as blocked."""
        r0, c0 = self.to_cell(cx - sx / 2 - INFLATE, cy - sy / 2 - INFLATE)
        r1, c1 = self.to_cell(cx + sx / 2 + INFLATE, cy + sy / 2 + INFLATE)
        self.grid[r0:r1 + 1, c0:c1 + 1] = 1

    def _circle_mask(self, cx, cy, radius):
        """Return a mask of the cells inside a circle."""
        rs, cs = np.indices(self.grid.shape)
        xs = -ARENA_HALF + (cs + 0.5) * GRID_RES
        ys = -ARENA_HALF + (rs + 0.5) * GRID_RES
        return (xs - cx) ** 2 + (ys - cy) ** 2 <= radius ** 2

    def add_circle(self, cx, cy, radius):
        """Mark a circle as blocked (used for newly detected obstacles)."""
        self.grid[self._circle_mask(cx, cy, radius)] = 1

    def circle_free(self, cx, cy, radius):
        """Return True if no cell inside the circle is blocked."""
        return not self.grid[self._circle_mask(cx, cy, radius)].any()

    def blocked(self, r, c):
        """Return True if the cell is outside the grid or blocked."""
        return not (0 <= r < self.n and 0 <= c < self.n) or self.grid[r, c] == 1

    def nearest_free(self, cell, max_radius=6):
        """If the robot stands inside a freshly marked zone, plan from the closest free cell."""
        if not self.blocked(*cell):
            return cell
        r, c = cell
        for radius in range(1, max_radius + 1):
            for dr in range(-radius, radius + 1):
                for dc in range(-radius, radius + 1):
                    if not self.blocked(r + dr, c + dc):
                        return (r + dr, c + dc)
        return None


def astar(grid, start, goal):
    """Find the shortest grid path from start to goal with A*; None if no path."""
    if start is None or grid.blocked(*goal):
        return None
    h = lambda a: math.hypot(a[0] - goal[0], a[1] - goal[1])
    open_heap = [(h(start), start)]
    g = {start: 0.0}
    parent = {}
    closed = set()
    while open_heap:
        _, cur = heapq.heappop(open_heap)
        if cur in closed:
            continue
        if cur == goal:
            path = [cur]
            while cur in parent:
                cur = parent[cur]
                path.append(cur)
            return path[::-1]
        closed.add(cur)
        for dr, dc, cost in MOVES:
            nr, nc = cur[0] + dr, cur[1] + dc
            if grid.blocked(nr, nc):
                continue
            if dr and dc and (grid.blocked(cur[0] + dr, cur[1]) or grid.blocked(cur[0], cur[1] + dc)):
                continue                                  # no squeezing past corners
            ng = g[cur] + cost
            if ng < g.get((nr, nc), float("inf")):
                g[(nr, nc)] = ng
                parent[(nr, nc)] = cur
                heapq.heappush(open_heap, (ng + h((nr, nc)), (nr, nc)))
    return None


def line_of_sight(grid, a, b):
    """Return True if the straight line between two cells is free."""
    steps = int(max(abs(b[0] - a[0]), abs(b[1] - a[1])) * 2) + 1
    for k in range(steps + 1):
        t = k / steps
        if grid.blocked(int(round(a[0] + (b[0] - a[0]) * t)),
                        int(round(a[1] + (b[1] - a[1]) * t))):
            return False
    return True


def smooth_path(grid, path):
    """Remove waypoints that can be skipped with a clear straight line."""
    if len(path) < 3:
        return path
    out, i = [path[0]], 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not line_of_sight(grid, path[i], path[j]):
            j -= 1
        out.append(path[j])
        i = j
    return out


def plan(grid, start_xy, goal_xy):
    """Plan a route between two world positions; returns (cells, waypoints)."""
    start = grid.nearest_free(grid.to_cell(*start_xy))
    path = astar(grid, start, grid.to_cell(*goal_xy))
    if path is None:
        return None, None
    waypoints = [grid.to_world(*c) for c in smooth_path(grid, path)[1:]] or [goal_xy]
    waypoints[-1] = goal_xy
    return path, waypoints


def mission_targets():
    """Return the stop points in order: every station, then home."""
    return [s["inspect"] for s in STATIONS] + [HOME]


def all_reachable(grid, start_xy):
    """Return True if every station and home can be reached from start_xy."""
    start = grid.nearest_free(grid.to_cell(*start_xy))
    return start is not None and all(
        astar(grid, start, grid.to_cell(*t)) is not None for t in mission_targets())


def route_points(grid, start_xy):
    """Return the full planned route through all targets, for drawing."""
    pts, cur = [], grid.nearest_free(grid.to_cell(*start_xy))
    for t in mission_targets():
        goal = grid.to_cell(*t)
        path = astar(grid, cur, goal)
        if path:
            pts += [grid.to_world(*c) for c in path]
            cur = goal
    return pts
