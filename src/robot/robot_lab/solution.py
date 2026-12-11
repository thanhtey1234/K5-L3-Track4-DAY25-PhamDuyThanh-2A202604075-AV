"""Your code for the Robot branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.
Grids are indexed ``occ[i, j]`` with ``i`` along x and ``j`` along y (see ``world.GridSpec``).

TODO 1  fk_2link, ik_2link                 arm kinematics (2 revolute joints)
TODO 2  inflate_grid, scan_to_grid         occupancy grid from a LiDAR scan
TODO 3  astar                              grid planner, 8-connected
TODO 4  rrt_star                           sampling planner
TODO 5  shortcut, path_curvature           smoothing and the curvature it leaves
TODO 6  pure_pursuit                       steering law for a unicycle
TODO 7  navigate                           closed loop: follow a path until goal / contact / timeout
Bonus   navigate_replan                    plan on your own LiDAR map and replan while driving
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .world import (DT, ROBOT_RADIUS, V_MAX, W_MAX, GridSpec, grid_segment_free, lidar_scan, resample,
                    unicycle_step, wrap)

__all__ = ["fk_2link", "ik_2link", "inflate_grid", "scan_to_grid", "astar", "rrt_star", "shortcut",
           "path_curvature", "pure_pursuit", "navigate", "navigate_replan"]


# ============================================================================ TODO 1 · arm kinematics
def fk_2link(q, l1: float = 0.4, l2: float = 0.3) -> np.ndarray:
    """Forward kinematics of a planar arm with two revolute joints, base at the origin.

    Args:
        q: Joint angles ``(q1, q2)``; ``q2`` is measured relative to link 1.
        l1, l2: Link lengths (m).

    Returns:
        End-effector position ``array([x, y])``.
    """
    # BEGIN TODO 1
    q1, q2 = np.asarray(q, float)
    return np.array([l1 * math.cos(q1) + l2 * math.cos(q1 + q2),
                     l1 * math.sin(q1) + l2 * math.sin(q1 + q2)])
    # END TODO 1


def ik_2link(x: float, y: float, l1: float = 0.4, l2: float = 0.3, elbow_up: bool = True):
    """Analytic inverse kinematics of the same arm.

    Returns:
        ``array([q1, q2])`` that reaches ``(x, y)``, or ``None`` if the point is out of reach.
        ``elbow_up=True`` picks the solution with ``q2 <= 0`` (elbow above the line base -> target for a target on +x).
        Both angles wrapped to ``[-pi, pi)``.
    """
    # BEGIN TODO 1
    c2 = (x * x + y * y - l1 * l1 - l2 * l2) / (2 * l1 * l2)
    if not math.isfinite(c2) or c2 < -1 - 1e-12 or c2 > 1 + 1e-12:
        return None
    q2 = math.acos(float(np.clip(c2, -1, 1))) * (-1 if elbow_up else 1)
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return wrap(np.array([q1, q2]))
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    g = np.asarray(occ, bool)
    out = g.copy()
    if radius <= 0:
        return out
    r = int(math.ceil(radius / res))
    nx, ny = g.shape
    for di in range(-min(r, nx - 1), min(r, nx - 1) + 1):
        for dj in range(-min(r, ny - 1), min(r, ny - 1) + 1):
            if (di * di + dj * dj) * res * res > radius * radius + 1e-12:
                continue
            out[max(0, di):nx + min(0, di), max(0, dj):ny + min(0, dj)] |= \
                g[max(0, -di):nx - max(0, di), max(0, -dj):ny - max(0, dj)]
    return out
    # END TODO 2


def scan_to_grid(ranges, angles, pose, spec: GridSpec, max_range: float = 6.0, inflate: float = 0.0, occ=None):
    """Mark the end point of every beam that hit something (``range < max_range``) as occupied, then inflate.

    Args:
        ranges, angles: From ``world.lidar_scan`` (angles relative to the robot heading).
        pose: Robot pose ``(x, y, yaw)`` at the time of the scan.
        spec: Grid geometry; end points outside the grid are ignored.
        inflate: Inflation radius (m) applied with ``inflate_grid``.
        occ: Optional existing grid (hits before inflation) to add to; it is not modified.

    Returns:
        ``(hits, occ_inflated)``: the raw hit grid (use it as ``occ`` for the next scan) and the inflated grid.
    """
    # BEGIN TODO 2
    hits = np.zeros(spec.shape, bool) if occ is None else np.asarray(occ, bool).copy()
    ranges, angles = np.asarray(ranges, float), np.asarray(angles, float)
    good = np.isfinite(ranges) & np.isfinite(angles) & (ranges >= 0) & (ranges < max_range)
    bearings = angles[good] + pose[2]
    x = pose[0] + ranges[good] * np.cos(bearings)
    y = pose[1] + ranges[good] * np.sin(bearings)
    # A small tolerance keeps exact cell boundaries stable under sin/cos roundoff.
    i = np.floor((x - spec.x0) / spec.res + 1e-10).astype(int)
    j = np.floor((y - spec.y0) / spec.res + 1e-10).astype(int)
    inside = (i >= 0) & (j >= 0) & (i < spec.nx) & (j < spec.ny)
    hits[i[inside], j[inside]] = True
    return hits, inflate_grid(hits, spec.res, inflate)
    # END TODO 2


# ============================================================================ TODO 3 · A*
def astar(occ, start, goal):
    """A* on an 8-connected grid.

    Moves cost 1 (straight) or sqrt(2) (diagonal); a diagonal move is allowed only if both side cells are free
    (no corner cutting). Use an admissible heuristic (octile or Euclidean distance).

    Args:
        occ: Bool grid, ``True`` = blocked.
        start, goal: Cells ``(i, j)``.

    Returns:
        ``(path, n_expanded)``: list of cells from start to goal inclusive (``None`` if no path or if start/goal
        is blocked or outside the grid) and the number of cells popped from the open list.
    """
    # BEGIN TODO 3
    occ = np.asarray(occ, bool)
    start, goal = tuple(start), tuple(goal)
    nx, ny = occ.shape
    def inside(c):
        return 0 <= c[0] < nx and 0 <= c[1] < ny
    if not inside(start) or not inside(goal) or occ[start] or occ[goal]:
        return None, 0
    def h(c):
        dx, dy = abs(c[0] - goal[0]), abs(c[1] - goal[1])
        return max(dx, dy) + (math.sqrt(2) - 1) * min(dx, dy)
    scores, parent = {start: 0.0}, {}
    opened, closed, expanded = [(h(start), 0.0, start)], set(), 0
    moves = [(di, dj, math.hypot(di, dj)) for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj]
    while opened:
        _, cost, c = heapq.heappop(opened)
        if c in closed or cost > scores[c] + 1e-12:
            continue
        closed.add(c)
        expanded += 1
        if c == goal:
            path = [c]
            while c != start:
                c = parent[c]
                path.append(c)
            return path[::-1], expanded
        for di, dj, dc in moves:
            n = (c[0] + di, c[1] + dj)
            if not inside(n) or occ[n] or n in closed:
                continue
            if di and dj and (occ[c[0] + di, c[1]] or occ[c[0], c[1] + dj]):
                continue
            alt = cost + dc
            if alt + 1e-12 < scores.get(n, math.inf):
                scores[n], parent[n] = alt, c
                heapq.heappush(opened, (alt + h(n), alt, n))
    return None, expanded
    # END TODO 3


# ============================================================================ TODO 4 · RRT*
def rrt_star(is_free, start, goal, bounds, rng, n_iter: int = 1500, step: float = 0.5, radius: float = 1.0,
             goal_bias: float = 0.1, goal_tol: float = 0.3):
    """RRT* in the plane.

    Each iteration: sample a point (the goal with probability ``goal_bias``, else uniform in ``bounds``), steer
    from the nearest node at most ``step`` m towards it, and if ``is_free(nearest, new)``:
    choose the parent among the nodes within ``radius`` that gives the lowest cost-to-come through a free segment,
    then rewire those neighbours through the new node when that lowers their cost.
    Keep iterating after the goal is first reached (that is what makes it RRT*, not RRT).

    Args:
        is_free: ``is_free(a, b) -> bool`` for the straight segment ``a -> b``.
        start, goal: ``(x, y)``.
        bounds: ``(xmin, ymin, xmax, ymax)``.
        rng: ``np.random.Generator`` (use only this for randomness).
        goal_tol: A node within this distance of the goal with a free segment to it can finish the path.

    Returns:
        ``(path, info)``: ``path`` is an ``(N, 2)`` array from start to exactly ``goal`` (``None`` if not found);
        ``info = {"n_nodes": int, "cost": float (path length, inf if none), "first_iter": int or None}``
        where ``first_iter`` is the iteration at which the goal was first reached.
    """
    # BEGIN TODO 4
    start, goal = np.asarray(start, float), np.asarray(goal, float)
    xmin, ymin, xmax, ymax = bounds
    nodes = np.empty((n_iter + 1, 2))
    nodes[0] = start
    parents = np.full(n_iter + 1, -1, int)
    costs = np.full(n_iter + 1, math.inf)
    costs[0] = 0.0
    children = [set() for _ in range(n_iter + 1)]
    n, first_iter = 1, None
    candidates = []
    if np.linalg.norm(start - goal) <= goal_tol and is_free(start, goal):
        candidates.append(0)
        first_iter = 0
    for iteration in range(n_iter):
        sample = goal if rng.random() < goal_bias else rng.uniform([xmin, ymin], [xmax, ymax])
        distances = np.linalg.norm(nodes[:n] - sample, axis=1)
        nearest = int(np.argmin(distances))
        length = distances[nearest]
        if length < 1e-12:
            continue
        new = nodes[nearest] + (sample - nodes[nearest]) * min(1.0, step / length)
        if not is_free(nodes[nearest], new):
            continue
        dn = np.linalg.norm(nodes[:n] - new, axis=1)
        near = np.flatnonzero(dn <= radius)
        parent, new_cost = nearest, costs[nearest] + dn[nearest]
        # Cheapest collision-free parent, including the nearest even if radius < step.
        for j in near[np.argsort(costs[near] + dn[near], kind="stable")]:
            if costs[j] + dn[j] >= new_cost - 1e-12:
                break
            if is_free(nodes[j], new):
                parent, new_cost = int(j), costs[j] + dn[j]
                break
        nodes[n], parents[n], costs[n] = new, parent, new_cost
        children[parent].add(n)
        for j in near:
            if j == 0 or costs[n] + dn[j] >= costs[j] - 1e-12:
                continue
            if not is_free(new, nodes[j]):
                continue
            children[parents[j]].remove(int(j))
            parents[j] = n
            children[n].add(int(j))
            delta = costs[n] + dn[j] - costs[j]
            # Rewiring changes the cost of the whole descendant subtree.
            pending = [int(j)]
            while pending:
                k = pending.pop()
                costs[k] += delta
                pending.extend(children[k])
        if np.linalg.norm(new - goal) <= goal_tol and is_free(new, goal):
            candidates.append(n)
            if first_iter is None:
                first_iter = iteration
        n += 1
    info = {"n_nodes": n, "cost": math.inf, "first_iter": first_iter}
    if not candidates:
        return None, info
    best = min(candidates, key=lambda j: costs[j] + np.linalg.norm(nodes[j] - goal))
    path, j = [goal.copy()], best
    if np.linalg.norm(nodes[j] - goal) < 1e-12:
        j = int(parents[j])
    while j >= 0:
        path.append(nodes[j].copy())
        j = int(parents[j])
    path = np.asarray(path[::-1])
    info["cost"] = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
    return path, info
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    out = np.asarray(path, float).copy()
    for _ in range(n_iter):
        if len(out) <= 2:
            break
        i, j = sorted(rng.choice(len(out), size=2, replace=False))
        if j > i + 1 and is_free(out[i], out[j]):
            out = np.concatenate([out[:i + 1], out[j:]])
    return out
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    p = np.asarray(path, float)
    if len(p) < 2:
        return np.empty(0)
    p = resample(p, spacing)
    if len(p) < 3:
        return np.empty(0)
    ab, bc = p[1:-1] - p[:-2], p[2:] - p[1:-1]
    cross = ab[:, 0] * bc[:, 1] - ab[:, 1] * bc[:, 0]
    den = np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1) * np.linalg.norm(p[2:] - p[:-2], axis=1)
    return np.divide(2 * cross, den, out=np.zeros_like(cross), where=den > 1e-15)
    # END TODO 5


# ============================================================================ TODO 6 · pure pursuit
def pure_pursuit(pose, path, idx: int, lookahead: float, v_ref: float = 0.6, w_max: float = W_MAX):
    """Pure pursuit for a unicycle.

    1. Move ``idx`` forward (never backward) to the path point closest to the robot, searching only a short
       window ahead (at most ``2 * lookahead`` m of path) so a path that comes back near itself is not skipped.
    2. Target = first path point at least ``lookahead`` m from the robot, searching forward from ``idx``;
       if none is that far, the last point.
    3. ``alpha`` = bearing of the target in the robot frame. If ``|alpha| > pi/2`` turn in place:
       ``v = 0, w = w_max * sign(alpha)``. Otherwise ``w = 2 v_ref sin(alpha) / L`` with ``L`` the distance to the
       target; if ``|w| > w_max`` clip it and lower ``v`` so the turning radius stays the same.

    Args:
        pose: ``(x, y, yaw)``.
        path: ``(N, 2)`` points, densely spaced (use ``world.resample``).

    Returns:
        ``(v, w, idx, target)``.
    """
    # BEGIN TODO 6
    p, xy = np.asarray(path, float), np.asarray(pose[:2], float)
    idx = max(0, min(int(idx), len(p) - 1))
    end, distance = idx, 0.0
    while end + 1 < len(p):
        ds = float(np.linalg.norm(p[end + 1] - p[end]))
        if distance + ds > 2 * lookahead + 1e-10:
            break
        distance += ds
        end += 1
    idx += int(np.argmin(np.linalg.norm(p[idx:end + 1] - xy, axis=1)))
    far = np.flatnonzero(np.linalg.norm(p[idx:] - xy, axis=1) >= lookahead)
    target = p[idx + int(far[0])] if len(far) else p[-1]
    delta = target - xy
    L = float(np.linalg.norm(delta))
    if L < 1e-10:
        return 0.0, 0.0, idx, target.copy()
    alpha = float(wrap(math.atan2(delta[1], delta[0]) - pose[2]))
    if abs(alpha) > math.pi / 2:
        return 0.0, math.copysign(w_max, alpha), idx, target.copy()
    v = float(v_ref)
    w = 2 * v * math.sin(alpha) / L
    if abs(w) > w_max:
        v *= w_max / abs(w)
        w = math.copysign(w_max, w)
    return v, w, idx, target.copy()
    # END TODO 6


# ============================================================================ TODO 7 · closed loop
def navigate(world, path, lookahead: float = 0.6, v_ref: float = 0.6, max_time: float = 60.0, goal_tol: float = 0.15,
             start_pose=None):
    """Follow ``path`` with ``pure_pursuit`` on the simulated robot until one of:

    * ``"goal"``: the robot centre is within ``goal_tol`` of the last path point,
    * ``"collision"``: ``world.collides(xy)`` after a step (stop there),
    * ``"timeout"``: ``max_time`` seconds elapsed.

    Steps: resample the path every 0.05 m; state ``[x, y, yaw, v, w]`` starts at ``start_pose`` (default
    ``world.start``) at rest; each step call ``pure_pursuit`` then ``unicycle_step`` from ``world.py`` (time step ``DT``).
    Within ``lookahead`` of the goal, scale ``v_ref`` by ``distance / lookahead`` (but at least 0.1 m/s) so the
    robot does not overshoot.

    Returns:
        ``{"status": str, "time": float, "traj": (T+1, 5) array of states including the start}``.
    """
    # BEGIN TODO 7
    p = resample(np.asarray(path, float), 0.05)
    state = np.r_[np.asarray(world.start if start_pose is None else start_pose, float)[:3], 0.0, 0.0]
    traj, idx, status = [state.copy()], 0, "timeout"
    for _ in range(int(math.floor(max_time / DT + 1e-9))):
        distance = float(np.linalg.norm(state[:2] - p[-1]))
        if distance <= goal_tol:
            status = "goal"
            break
        speed = min(v_ref, max(0.1, v_ref * distance / lookahead))
        v, w, idx, _ = pure_pursuit(state[:3], p, idx, lookahead, speed)
        state = unicycle_step(state, v, w)
        traj.append(state.copy())
        if world.collides(state[:2]):
            status = "collision"
            break
    if status != "collision" and np.linalg.norm(state[:2] - p[-1]) <= goal_tol:
        status = "goal"
    return {"status": status, "time": (len(traj) - 1) * DT, "traj": np.asarray(traj)}
    # END TODO 7


# ============================================================================ Bonus · plan on your own map
def navigate_replan(world, lookahead: float = 0.6, v_ref: float = 0.6, res: float = 0.05,
                    inflate: float = ROBOT_RADIUS + 0.05, noise_std: float = 0.0, replan_every: float = 1.0,
                    max_time: float = 90.0, goal_tol: float = 0.15, seed: int = 0, n_beams: int = 180):
    """Drive from ``world.start`` to ``world.goal`` WITHOUT the prior map: the robot starts with an empty grid
    (unknown = free), scans with ``lidar_scan(world, pose, n_beams, noise_std=noise_std, rng=...)``, adds the hits
    with your ``scan_to_grid``, plans with your ``astar`` on the inflated grid and follows with ``pure_pursuit``.
    Every ``replan_every`` seconds it scans again and replans from where it is. If the robot's own cell or the goal
    cell becomes blocked in the inflated grid, clear a disc of ``inflate`` around it before planning.

    Returns:
        ``{"status": "goal"|"collision"|"timeout"|"no_path", "time", "traj", "n_replans", "map_hits": int}``.
    """
    # BEGIN BONUS
    xmin, ymin, xmax, ymax = world.bounds
    spec = GridSpec(xmin, ymin, res, int(math.ceil((xmax - xmin) / res)), int(math.ceil((ymax - ymin) / res)))
    hits = np.zeros(spec.shape, bool)
    state = np.r_[np.asarray(world.start, float), 0.0, 0.0]
    goal = np.asarray(world.goal, float)
    rng = np.random.default_rng(seed)
    traj, path, idx, n_replans, status = [state.copy()], None, 0, 0, "timeout"
    period = max(1, int(round(replan_every / DT)))
    for tick in range(int(math.floor(max_time / DT + 1e-9))):
        distance = float(np.linalg.norm(state[:2] - goal))
        if distance <= goal_tol:
            status = "goal"
            break
        if tick % period == 0:
            ranges, angles = lidar_scan(world, state[:3], n_beams, noise_std=noise_std, rng=rng)
            hits, blocked = scan_to_grid(ranges, angles, state[:3], spec, inflate=inflate, occ=hits)
            start_cell, goal_cell = spec.to_cell(state[:2]), spec.to_cell(goal)
            for cell in (start_cell, goal_cell):
                if spec.inside(cell) and blocked[cell]:
                    r = int(math.ceil(inflate / res))
                    for di in range(-r, r + 1):
                        for dj in range(-r, r + 1):
                            c = cell[0] + di, cell[1] + dj
                            if spec.inside(c) and (di * di + dj * dj) * res * res <= inflate * inflate + 1e-12:
                                blocked[c] = False
            cells, _ = astar(blocked, start_cell, goal_cell)
            n_replans += 1
            if cells is None:
                status = "no_path"
                break
            path = spec.to_xy(cells)
            if len(path) == 1:
                path = np.array([state[:2], goal])
            else:
                path[0], path[-1] = state[:2], goal
            path = resample(path, 0.05)
            idx = 0
        speed = min(v_ref, max(0.1, v_ref * distance / lookahead))
        v, w, idx, _ = pure_pursuit(state[:3], path, idx, lookahead, speed)
        state = unicycle_step(state, v, w)
        traj.append(state.copy())
        if world.collides(state[:2]):
            status = "collision"
            break
    if status != "collision" and np.linalg.norm(state[:2] - goal) <= goal_tol:
        status = "goal"
    return {"status": status, "time": (len(traj) - 1) * DT, "traj": np.asarray(traj),
            "n_replans": n_replans, "map_hits": int(hits.sum())}
    # END BONUS
