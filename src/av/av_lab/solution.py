"""Your code for the AV branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

The names and signatures of ``astar``, ``quintic_lane_change``, ``pid_step``, ``pure_pursuit``, ``stanley``,
``mpc_step`` and ``Controller`` are the same as in ``avsim/stubs.py`` (see ``avsim/docs`` in the AV-SIM repo).
Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.

TODO 1  bicycle_step, turning_radius          kinematics
TODO 2  astar, plan_parking                   grid planning (parking lot)
TODO 3  quintic_lane_change, min_duration     trajectory for a lane change
TODO 4  pid_step                              speed control
TODO 5  pure_pursuit, stanley                 steering laws
TODO 6  LaneKeeper                            closed loop in one lane
TODO 7  Controller                            full highway driver (lane changes + traffic)
Bonus   mpc_step, safety_filter
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .scaffold import DriverScaffold, curve_speed

__all__ = ["bicycle_step", "turning_radius", "astar", "inflate", "plan_parking", "quintic_lane_change",
           "min_duration", "resample", "fillet", "pid_step", "pure_pursuit", "stanley", "LaneKeeper", "Controller", "mpc_step",
           "safety_filter", "WHEELBASE", "MAX_STEER"]

WHEELBASE = 2.8   # m, same car as avsim.vehicle.CAR
MAX_STEER = 0.55  # rad


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ============================================================================ TODO 1 · kinematics
def bicycle_step(state, steer: float, accel: float, dt: float = 0.05, wheelbase: float = WHEELBASE):
    """One Euler step of the kinematic bicycle, reference point at the centre of the car (``lr = L / 2``).

    ``beta = atan(lr / L * tan(steer))``; ``x += v cos(yaw + beta) dt``; ``y += v sin(yaw + beta) dt``;
    ``yaw += v / lr * sin(beta) dt``; ``v = max(0, v + accel dt)``. (The engine ``avsim.vehicle.step_bicycle``
    uses the midpoint of ``v`` and ``yaw`` instead, so after 5 s the two differ by ~0.2 m: integration error.)

    Args:
        state: ``[x, y, yaw, v]``.
        steer: Front-wheel angle (rad), already within limits.
        accel: Acceleration (m/s^2).

    Returns:
        New ``np.array([x, y, yaw, v])``.
    """
    # BEGIN TODO 1
    x, y, yaw, v = (float(q) for q in state)
    beta = math.atan(0.5 * math.tan(steer))
    return np.array([x + v * math.cos(yaw + beta) * dt,
                     y + v * math.sin(yaw + beta) * dt,
                     yaw + v / (wheelbase / 2) * math.sin(beta) * dt,
                     max(0.0, v + accel * dt)])
    # END TODO 1


def turning_radius(steer: float, wheelbase: float = WHEELBASE) -> float:
    """Radius (m) of the circle driven by the rear axle at a constant steering angle: ``L / tan(steer)``.

    Returns ``inf`` for ``steer == 0``; the sign follows the steering (positive = left).
    """
    # BEGIN TODO 1
    return wheelbase / math.tan(steer) if steer != 0 else math.inf
    # END TODO 1


# ============================================================================ TODO 2 · grid planning
def inflate(grid, radius_cells: int):
    """Grow obstacles by ``radius_cells`` (disc kernel) so the car can be planned as a point. Given."""
    g = np.asarray(grid, bool)
    out = g.copy()
    r = int(radius_cells)
    H, W = g.shape
    for dr in range(-r, r + 1):
        for dc in range(-r, r + 1):
            if dr * dr + dc * dc > r * r + 0.5 or (dr == 0 and dc == 0):
                continue
            src = g[max(0, -dr):H - max(0, dr), max(0, -dc):W - max(0, dc)]
            out[max(0, dr):H - max(0, -dr), max(0, dc):W - max(0, -dc)] |= src
    return out


def astar(blocked, start, goal):
    """A* between two ``(row, col)`` cells of a boolean grid (``True`` = blocked).

    8-connected moves (cost 1 straight, sqrt(2) diagonal), Euclidean heuristic, and no corner cutting:
    a diagonal move is forbidden when either of the two cells it passes between is blocked.

    Returns:
        List of ``(row, col)`` from start to goal (both included), or ``None`` if unreachable.
    """
    # BEGIN TODO 2
    blocked = np.asarray(blocked, bool)
    start, goal = tuple(start), tuple(goal)
    h, w = blocked.shape
    if any(not (0 <= r < h and 0 <= c < w) or blocked[r, c] for r, c in (start, goal)):
        return None
    costs, parents = {start: 0.0}, {}
    queue = [(math.dist(start, goal), 0.0, start)]
    while queue:
        _, cost, cell = heapq.heappop(queue)
        if cost > costs[cell]:
            continue
        if cell == goal:
            path = [cell]
            while cell != start:
                cell = parents[cell]
                path.append(cell)
            return path[::-1]
        r, c = cell
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                nr, nc = r + dr, c + dc
                if not (dr or dc) or not (0 <= nr < h and 0 <= nc < w) or blocked[nr, nc]:
                    continue
                if dr and dc and (blocked[r, nc] or blocked[nr, c]):
                    continue
                nxt, new_cost = (nr, nc), cost + math.hypot(dr, dc)
                if new_cost < costs.get(nxt, math.inf):
                    costs[nxt], parents[nxt] = new_cost, cell
                    heapq.heappush(queue, (new_cost + math.dist(nxt, goal), new_cost, nxt))
    return None
    # END TODO 2


def plan_parking(env, margin_cells: int = 1, margin: float = 0.3, radius: float = 3.0, spacing: float = 0.25):
    """Path from ``env.start`` to ``env.goal`` in a ``parking_aa`` scenario.

    Steps: inflate the grid by ``margin_cells + 1`` (fall back to thinner margins if no path), free the
    start and goal cells, run ``astar``, convert cells to their centres in metres, pin the first and last
    point to the exact start and goal, then remove waypoints while the straight shortcut stays clear
    (every 0.25 m the car footprint ``env.pose_free(x, y, heading)`` is free, also shifted ``margin`` m to
    either side),
    round every corner with the given ``fillet`` (arc of ``radius`` m, so curvature <= 1/radius where the
    arc fits; ``env.check_path`` wants <= 0.40 1/m) and resample every ``spacing`` metres: the built-in follower looks for the NEAREST waypoint, so a
    sparse path cannot be followed.

    Returns:
        ``(n, 2)`` array of ``[x, y]`` (m), or ``None``.
    """
    # BEGIN TODO 2
    start, goal = env.cell_of(*env.start[:2]), env.cell_of(*env.goal[:2])
    cells = None
    for pad in range(margin_cells + 1, -1, -1):
        grid = inflate(env.grid, pad)
        grid[start] = grid[goal] = False
        cells = astar(grid, start, goal)
        if cells is not None:
            break
    if cells is None:
        return None
    path = (np.asarray(cells, float)[:, ::-1] + 0.5) * env.cell
    path[0], path[-1] = env.start[:2], env.goal[:2]

    def free(x, y, heading):
        nx, ny = -math.sin(heading), math.cos(heading)
        # Reserve another 20 cm for tracking error: a collision-free reference alone
        # does not guarantee clearance for the bicycle following a tight fillet.
        clearance = margin + 0.2
        return all(env.pose_free(x + offset * nx, y + offset * ny, heading)
                   for offset in (0.0, -clearance, clearance))

    def segment_free(a, b):
        heading = math.atan2(b[1] - a[1], b[0] - a[0])
        n = max(1, int(math.ceil(math.dist(a, b) / 0.25)))
        return all(free(*q, heading) for q in np.linspace(a, b, n + 1))

    simple, i = [path[0]], 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not segment_free(path[i], path[j]):
            j -= 1
        simple.append(path[j])
        i = j
    return resample(fillet(simple, radius, free), spacing)
    # END TODO 2


def fillet(path, radius: float, free, step: float = 0.25):
    """Replace each corner of a polyline by a circular arc tangent to both legs. Given.

    The arc radius is ``radius``, smaller if a leg is too short (an arc may use at most half of a middle
    leg and all but 0.5 m of a first or last leg) or if ``free(x, y, heading)`` fails on the arc; a corner
    whose radius drops under 1 m is kept sharp.
    """
    p = np.asarray(path, float)
    if len(p) < 3:
        return p
    out = [p[0]]
    for i in range(1, len(p) - 1):
        a, c, b = p[i - 1], p[i], p[i + 1]
        l1, l2 = np.hypot(*(c - a)), np.hypot(*(b - c))
        u1, u2 = (c - a) / l1, (b - c) / l2
        cross = u1[0] * u2[1] - u1[1] * u2[0]
        theta = math.atan2(abs(cross), float(u1 @ u2))  # turning angle
        if theta < 1e-3:
            out.append(c)
            continue
        cap1 = l1 - 0.5 if i == 1 else 0.5 * l1
        cap2 = l2 - 0.5 if i == len(p) - 2 else 0.5 * l2
        r = min(radius, max(min(cap1, cap2), 0.0) / math.tan(theta / 2))
        arc = None
        while r >= 1.0:
            t = r * math.tan(theta / 2)
            start = c - u1 * t
            normal = np.array([-u1[1], u1[0]]) * math.copysign(1.0, cross)
            centre = start + normal * r
            n = max(2, int(math.ceil(r * theta / step)))
            phi0 = math.atan2(*(start - centre)[::-1])
            phis = phi0 + math.copysign(1.0, cross) * theta * np.arange(n + 1) / n
            cand = centre + r * np.stack([np.cos(phis), np.sin(phis)], axis=1)
            heads = phis + math.copysign(math.pi / 2, cross)
            if all(free(q[0], q[1], h) for q, h in zip(cand, heads)):
                arc = cand
                break
            r *= 0.7
        out.extend(arc if arc is not None else [c])
    out.append(p[-1])
    return np.array(out)




def resample(path, spacing: float = 0.25):
    """Points every ``spacing`` metres along a polyline (first and last point kept). Given."""
    p = np.asarray(path, float)
    cum = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    if cum[-1] < 1e-9:
        return p[:1].copy()
    s = np.append(np.arange(0.0, cum[-1], spacing), cum[-1])
    return np.stack([np.interp(s, cum, p[:, 0]), np.interp(s, cum, p[:, 1])], axis=1)


# ============================================================================ TODO 3 · lane change
def quintic_lane_change(road, s0: float, d0: float, d_dot0: float, d1: float, v: float, T: float, dt: float = 0.1):
    """Lateral quintic ``d(t) = sum c_i t^i`` from ``d0`` to ``d1`` in ``T`` seconds at constant speed ``v``.

    Boundary conditions: ``d(0) = d0``, ``d'(0) = d_dot0``, ``d''(0) = 0``, ``d(T) = d1``, ``d'(T) = d''(T) = 0``.
    Sample ``t = 0, dt, ..., T``; ``s = s0 + v t``; ``xy`` from ``road.to_xy(s, d)``.

    Returns:
        dict ``t, s, d, xy (n, 2), jerk_cost`` (``sum(d'''(t)^2) * dt``) and ``coeffs`` (6,), lowest order first.
    """
    # BEGIN TODO 3
    if T <= 0 or dt <= 0:
        raise ValueError("T and dt must be positive")
    c = np.array([d0, d_dot0, 0.0, 0.0, 0.0, 0.0])
    c[3:] = np.linalg.solve([[T**3, T**4, T**5], [3*T**2, 4*T**3, 5*T**4],
                             [6*T, 12*T**2, 20*T**3]], [d1 - d0 - d_dot0*T, -d_dot0, 0.0])
    t = np.r_[np.arange(0.0, T, dt), T]
    d = np.polynomial.polynomial.polyval(t, c)
    s = s0 + v * t
    x, y, _ = road.to_xy(s, d)
    jerk = 6*c[3] + 24*c[4]*t + 60*c[5]*t*t
    return {"t": t, "s": s, "d": d, "xy": np.c_[x, y],
            "jerk_cost": float(np.sum(jerk**2) * dt), "coeffs": c}
    # END TODO 3


def min_duration(D: float, a_lat_max: float = 2.0, j_lat_max: float = 4.0) -> float:
    """Shortest ``T`` (s) for a rest-to-rest quintic of lateral size ``|D|`` (m) that respects both limits.

    For that quintic the peak lateral acceleration is ``10 / sqrt(3) * D / T^2`` and the peak jerk is
    ``60 * D / T^3`` (derive them: maxima of ``d''`` and ``d'''``).
    """
    # BEGIN TODO 3
    if a_lat_max <= 0 or j_lat_max <= 0:
        raise ValueError("acceleration and jerk limits must be positive")
    return max(math.sqrt(10 / math.sqrt(3) * abs(D) / a_lat_max),
               (60 * abs(D) / j_lat_max) ** (1 / 3))
    # END TODO 3


# ============================================================================ TODO 4 · PID
def pid_step(state, err: float, dt: float, kp: float, ki: float = 0.0, kd: float = 0.0,
             limit: float = float("inf"), i_limit: float = float("inf")):
    """One PID step without hidden state; ``state = (integral, previous_error)``, start with ``(0.0, None)``.

    ``integral`` is clamped to ``[-i_limit, i_limit]`` (anti wind-up); the derivative is 0 on the first call;
    ``u = kp e + ki integral + kd de/dt`` is clipped to ``[-limit, limit]``.

    Returns:
        ``(u, (integral, err))``.
    """
    # BEGIN TODO 4
    integral, previous = state
    integral = max(-i_limit, min(i_limit, integral + err * dt))
    derivative = 0.0 if previous is None else (err - previous) / dt
    u = kp * err + ki * integral + kd * derivative
    return max(-limit, min(limit, u)), (integral, err)
    # END TODO 4


# ============================================================================ TODO 5 · steering laws
def pure_pursuit(pose, target, wheelbase: float = WHEELBASE) -> float:
    """Steering (rad) that puts a bicycle at ``pose = (x, y, yaw)`` on a circle through ``target = (x, y)``.

    With ``(lx, ly)`` the target in the car frame and ``l^2 = lx^2 + ly^2``: ``atan2(2 L ly, l^2)`` (0 if ``l^2 < 1e-6``).
    """
    # BEGIN TODO 5
    dx, dy = target[0] - pose[0], target[1] - pose[1]
    l2 = dx * dx + dy * dy
    lateral = -math.sin(pose[2]) * dx + math.cos(pose[2]) * dy
    return math.atan2(2 * wheelbase * lateral, l2) if l2 >= 1e-6 else 0.0
    # END TODO 5


def stanley(pose, v: float, path_xy, path_yaw, k: float = 1.2, k_soft: float = 1.0, wheelbase: float = WHEELBASE) -> float:
    """Stanley steering (rad) measured at the front axle (``pose`` is the car centre, front = centre + L/2).

    Nearest path point ``p`` to the front axle; cross-track error ``e`` positive when the axle is LEFT of the path;
    return ``wrap(path_yaw[p] - yaw) + atan2(-k e, v + k_soft)``.
    """
    # BEGIN TODO 5
    path = np.asarray(path_xy, float)
    yaw = float(pose[2])
    front = np.asarray(pose[:2]) + wheelbase / 2 * np.array([math.cos(yaw), math.sin(yaw)])
    i = int(np.argmin(np.sum((path - front)**2, axis=1)))
    heading = float(path_yaw[i])
    e = float((front - path[i]) @ np.array([-math.sin(heading), math.cos(heading)]))
    return _wrap(heading - yaw) + math.atan2(-k * e, v + k_soft)
    # END TODO 5


# ============================================================================ TODO 6 · lane keeper
class LaneKeeper:
    """Keeps the lane the car starts in at ``v_set`` (curve speed limit applied), no lane changes.

    Args:
        road: ``avsim.road.Road``.
        v_set: Cruise speed (m/s).
        law: ``'stanley'`` or ``'pure_pursuit'``.
        k: Stanley gain.
        ld_gain: Pure-pursuit look-ahead ``max(ld_min, ld_gain * v)`` (m).
        ld_min: Minimum look-ahead (m).
        ff: Add curvature feed-forward ``atan(L * kappa)`` to Stanley.
        kp_v, ki_v: PI gains of the speed loop (``pid_step``).

    ``LaneKeeper(...)(obs) -> (steer, accel)``.
    """

    def __init__(self, road, v_set: float = 23.0, law: str = "stanley", k: float = 1.2, ld_gain: float = 0.5,
                 ld_min: float = 4.0, ff: bool = True, kp_v: float = 0.6, ki_v: float = 0.05):
        if law not in ("stanley", "pure_pursuit"):
            raise ValueError("law must be 'stanley' or 'pure_pursuit'")
        self.road, self.v_set, self.law, self.k = road, v_set, law, k
        self.ld_gain, self.ld_min, self.ff, self.kp_v, self.ki_v = ld_gain, ld_min, ff, kp_v, ki_v
        self.lane_d = None
        self.pid = (0.0, None)

    def __call__(self, obs):
        # BEGIN TODO 6
        x, y, yaw, v = (float(q) for q in obs["ego"][:4])
        s, d, _ = (float(q) for q in obs["frenet"])
        if self.lane_d is None:
            self.lane_d = float(self.road.lane_d(self.road.lane_index(d)))
        if self.law == "pure_pursuit":
            ld = max(self.ld_min, self.ld_gain * v)
            tx, ty, _ = self.road.to_xy(s + ld, self.lane_d)
            steer = pure_pursuit((x, y, yaw), (tx, ty))
        else:
            front_s, front_d, front_yaw = self.road.project(
                x + WHEELBASE / 2 * math.cos(yaw), y + WHEELBASE / 2 * math.sin(yaw), hint=s)
            kap = float(self.road.curvature_at(front_s)) / (1 - self.lane_d * float(self.road.curvature_at(front_s)))
            ff = math.atan(WHEELBASE * kap) if self.ff else 0.0
            # The simulator's pose is at the centre: remove slip and front-axle heading advance.
            heading_ref = front_yaw - math.atan(0.5 * math.tan(ff)) - WHEELBASE / 2 * kap
            steer = (_wrap(heading_ref - yaw) + math.atan2(-self.k * (front_d - self.lane_d), v + 1.0) + ff)
        vt = curve_speed(self.road, s, self.v_set)
        accel, self.pid = pid_step(self.pid, vt - v, 0.05, self.kp_v, self.ki_v, limit=3.0, i_limit=4.0)
        return float(np.clip(steer, -MAX_STEER, MAX_STEER)), accel
        # END TODO 6


# ============================================================================ TODO 7 · full driver
class Controller(DriverScaffold):
    """Driver for ``drive_course``: ``Controller(road)(obs) -> (steer_rad, accel_mps2, extras)``.

    Given by the scaffold: ``perceive``, ``lead_gap``, ``lane_is_safe``, ``blocked_ahead``, ``speed_command``.
    You write the behaviour: when to change lane (a slower car blocks us and the target lane is safe; go back
    right when the right lane is free), the lateral plan (``quintic_lane_change`` with ``T = max(t_lc,
    min_duration(...))``) and the tracking (Stanley on the planned ``d`` + curvature feed-forward).
    """

    def __init__(self, road, v_set: float = 23.0, t_lc: float = 4.5, k_lat: float = 1.5, k_soft: float = 2.0,
                 **scaffold_kw):
        super().__init__(road, v_set, t_lc, **scaffold_kw)   # e.g. j_brake, j_up
        self.k_lat, self.k_soft = k_lat, k_soft
        self.plan = None       # dict from quintic_lane_change while a lane change is running
        self.target = None     # lane index we are driving in / towards
        self.accel = 0.0
        self.cooldown = 0.0    # seconds before another lane change may start

    def _d_ref(self, t, lane_d):
        """Lateral reference (m) at time ``t``: the running quintic, else the target lane centre (no side effects)."""
        # BEGIN TODO 7
        if self.plan is None:
            return float(lane_d)
        elapsed = np.clip(np.asarray(t) - self.plan["t0"], 0.0, self.plan["t"][-1])
        return np.polynomial.polynomial.polyval(elapsed, self.plan["coeffs"])
        # END TODO 7

    def _decide(self, obs, s, d, v, acts):
        """Pick the target lane; start a quintic plan when it changes."""
        # BEGIN TODO 7
        t = float(obs["t"])
        if self.target is None:
            self.target = int(self.road.lane_index(d))
        if self.plan is not None:
            if t < self.plan["t0"] + self.plan["t"][-1]:
                return
            self.plan = None
            self.cooldown = t + 3.0
        if t < self.cooldown:
            return
        lane_d = float(self.road.lane_d(self.target))
        blocked = self.blocked_ahead(lane_d, s, v, acts)
        candidates = (self.target - 1, self.target + 1) if blocked else (self.target - 1,)
        for lane in candidates:
            if not self.lane_is_safe(lane, s, d, v, acts):
                continue
            dest = float(self.road.lane_d(lane))
            if self.blocked_ahead(dest, s, v, acts):
                continue
            duration = max(self.t_lc, min_duration(dest - d))
            beta = math.atan(0.5 * math.tan(float(obs["ego"][4])))
            d_dot = v * math.sin(float(obs["frenet"][2]) + beta)
            self.plan = quintic_lane_change(self.road, s, d, d_dot, dest, max(v, 1.0), duration)
            self.plan["t0"] = t
            self.target = lane
            break
        # END TODO 7

    def __call__(self, obs):
        # BEGIN TODO 7
        x, y, yaw, v = (float(q) for q in obs["ego"][:4])
        s, d, _ = (float(q) for q in obs["frenet"])
        acts = self.perceive(obs)
        self._decide(obs, s, d, v, acts)
        lane_d = float(self.road.lane_d(self.target))
        ss = s + np.arange(-4.0, 9.0, 0.5)
        tt = float(obs["t"]) + (ss - s) / max(v, 1.0)
        dd = np.broadcast_to(self._d_ref(tt, lane_d), ss.shape)
        px, py, _ = self.road.to_xy(ss, dd)
        path = np.c_[px, py]
        heads = np.unwrap(np.arctan2(np.gradient(py), np.gradient(px)))
        lengths = np.maximum(np.hypot(np.gradient(px), np.gradient(py)), 1e-6)
        curvature = np.gradient(heads) / lengths
        ff = np.arctan(WHEELBASE * curvature)
        heads_body = heads - np.arctan(0.5 * np.tan(ff)) - WHEELBASE / 2 * curvature
        front = np.array([x + WHEELBASE / 2 * math.cos(yaw), y + WHEELBASE / 2 * math.sin(yaw)])
        nearest = int(np.argmin(np.sum((path - front)**2, axis=1)))
        steer = stanley((x, y, yaw), v, path, heads_body, self.k_lat, self.k_soft) + ff[nearest]
        lanes = [lane_d]
        if self.plan is not None:
            lanes.append(float(self.road.lane_d(self.road.lane_index(d))))
        self.accel = self.speed_command(s, d, v, lanes, acts, self.accel)
        return float(np.clip(steer, -MAX_STEER, MAX_STEER)), self.accel, {"target_lane": self.target}
        # END TODO 7


# ============================================================================ Bonus · MPC and safety filter
def mpc_step(e_y: float, e_psi: float, v, kappa, steer_prev: float = 0.0, ref=0.0, horizon: int = 15, dt: float = 0.1,
             q_y: float = 2.0, q_psi: float = 0.5, r: float = 0.5, r_rate: float = 2.0, wheelbase: float = WHEELBASE,
             max_steer: float = MAX_STEER, max_rate: float = 1.2, iters: int = 60, warm=None):
    """Lateral MPC on ``e_y += v dt e_psi``, ``e_psi += (v dt / L) u - v kappa dt`` (same signature as ``avsim.stubs``).

    The predicted errors are linear in ``u``, so the cost is a quadratic ``0.5 u^T H u + g^T u + c``. Solve it by
    projected gradient (step ``1 / lambda_max(H)``), projecting after every step onto ``|u| <= max_steer`` and the
    rate limit (clip each ``u[k]`` to ``u[k-1] +- max_rate dt`` in order).

    Returns:
        ``(steer, info)`` with ``info = {"u": (N,), "e_y": (N+1,), "e_psi": (N+1,), "cost": float}``.
    """
    # BEGIN BONUS
    n = int(horizon)
    vs = np.broadcast_to(np.asarray(v, float), (n,))
    ks = np.broadcast_to(np.asarray(kappa, float), (n,))
    target = np.broadcast_to(np.asarray(ref, float), (n,))
    base_y, base_psi = np.zeros(n + 1), np.zeros(n + 1)
    base_y[0], base_psi[0] = e_y, e_psi
    by, bp = np.zeros((n + 1, n)), np.zeros((n + 1, n))
    for k in range(n):
        base_y[k + 1] = base_y[k] + vs[k] * dt * base_psi[k]
        base_psi[k + 1] = base_psi[k] - vs[k] * ks[k] * dt
        by[k + 1] = by[k] + vs[k] * dt * bp[k]
        bp[k + 1] = bp[k]
        bp[k + 1, k] += vs[k] * dt / wheelbase
    diff = np.eye(n) - np.eye(n, k=-1)
    prev = np.r_[steer_prev, np.zeros(n - 1)]
    h = 2 * (q_y * by[1:].T @ by[1:] + q_psi * bp[1:].T @ bp[1:]
             + r * np.eye(n) + r_rate * diff.T @ diff)
    g = 2 * (q_y * by[1:].T @ (base_y[1:] - target) + q_psi * bp[1:].T @ base_psi[1:]
             - r_rate * diff.T @ prev)
    step = 1.0 / max(float(np.linalg.eigvalsh(h)[-1]), 1e-9)
    u = np.arctan(wheelbase * ks) if warm is None else np.array(warm, float, copy=True)
    for _ in range(iters):
        u -= step * (h @ u + g)
        last = steer_prev
        for k in range(n):
            u[k] = max(-max_steer, min(max_steer, max(last - max_rate * dt, min(last + max_rate * dt, u[k]))))
            last = u[k]
    ey, ep = base_y + by @ u, base_psi + bp @ u
    cost = q_y * np.sum((ey[1:] - target)**2) + q_psi * np.sum(ep[1:]**2)
    cost += r * np.sum(u**2) + r_rate * np.sum((diff @ u - prev)**2)
    return float(u[0]), {"u": u, "e_y": ey, "e_psi": ep, "cost": float(cost)}
    # END BONUS


def safety_filter(steer: float, accel: float, v: float, gap=None, v_lead: float = 0.0, a_lat_max: float = 3.0,
                  ttc_min: float = 3.0, d0: float = 5.0, a_brake: float = -6.0, wheelbase: float = WHEELBASE):
    """Last layer before the actuators: change the command only when it is unsafe.

    1. Lateral: the bicycle at speed ``v`` and steering ``delta`` has ``a_lat = v^2 tan(delta) / L``; clamp
       ``|delta| <= atan(a_lat_max L / v^2)``.
    2. Longitudinal: with a car ahead (``gap`` m, closing speed ``v - v_lead > 0``) and time to collision
       ``gap / (v - v_lead) < ttc_min``, command at most the deceleration that stops the closing before
       ``d0``: ``-(v - v_lead)^2 / (2 max(gap - d0, 0.5))`` (and never weaker than the planner's command).

    Returns:
        ``(steer, accel, info)`` with ``info = {"lat_clamped": bool, "ttc": float, "brake": bool}``.
    """
    # BEGIN BONUS
    delta_limit = math.atan2(a_lat_max * wheelbase, v * v) if v else math.pi / 2
    safe_steer = max(-delta_limit, min(delta_limit, steer))
    closing = v - v_lead
    ttc = float(gap) / closing if gap is not None and closing > 0 else math.inf
    brake = ttc < ttc_min
    if brake:
        required = -closing**2 / (2 * max(float(gap) - d0, 0.5))
        accel = min(accel, max(a_brake, required))
    return safe_steer, accel, {"lat_clamped": safe_steer != steer, "ttc": ttc, "brake": brake}
    # END BONUS
