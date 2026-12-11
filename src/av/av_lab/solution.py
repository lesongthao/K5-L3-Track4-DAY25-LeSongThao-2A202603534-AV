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
    x, y, yaw, v = float(state[0]), float(state[1]), float(state[2]), float(state[3])
    lr = 0.5 * wheelbase
    # Góc trượt thân tại trọng tâm theo mô hình xe đạp động học
    beta = math.atan((lr / wheelbase) * math.tan(steer))
    x_next = x + v * math.cos(yaw + beta) * dt
    y_next = y + v * math.sin(yaw + beta) * dt
    yaw_next = yaw + (v / lr) * math.sin(beta) * dt
    v_next = max(0.0, v + accel * dt)
    return np.array([x_next, y_next, yaw_next, v_next], dtype=float)
    # END TODO 1


def turning_radius(steer: float, wheelbase: float = WHEELBASE) -> float:
    """Radius (m) of the circle driven by the rear axle at a constant steering angle: ``L / tan(steer)``.

    Returns ``inf`` for ``steer == 0``; the sign follows the steering (positive = left).
    """
    # BEGIN TODO 1
    tan_s = math.tan(steer)
    if abs(tan_s) < 1e-12:
        return math.inf
    return float(wheelbase / tan_s)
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
    g = np.asarray(blocked, bool)
    h, w = g.shape
    sr, sc = int(start[0]), int(start[1])
    gr, gc = int(goal[0]), int(goal[1])
    if not (0 <= sr < h and 0 <= sc < w and 0 <= gr < h and 0 <= gc < w):
        return None
    if g[sr, sc] or g[gr, gc]:
        return None
    if (sr, sc) == (gr, gc):
        return [(sr, sc)]

    moves = ((-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
             (-1, -1, math.sqrt(2.0)), (-1, 1, math.sqrt(2.0)),
             (1, -1, math.sqrt(2.0)), (1, 1, math.sqrt(2.0)))
    g_score = {(sr, sc): 0.0}
    parent = {}
    pq = [(math.hypot(gr - sr, gc - sc), 0.0, (sr, sc))]

    while pq:
        _, cost, (r, c) = heapq.heappop(pq)
        if (r, c) == (gr, gc):
            path = [(gr, gc)]
            while path[-1] in parent:
                path.append(parent[path[-1]])
            path.reverse()
            return path
        if cost > g_score.get((r, c), math.inf):
            continue
        for dr, dc, step_cost in moves:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < h and 0 <= nc < w) or g[nr, nc]:
                continue
            # Cấm cắt góc chéo khi một trong hai ô kề bị chặn
            if dr and dc and (g[r, nc] or g[nr, c]):
                continue
            ncost = cost + step_cost
            if ncost < g_score.get((nr, nc), math.inf):
                g_score[(nr, nc)] = ncost
                parent[(nr, nc)] = (r, c)
                heapq.heappush(pq, (ncost + math.hypot(gr - nr, gc - nc), ncost, (nr, nc)))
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
    start_cell = env.cell_of(env.start[0], env.start[1])
    goal_cell = env.cell_of(env.goal[0], env.goal[1])
    cells = None
    # Thử làm phồng từ dày đến mỏng để tìm đường an toàn nhất có thể
    for r_inf in range(margin_cells + 1, -1, -1):
        occ = inflate(env.grid, r_inf) if r_inf > 0 else env.grid.copy()
        occ[start_cell] = False
        occ[goal_cell] = False
        cells = astar(occ, start_cell, goal_cell)
        if cells is not None:
            break
    if cells is None:
        return None

    pts = np.array([[(c + 0.5) * env.cell, (r + 0.5) * env.cell] for r, c in cells], dtype=float)
    pts[0] = env.start[:2]
    pts[-1] = env.goal[:2]

    def safe_pose(x: float, y: float, heading: float) -> bool:
        if not env.pose_free(x, y, heading):
            return False
        if margin <= 0.0:
            return True
        nx, ny = -math.sin(heading), math.cos(heading)
        return (env.pose_free(x + margin * nx, y + margin * ny, heading)
                and env.pose_free(x - margin * nx, y - margin * ny, heading))

    def seg_clear(a: np.ndarray, b: np.ndarray) -> bool:
        dist = float(math.hypot(b[0] - a[0], b[1] - a[1]))
        if dist < 1e-6:
            return True
        heading = math.atan2(b[1] - a[1], b[0] - a[0])
        n_step = max(1, int(math.ceil(dist / 0.25)))
        for q in range(n_step + 1):
            u = q / n_step
            if not safe_pose(float(a[0] + (b[0] - a[0]) * u), float(a[1] + (b[1] - a[1]) * u), heading):
                return False
        return True

    # Rút gọn đường gấp khúc kiểu tham lam (shortcut) giữ biên an toàn
    kept = [pts[0]]
    idx = 0
    while idx < len(pts) - 1:
        nxt = idx + 1
        for j in range(len(pts) - 1, idx + 1, -1):
            if seg_clear(pts[idx], pts[j]):
                nxt = j
                break
        kept.append(pts[nxt])
        idx = nxt

    smoothed = fillet(np.array(kept, dtype=float), radius, safe_pose)
    return resample(smoothed, spacing)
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
    c0, c1, c2 = float(d0), float(d_dot0), 0.0
    t2, t3, t4, t5 = T ** 2, T ** 3, T ** 4, T ** 5
    mat = np.array([
        [t3, t4, t5],
        [3.0 * t2, 4.0 * t3, 5.0 * t4],
        [6.0 * T, 12.0 * t2, 20.0 * t3],
    ], dtype=float)
    rhs = np.array([float(d1) - c0 - c1 * T, -c1, 0.0], dtype=float)
    c3, c4, c5 = np.linalg.solve(mat, rhs)
    coeffs = np.array([c0, c1, c2, c3, c4, c5], dtype=float)

    n_samples = max(2, int(round(T / dt)) + 1)
    t = np.linspace(0.0, T, n_samples)
    d = c0 + c1 * t + c2 * t ** 2 + c3 * t ** 3 + c4 * t ** 4 + c5 * t ** 5
    jerk = 6.0 * c3 + 24.0 * c4 * t + 60.0 * c5 * t ** 2
    jerk_cost = float(np.sum(jerk ** 2) * dt)
    s = float(s0) + float(v) * t
    x, y, _ = road.to_xy(s, d)
    xy = np.stack([x, y], axis=1)
    return {"t": t, "s": s, "d": d, "xy": xy, "jerk_cost": jerk_cost, "coeffs": coeffs}
    # END TODO 3


def min_duration(D: float, a_lat_max: float = 2.0, j_lat_max: float = 4.0) -> float:
    """Shortest ``T`` (s) for a rest-to-rest quintic of lateral size ``|D|`` (m) that respects both limits.

    For that quintic the peak lateral acceleration is ``10 / sqrt(3) * D / T^2`` and the peak jerk is
    ``60 * D / T^3`` (derive them: maxima of ``d''`` and ``d'''``).
    """
    # BEGIN TODO 3
    ad = abs(float(D))
    if ad == 0.0:
        return 0.0
    t_acc = math.sqrt((10.0 / math.sqrt(3.0)) * ad / a_lat_max)
    t_jerk = (60.0 * ad / j_lat_max) ** (1.0 / 3.0)
    return float(max(t_acc, t_jerk))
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
    integral, prev_err = state
    integral = max(-i_limit, min(i_limit, float(integral) + float(err) * dt))
    deriv = 0.0 if prev_err is None else (float(err) - float(prev_err)) / dt
    u = kp * float(err) + ki * integral + kd * deriv
    u = max(-limit, min(limit, u))
    return float(u), (float(integral), float(err))
    # END TODO 4


# ============================================================================ TODO 5 · steering laws
def pure_pursuit(pose, target, wheelbase: float = WHEELBASE) -> float:
    """Steering (rad) that puts a bicycle at ``pose = (x, y, yaw)`` on a circle through ``target = (x, y)``.

    With ``(lx, ly)`` the target in the car frame and ``l^2 = lx^2 + ly^2``: ``atan2(2 L ly, l^2)`` (0 if ``l^2 < 1e-6``).
    """
    # BEGIN TODO 5
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    dx, dy = float(target[0]) - x, float(target[1]) - y
    l2 = dx * dx + dy * dy
    if l2 < 1e-6:
        return 0.0
    ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
    return float(math.atan2(2.0 * wheelbase * ly, l2))
    # END TODO 5


def stanley(pose, v: float, path_xy, path_yaw, k: float = 1.2, k_soft: float = 1.0, wheelbase: float = WHEELBASE) -> float:
    """Stanley steering (rad) measured at the front axle (``pose`` is the car centre, front = centre + L/2).

    Nearest path point ``p`` to the front axle; cross-track error ``e`` positive when the axle is LEFT of the path;
    return ``wrap(path_yaw[p] - yaw) + atan2(-k e, v + k_soft)``.
    """
    # BEGIN TODO 5
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    fx = x + 0.5 * wheelbase * math.cos(yaw)
    fy = y + 0.5 * wheelbase * math.sin(yaw)
    pts = np.asarray(path_xy, dtype=float)
    idx = int(np.argmin((pts[:, 0] - fx) ** 2 + (pts[:, 1] - fy) ** 2))
    pyaw = float(path_yaw[idx])
    dx, dy = fx - pts[idx, 0], fy - pts[idx, 1]
    # Sai số ngang dương khi trục trước ở bên trái đường tham chiếu
    cte = -math.sin(pyaw) * dx + math.cos(pyaw) * dy
    return float(_wrap(pyaw - yaw) + math.atan2(-k * cte, float(v) + k_soft))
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
        x, y, yaw, v = (float(obs["ego"][i]) for i in range(4))
        s, d = float(obs["frenet"][0]), float(obs["frenet"][1])
        if self.lane_d is None:
            self.lane_d = float(self.road.lane_d(int(self.road.lane_index(d))))

        v_ref = curve_speed(self.road, s, self.v_set)
        accel, self.pid = pid_step(self.pid, v_ref - v, 0.05, self.kp_v, self.ki_v, 0.0, limit=5.5, i_limit=5.0)
        accel = float(max(-5.5, min(2.5, accel)))

        if self.law == "pure_pursuit":
            ld = max(self.ld_min, self.ld_gain * v)
            tx, ty, _ = self.road.to_xy(s + ld, self.lane_d)
            steer = pure_pursuit((x, y, yaw), (float(tx), float(ty)))
        else:
            ss = s + np.arange(-5.0, 20.0, 0.25)
            px, py, pyaw = self.road.to_xy(ss, self.lane_d)
            steer = stanley((x, y, yaw), v, np.stack([px, py], axis=1), pyaw, k=self.k)
            if self.ff:
                steer += math.atan(WHEELBASE * float(self.road.curvature_at(s + 0.5 * WHEELBASE)))

        steer = float(np.clip(steer, -MAX_STEER, MAX_STEER))
        return steer, accel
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
        tau = float(t) - self.plan["t0"]
        if tau <= 0.0:
            return float(self.plan["coeffs"][0])
        if tau >= self.plan["T"]:
            return float(self.plan["d1"])
        c = self.plan["coeffs"]
        return float(c[0] + tau * (c[1] + tau * (c[2] + tau * (c[3] + tau * (c[4] + tau * c[5])))))
        # END TODO 7

    def _decide(self, obs, s, d, v, acts):
        """Pick the target lane; start a quintic plan when it changes."""
        # BEGIN TODO 7
        t = float(obs["t"])
        if self.target is None:
            self.target = int(self.road.lane_index(d))
        if self.plan is not None and t - self.plan["t0"] >= self.plan["T"]:
            self.plan = None
            self.cooldown = 1.5
        if self.plan is not None:
            return
        if self.cooldown > 0.0:
            self.cooldown = max(0.0, self.cooldown - 0.05)
            return

        cur_d = float(self.road.lane_d(self.target))
        new_lane = None
        if self.blocked_ahead(cur_d, s, v, acts):
            # Ưu tiên làn kề an toàn và thoáng nhất (làn phải ưu tiên khi bằng nhau)
            cands = [ln for ln in (self.target - 1, self.target + 1)
                     if 0 <= ln < self.road.lanes and self.lane_is_safe(ln, s, d, v, acts)]
            if cands:
                def lane_score(ln: int) -> float:
                    g = self.lead_gap(float(self.road.lane_d(ln)), s, acts)
                    return math.inf if g is None else g[0]
                new_lane = max(cands, key=lane_score)
        elif self.target > 0:
            right = self.target - 1
            right_d = float(self.road.lane_d(right))
            lead_r = self.lead_gap(right_d, s, acts)
            if (self.lane_is_safe(right, s, d, v, acts)
                    and not self.blocked_ahead(right_d, s, v, acts)
                    and (lead_r is None or lead_r[0] > 60.0)):
                new_lane = right

        if new_lane is not None and new_lane != self.target:
            d1 = float(self.road.lane_d(new_lane))
            dur = max(self.t_lc, min_duration(d1 - d, a_lat_max=1.8, j_lat_max=3.5))
            plan = quintic_lane_change(self.road, s, d, 0.0, d1, max(v, 5.0), dur, dt=0.1)
            plan["t0"] = t
            plan["T"] = dur
            plan["d1"] = d1
            self.plan = plan
            self.target = new_lane
        # END TODO 7

    def __call__(self, obs):
        # BEGIN TODO 7
        t = float(obs["t"])
        x, y, yaw, v = (float(obs["ego"][i]) for i in range(4))
        s, d = float(obs["frenet"][0]), float(obs["frenet"][1])
        acts = self.perceive(obs)
        self._decide(obs, s, d, v, acts)

        cur_lane = int(self.road.lane_index(d))
        lanes_d = list({float(self.road.lane_d(self.target)), float(self.road.lane_d(cur_lane))})
        self.accel = float(self.speed_command(s, d, v, lanes_d, acts, self.accel, dt=0.05))

        lane_d = float(self.road.lane_d(self.target))
        ds_arr = np.arange(-4.0, 16.0, 0.25)
        ss = s + ds_arr
        v_eff = max(v, 1.0)
        dd = np.array([self._d_ref(t + float(ds_i) / v_eff, lane_d) for ds_i in ds_arr], dtype=float)
        px, py, _ = self.road.to_xy(ss, dd)
        pyaw = np.arctan2(np.gradient(py), np.gradient(px))
        steer = stanley((x, y, yaw), v, np.stack([px, py], axis=1), pyaw, k=self.k_lat, k_soft=self.k_soft)
        steer += math.atan(WHEELBASE * float(self.road.curvature_at(s + 0.5 * WHEELBASE)))
        steer = float(np.clip(steer, -MAX_STEER, MAX_STEER))
        return steer, self.accel, {"target_lane": int(self.target), "changing": self.plan is not None}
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
    v_arr = np.broadcast_to(np.asarray(v, dtype=float), (n,))
    k_arr = np.broadcast_to(np.asarray(kappa, dtype=float), (n,))
    ref_raw = np.asarray(ref, dtype=float)
    ref_arr = np.broadcast_to(ref_raw, (n,)) if ref_raw.ndim == 0 else ref_raw[-n:]

    # Xây ma trận nhạy cảm tuyến tính: e_y(1..N) = y0 + Sy @ u, e_psi(1..N) = psi0 + Spsi @ u
    sy = np.zeros((n, n), dtype=float)
    spsi = np.zeros((n, n), dtype=float)
    y0 = np.zeros(n, dtype=float)
    psi0 = np.zeros(n, dtype=float)
    cur_y, cur_psi = float(e_y), float(e_psi)
    row_y = np.zeros(n, dtype=float)
    row_psi = np.zeros(n, dtype=float)

    for k in range(n):
        vdt = float(v_arr[k]) * dt
        cur_y = cur_y + vdt * cur_psi
        row_y = row_y + vdt * row_psi
        cur_psi = cur_psi - vdt * float(k_arr[k])
        row_psi = row_psi.copy()
        row_psi[k] += vdt / wheelbase
        y0[k], psi0[k] = cur_y, cur_psi
        sy[k], spsi[k] = row_y, row_psi

    # Ma trận sai phân tốc độ góc lái D @ u - d0
    diff_m = np.eye(n, dtype=float)
    diff_m[1:, :-1] -= np.eye(n - 1, dtype=float)
    d0_vec = np.zeros(n, dtype=float)
    d0_vec[0] = float(steer_prev)

    h_mat = 2.0 * (q_y * (sy.T @ sy) + q_psi * (spsi.T @ spsi) + r * np.eye(n) + r_rate * (diff_m.T @ diff_m))
    g_vec = 2.0 * (q_y * (sy.T @ (y0 - ref_arr)) + q_psi * (spsi.T @ psi0) - r_rate * (diff_m.T @ d0_vec))

    lam_max = float(np.linalg.eigvalsh(h_mat)[-1])
    step = 1.0 / max(lam_max, 1e-9)
    max_du = max_rate * dt

    if warm is not None and len(warm) == n:
        u = np.asarray(warm, dtype=float).copy()
    else:
        u = np.full(n, float(steer_prev), dtype=float)

    def project(vec: np.ndarray) -> None:
        prev = float(steer_prev)
        for idx in range(n):
            lo = max(-max_steer, prev - max_du)
            hi = min(max_steer, prev + max_du)
            val = float(vec[idx])
            val = lo if val < lo else (hi if val > hi else val)
            vec[idx] = val
            prev = val

    project(u)
    for _ in range(int(iters)):
        u_next = u - step * (h_mat @ u + g_vec)
        project(u_next)
        if float(np.max(np.abs(u_next - u))) < 1e-7:
            u = u_next
            break
        u = u_next

    ey_pred = np.concatenate([[float(e_y)], y0 + sy @ u])
    epsi_pred = np.concatenate([[float(e_psi)], psi0 + spsi @ u])
    du = diff_m @ u - d0_vec
    cost = float(q_y * np.sum((ey_pred[1:] - ref_arr) ** 2) + q_psi * np.sum(epsi_pred[1:] ** 2)
                 + r * np.sum(u ** 2) + r_rate * np.sum(du ** 2))
    return float(u[0]), {"u": u, "e_y": ey_pred, "e_psi": epsi_pred, "cost": cost}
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
    v_val = float(v)
    steer_out = float(steer)
    lat_clamped = False
    if abs(v_val) > 1e-3:
        delta_lim = math.atan(a_lat_max * wheelbase / (v_val * v_val))
        if abs(steer_out) > delta_lim:
            steer_out = math.copysign(delta_lim, steer_out)
            lat_clamped = True

    accel_out = float(accel)
    ttc = math.inf
    brake = False
    if gap is not None:
        v_close = v_val - float(v_lead)
        if v_close > 1e-6:
            ttc = float(gap) / v_close
            if ttc < ttc_min:
                a_req = -(v_close * v_close) / (2.0 * max(float(gap) - d0, 0.5))
                a_cmd = max(float(a_brake), a_req)
                accel_out = min(accel_out, a_cmd)
                brake = True

    return steer_out, accel_out, {"lat_clamped": lat_clamped, "ttc": float(ttc), "brake": brake}
    # END BONUS
