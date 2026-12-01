"""Local ROS 2 sensor debugger and dead-man joystick for Kenny.

The web server owns no serial ports. Motion requires an independently running
Collision Monitor and the guarded pi5_nav2_drive bridge. Bind to loopback only.
"""
import argparse
from collections import deque
import heapq
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import random
import secrets
import threading
import time
from urllib.error import URLError
from urllib.parse import urlsplit
from urllib.request import Request as UrlRequest, urlopen

if __package__:
    from .pi5_drive_dry_run import TRACK_WIDTH, WHEEL_RADIUS
    from .pi5_nav2_drive import MAX_MANUAL_PWM, valid_manual_pwm
else:
    from pi5_drive_dry_run import TRACK_WIDTH, WHEEL_RADIUS
    from pi5_nav2_drive import MAX_MANUAL_PWM, valid_manual_pwm


MAX_LINEAR = 0.755
MAX_ANGULAR = 6.45
MIN_WHEEL_RPM = 1
MAX_WHEEL_RPM = math.floor(MAX_LINEAR * 60 / (math.tau * WHEEL_RADIUS))
DEFAULT_WHEEL_RPM = 25
DEADMAN_SECONDS = 0.25
LASER_YAW_OFFSET = math.pi  # LiDAR mounted 180 deg rotated relative to base_link forward
ASSET = Path(__file__).resolve().parents[1] / "web" / "pi5_debugger.html"
ARTIFACTS = Path(__file__).resolve().parents[1] / "artifacts" / "pi5"
GESTURE_SERVICE_URL = os.environ.get("KENNY_GESTURE_URL", "http://127.0.0.1:8766")
BASE_X = 0.0
BASE_Y = 0.0
BASE_YAW = 0.0
BASE_YAW_TOLERANCE_DEG = 10.0
GOAL_STOP_DIST = 0.16
GOAL_OVERSHOOT_ARM_DIST = 0.35
GOAL_OVERSHOOT_MARGIN = 0.04
GOAL_FINAL_APPROACH_DIST = 0.65
EMERGENCY_STOP_FRONT = 0.30
EMERGENCY_STOP_LOOK = 0.28
EMERGENCY_STOP_REAR = 0.35
NAV_STUCK_SECONDS = 6.0
BRIDGE_DISARM_SYNC_SECONDS = 1.0


def fetch_gesture_status(base_url=GESTURE_SERVICE_URL, timeout=0.4):
    try:
        with urlopen(f"{base_url.rstrip('/')}/status", timeout=timeout) as reply:
            return json.load(reply)
    except (URLError, OSError, ValueError, TimeoutError):
        return {"available": False, "connected": False}


def send_lid_command(action=None, angle=None, base_url=GESTURE_SERVICE_URL, timeout=0.8):
    payload = {}
    if action is not None:
        action_norm = str(action).strip().lower()
        if action_norm not in ("open", "close"):
            raise ValueError("action must be 'open' or 'close'")
        payload["action"] = action_norm
    elif angle is not None:
        if isinstance(angle, bool) or not isinstance(angle, int) or not 0 <= angle <= 180:
            raise ValueError("angle must be an integer in [0, 180]")
        payload["angle"] = angle
    else:
        raise ValueError("provide action ('open'|'close') or integer angle")
    req = UrlRequest(
        f"{base_url.rstrip('/')}/servo",
        data=json.dumps(payload).encode("utf-8"),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    try:
        with urlopen(req, timeout=timeout) as reply:
            return json.load(reply)
    except (URLError, OSError, ValueError, TimeoutError) as exc:
        raise ValueError(f"gesture lid controller unavailable: {exc}") from exc


def saved_maps():
    """Only expose the explicitly selected local mapping artifacts."""
    candidates = {
        "earlier": ("Earlier manual map · partial, Nov 23",
                    ARTIFACTS / "manual-mapping-20261123" / "partial-map.yaml"),
    }
    baselines = sorted(ARTIFACTS.glob("manual-mapping-20261123-resumed-*/stationary-map.yaml"))
    if baselines:
        candidates["stationary"] = ("Latest stationary baseline · incomplete", baselines[-1])
    return {name: {"label": label, "yaml": path}
            for name, (label, path) in candidates.items() if path.is_file()}


def map_metadata(name):
    import cv2
    import yaml

    info = saved_maps().get(name)
    if info is None:
        raise FileNotFoundError(name)
    metadata = yaml.safe_load(info["yaml"].read_text())
    image_name = metadata["image"]
    if Path(image_name).name != image_name:
        raise ValueError("map image must be in its metadata directory")
    image = cv2.imread(str(info["yaml"].parent / image_name), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise ValueError("map image is missing or invalid")
    origin = metadata.get("origin", [0.0, 0.0, 0.0])
    return {
        "width": int(image.shape[1]),
        "height": int(image.shape[0]),
        "resolution": float(metadata.get("resolution", 0.05)),
        "origin_x": float(origin[0]),
        "origin_y": float(origin[1]),
    }


def map_image(name):
    import cv2
    import yaml

    info = saved_maps().get(name)
    if info is None:
        raise FileNotFoundError(name)
    metadata = yaml.safe_load(info["yaml"].read_text())
    image_name = metadata["image"]
    if Path(image_name).name != image_name:
        raise ValueError("map image must be in its metadata directory")
    image = cv2.imread(str(info["yaml"].parent / image_name), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise ValueError("map image is missing or invalid")
    ok, encoded = cv2.imencode(".png", image)
    if not ok:
        raise ValueError("could not encode map")
    return bytes(encoded)


def valid_wheel_rpm(rpm):
    if type(rpm) is not int or not MIN_WHEEL_RPM <= rpm <= MAX_WHEEL_RPM:
        raise ValueError(f"wheel RPM limit must be a whole number from {MIN_WHEEL_RPM} to {MAX_WHEEL_RPM}")
    return rpm


def _smooth_axis(v):
    """Apply a small center deadzone and gentle quadratic expo for smooth turns."""
    mag = abs(v)
    if mag < 0.05:
        return 0.0
    norm = (mag - 0.05) / 0.95
    curved = 0.45 * norm + 0.55 * norm * norm
    return math.copysign(curved, v)


def plan_shortest_path(grid, meta, start_xy, goal_xy, *, robot_radius=0.20, waypoint_step=0.35, require_found=False):
    """Compute the shortest obstacle-free path on a 2D OccupancyGrid using 8-connected A*.

    `grid` is a 2D sequence/array of shape (height, width) with ROS OccupancyGrid
    values (-1 unknown, 0..100 occupancy probability). Returns a list of (x, y)
    world-frame waypoints ending at `goal_xy`, or `[goal_xy]` if no map path exists.
    """
    w, h = int(meta["width"]), int(meta["height"])
    res = float(meta["resolution"])
    ox, oy = float(meta["origin_x"]), float(meta["origin_y"])
    if w < 2 or h < 2 or res <= 0:
        return [goal_xy]

    def world_to_cell(wx, wy):
        cx = int(math.floor((wx - ox) / res))
        cy = int(math.floor((wy - oy) / res))
        return max(0, min(w - 1, cx)), max(0, min(h - 1, cy))

    def cell_to_world(cx, cy):
        return (ox + (cx + 0.5) * res, oy + (cy + 0.5) * res)

    sx, sy = world_to_cell(*start_xy)
    gx, gy = world_to_cell(*goal_xy)
    if (sx, sy) == (gx, gy):
        return [goal_xy]

    inflate_r = max(1, int(math.ceil(robot_radius / res)))
    soft_r = inflate_r + max(1, int(math.ceil(0.10 / res)))

    # Build obstacle & soft-buffer masks (use numpy/cv2 if available for <2 ms speed).
    try:
        import cv2
        import numpy as np
        arr = np.asarray(grid, dtype=np.int16)
        occ = (arr >= 50).astype(np.uint8)
        k_hard = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * inflate_r + 1, 2 * inflate_r + 1))
        k_soft = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * soft_r + 1, 2 * soft_r + 1))
        blocked = cv2.dilate(occ, k_hard) > 0
        soft = cv2.dilate(occ, k_soft) > 0
        unknown = arr < 0
    except Exception:
        occ_cells = [(x, y) for y in range(h) for x in range(w) if grid[y][x] >= 50]
        blocked = [[False] * w for _ in range(h)]
        soft = [[False] * w for _ in range(h)]
        unknown = [[grid[y][x] < 0 for x in range(w)] for y in range(h)]
        r2_hard = inflate_r * inflate_r
        r2_soft = soft_r * soft_r
        for ox_c, oy_c in occ_cells:
            for dy in range(-soft_r, soft_r + 1):
                ny = oy_c + dy
                if not 0 <= ny < h:
                    continue
                for dx in range(-soft_r, soft_r + 1):
                    nx = ox_c + dx
                    if not 0 <= nx < w:
                        continue
                    d2 = dx * dx + dy * dy
                    if d2 <= r2_hard:
                        blocked[ny][nx] = True
                    if d2 <= r2_soft:
                        soft[ny][nx] = True

    def is_blocked(cx, cy):
        return bool(blocked[cy][cx])

    def snap_free(cx, cy, max_r=8):
        if not is_blocked(cx, cy):
            return (cx, cy)
        for r in range(1, max_r + 1):
            best = None
            best_d2 = 10**9
            for dy in range(-r, r + 1):
                ny = cy + dy
                if not 0 <= ny < h:
                    continue
                for dx in range(-r, r + 1):
                    if abs(dx) != r and abs(dy) != r:
                        continue
                    nx = cx + dx
                    if 0 <= nx < w and not is_blocked(nx, ny):
                        d2 = dx * dx + dy * dy
                        if d2 < best_d2:
                            best_d2 = d2
                            best = (nx, ny)
            if best is not None:
                return best
        return (cx, cy)

    sx, sy = snap_free(sx, sy)
    gx, gy = snap_free(gx, gy)
    if (sx, sy) == (gx, gy):
        return [goal_xy]

    # 8-connected A* with octile heuristic.
    neighbors = (
        (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
        (1, 1, 1.41421356), (1, -1, 1.41421356), (-1, 1, 1.41421356), (-1, -1, 1.41421356),
    )

    def heuristic(cx, cy):
        dx, dy = abs(cx - gx), abs(cy - gy)
        return max(dx, dy) + 0.41421356 * min(dx, dy)

    start_idx = sy * w + sx
    goal_idx = gy * w + gx
    g_score = {start_idx: 0.0}
    came_from = {}
    open_heap = [(heuristic(sx, sy), 0.0, start_idx)]
    closed = set()
    max_expansions = min(40000, w * h)
    expansions = 0
    found = False

    while open_heap and expansions < max_expansions:
        _, cur_g, cur = heapq.heappop(open_heap)
        if cur in closed:
            continue
        if cur == goal_idx:
            found = True
            break
        closed.add(cur)
        expansions += 1
        cx, cy = cur % w, cur // w
        for dx, dy, step_cost in neighbors:
            nx, ny = cx + dx, cy + dy
            if not (0 <= nx < w and 0 <= ny < h):
                continue
            if is_blocked(nx, ny) and (nx, ny) != (gx, gy):
                continue
            # Prevent cutting diagonally through a tight obstacle corner.
            if dx and dy and (is_blocked(cx + dx, cy) or is_blocked(cx, cy + dy)):
                continue
            nidx = ny * w + nx
            if nidx in closed:
                continue
            penalty = 1.0
            if soft[ny][nx]:
                penalty += 0.8
            if unknown[ny][nx]:
                penalty += 0.4
            tentative = cur_g + step_cost * penalty
            if tentative < g_score.get(nidx, math.inf):
                g_score[nidx] = tentative
                came_from[nidx] = cur
                heapq.heappush(open_heap, (tentative + heuristic(nx, ny), tentative, nidx))

    if not found:
        return None if require_found else [goal_xy]

    # Reconstruct cell path and downsample into world waypoints.
    cells_rev = [goal_idx]
    cur = goal_idx
    while cur in came_from:
        cur = came_from[cur]
        cells_rev.append(cur)
    cells_rev.reverse()

    waypoints = []
    last_wx, last_wy = start_xy
    for idx in cells_rev[1:-1]:
        wx, wy = cell_to_world(idx % w, idx // w)
        if math.hypot(wx - last_wx, wy - last_wy) >= waypoint_step:
            waypoints.append((round(wx, 3), round(wy, 3)))
            last_wx, last_wy = wx, wy
    waypoints.append((round(goal_xy[0], 3), round(goal_xy[1], 3)))
    return waypoints


def select_roaming_goal(
    grid,
    meta,
    pose_xy,
    *,
    min_dist=0.75,
    max_dist=2.2,
    robot_radius=0.28,
    recent_goals=(),
    max_attempts=28,
    rng=None,
):
    """Select a nearby free, obstacle-cleared, A*-navigable goal for roaming mode.

    Returns (x, y, yaw) in world meters/radians, or None if no valid free path exists.
    """
    w, h = int(meta["width"]), int(meta["height"])
    res = float(meta["resolution"])
    ox, oy = float(meta["origin_x"]), float(meta["origin_y"])
    if w < 2 or h < 2 or res <= 0:
        return None

    rx, ry = float(pose_xy[0]), float(pose_xy[1])
    inflate_r = max(1, int(math.ceil(robot_radius / res)))
    rand = rng if rng is not None else random

    try:
        import cv2
        import numpy as np

        arr = np.asarray(grid, dtype=np.int16)
        free = (arr >= 0) & (arr < 20)
        occ = (arr >= 50).astype(np.uint8)
        k_hard = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * inflate_r + 1, 2 * inflate_r + 1))
        blocked = cv2.dilate(occ, k_hard) > 0
        # Require candidate cell itself to be known free and away from obstacles
        safe_free = free & (~blocked)
        ys, xs = np.nonzero(safe_free)
        if xs.size == 0:
            return None
        wx_all = ox + (xs.astype(np.float64) + 0.5) * res
        wy_all = oy + (ys.astype(np.float64) + 0.5) * res
        dists = np.hypot(wx_all - rx, wy_all - ry)
        near_mask = (dists >= min_dist) & (dists <= max_dist)
        indices = np.nonzero(near_mask)[0]
        if indices.size == 0:
            wider_mask = (dists >= 0.45) & (dists <= max(3.2, max_dist + 1.0))
            indices = np.nonzero(wider_mask)[0]
        if indices.size == 0:
            return None
        idx_list = indices.tolist()
        rand.shuffle(idx_list)
        candidates = [(float(wx_all[i]), float(wy_all[i]), float(dists[i])) for i in idx_list[: max_attempts * 3]]
    except Exception:
        occ_cells = [(x, y) for y in range(h) for x in range(w) if grid[y][x] >= 50]
        blocked = [[False] * w for _ in range(h)]
        r2 = inflate_r * inflate_r
        for ox_c, oy_c in occ_cells:
            for dy in range(-inflate_r, inflate_r + 1):
                ny = oy_c + dy
                if not 0 <= ny < h:
                    continue
                for dx in range(-inflate_r, inflate_r + 1):
                    nx = ox_c + dx
                    if 0 <= nx < w and dx * dx + dy * dy <= r2:
                        blocked[ny][nx] = True
        near_cands = []
        wide_cands = []
        for cy in range(h):
            wy = oy + (cy + 0.5) * res
            for cx in range(w):
                if blocked[cy][cx] or not (0 <= grid[cy][cx] < 20):
                    continue
                wx = ox + (cx + 0.5) * res
                d = math.hypot(wx - rx, wy - ry)
                if min_dist <= d <= max_dist:
                    near_cands.append((wx, wy, d))
                elif 0.45 <= d <= max(3.2, max_dist + 1.0):
                    wide_cands.append((wx, wy, d))
        candidates = near_cands or wide_cands
        if not candidates:
            return None
        rand.shuffle(candidates)
        candidates = candidates[: max_attempts * 3]

    # Prefer spots not too close to recently visited roaming goals
    def _novelty_key(item):
        wx, wy, _ = item
        if not recent_goals:
            return 0
        min_recent = min(math.hypot(wx - gx, wy - gy) for gx, gy in recent_goals)
        return 0 if min_recent >= 0.55 else 1

    candidates.sort(key=_novelty_key)

    checked = 0
    for wx, wy, straight_d in candidates:
        if checked >= max_attempts:
            break
        checked += 1
        path = plan_shortest_path(
            grid,
            meta,
            (rx, ry),
            (wx, wy),
            robot_radius=0.20,
            waypoint_step=0.35,
            require_found=True,
        )
        if not path:
            continue
        # Verify path is reasonably direct (free and navigable, not a huge detour)
        path_len = 0.0
        px, py = rx, ry
        for pt_x, pt_y in path:
            path_len += math.hypot(pt_x - px, pt_y - py)
            px, py = pt_x, pt_y
        if path_len <= straight_d * 1.85 + 0.8:
            yaw = math.atan2(wy - ry, wx - rx)
            return (round(wx, 3), round(wy, 3), round(yaw, 3))

    return None


def differential_curve_cmd(base_speed, left_pct, right_pct):
    """Convert Left%/Right% differential drive ratio to (vx, wz).

    Tuned skid-steer curve table:
      (100, 100)  -> Straight (150 PWM default run)
      ( 60, 100)  -> Gentle left curve
      ( 30, 100)  -> Sharper left curve
      (  0, 100)  -> Tight left pivot around left wheels
      (-100, 100) -> Spin in place CCW (210 PWM in pi5_nav2_drive)
    """
    v_left = base_speed * (left_pct / 100.0)
    v_right = base_speed * (right_pct / 100.0)
    vx = 0.5 * (v_left + v_right)
    wz = (v_right - v_left) / TRACK_WIDTH
    return (vx, wz)


def joystick_command(x, y, wheel_rpm=DEFAULT_WHEEL_RPM, *, pivot_sign=1.0):
    if not all(type(v) in (float, int) and math.isfinite(v) and -1 <= v <= 1 for v in (x, y)):
        raise ValueError("joystick coordinates must be finite and within [-1, 1]")
    limit = valid_wheel_rpm(wheel_rpm) * math.tau * WHEEL_RADIUS / 60
    mag = min(1.0, math.hypot(x, y))
    if mag < 0.05:
        return 0.0, 0.0
    speed = _smooth_axis(mag) * limit
    # Pure/near-horizontal Left or Right (East/West): zero-stall single-side pivot
    # (outer wheel drives while inner wheel holds 0 RPM / 0 PWM). At max left/right,
    # State.tick() alternates pivot_sign (+1/-1) to turn cleanly in place.
    if abs(x) >= 0.15 and abs(y) <= 0.25:
        v_active = min(speed, MAX_ANGULAR * TRACK_WIDTH)
        direction = -1.0 if x > 0 else 1.0  # x < 0 is Left (CCW +), x > 0 is Right (CW -)
        sign = 1.0 if pivot_sign >= 0 else -1.0
        linear = 0.5 * v_active * sign
        angular = direction * (v_active / TRACK_WIDTH)
        return linear, angular
    # Forward/reverse + smooth diagonal steering (NE/NW/SE/SW):
    # Outer wheel keeps full stick speed while inner wheel slows smoothly (e.g. ~45%
    # at 45 deg NE/NW) without ever reversing, giving smooth, natural arcs.
    forward_sign = -1.0 if y > 0 else 1.0
    denom = abs(x) + abs(y)
    turn_ratio = (abs(x) / denom) if denom > 1e-6 else 0.0
    v_outer = forward_sign * speed
    v_inner = v_outer * max(0.0, 1.0 - 1.1 * turn_ratio)
    if x < 0.0:
        v_left, v_right = v_inner, v_outer
    else:
        v_left, v_right = v_outer, v_inner
    linear = 0.5 * (v_left + v_right)
    angular = (v_right - v_left) / TRACK_WIDTH
    if abs(angular) > MAX_ANGULAR:
        scale = MAX_ANGULAR / abs(angular)
        linear *= scale
        angular *= scale
    return linear, angular


class LidarPeopleTracker:
    """Detect walking people from 2D LiDAR scans by tracking obviously moving human-sized clusters in map frame."""

    def __init__(
        self,
        *,
        min_range=0.25,
        max_range=4.5,
        cluster_gap_m=0.22,
        min_cluster_pts=5,
        min_width_m=0.15,
        max_width_m=0.75,
        match_dist_m=0.65,
        min_speed_mps=0.45,
        min_avg_speed_mps=0.35,
        max_speed_mps=2.5,
        min_displacement_m=0.55,
        min_hits=6,
        min_moving_steps=4,
        min_track_duration_s=0.6,
        min_path_efficiency=0.65,
        track_ttl_s=1.0,
    ):
        self.min_range = min_range
        self.max_range = max_range
        self.cluster_gap_m = cluster_gap_m
        self.min_cluster_pts = min_cluster_pts
        self.min_width_m = min_width_m
        self.max_width_m = max_width_m
        self.match_dist_m = match_dist_m
        self.min_speed_mps = min_speed_mps
        self.min_avg_speed_mps = min_avg_speed_mps
        self.max_speed_mps = max_speed_mps
        self.min_displacement_m = min_displacement_m
        self.min_hits = min_hits
        self.min_moving_steps = min_moving_steps
        self.min_track_duration_s = min_track_duration_s
        self.min_path_efficiency = min_path_efficiency
        self.track_ttl_s = track_ttl_s
        self._next_id = 1
        self._tracks = {}

    def _extract_clusters(self, ranges, angle_min, angle_inc, rx, ry, yaw_rad):
        pts = []
        for i, r in enumerate(ranges):
            if r is None or not (self.min_range <= r <= self.max_range):
                continue
            ang = angle_min + i * angle_inc + yaw_rad
            wx = rx + r * math.cos(ang)
            wy = ry + r * math.sin(ang)
            pts.append((wx, wy, r))

        if len(pts) < self.min_cluster_pts:
            return []

        # 2D spatial clustering (handles beams passing between a person's legs to a background wall)
        n = len(pts)
        visited = [False] * n
        clusters = []
        gap_sq = self.cluster_gap_m * self.cluster_gap_m
        for i in range(n):
            if visited[i]:
                continue
            visited[i] = True
            cl = [pts[i]]
            stack = [i]
            while stack:
                ci = stack.pop()
                cx0, cy0, _ = pts[ci]
                # Check nearby indices in scan order (fast O(n) with wrap-around)
                for offset in range(-8, 9):
                    if offset == 0:
                        continue
                    j = (ci + offset) % n
                    if visited[j]:
                        continue
                    dx = pts[j][0] - cx0
                    dy = pts[j][1] - cy0
                    if (dx * dx + dy * dy) <= gap_sq:
                        visited[j] = True
                        cl.append(pts[j])
                        stack.append(j)
            clusters.append(cl)

        objects = []
        for cl in clusters:
            if len(cl) < self.min_cluster_pts:
                continue
            xs = [p[0] for p in cl]
            ys = [p[1] for p in cl]
            width = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
            if not (self.min_width_m <= width <= self.max_width_m):
                continue
            cx = sum(xs) / len(xs)
            cy = sum(ys) / len(ys)
            dist = min(p[2] for p in cl)
            objects.append((cx, cy, width, dist, len(cl)))
        return objects

    def update(self, now, ranges, angle_min, angle_inc, rx=0.0, ry=0.0, yaw_rad=0.0):
        objects = self._extract_clusters(ranges, angle_min, angle_inc, rx, ry, yaw_rad)

        # Expire stale tracks
        stale = [tid for tid, tr in self._tracks.items() if (now - tr["last_t"]) > self.track_ttl_s]
        for tid in stale:
            del self._tracks[tid]

        unmatched_tracks = set(self._tracks.keys())
        used_objects = set()

        # Greedy nearest-neighbor matching
        pairs = []
        for oi, (cx, cy, width, dist, npts) in enumerate(objects):
            for tid in unmatched_tracks:
                tr = self._tracks[tid]
                dt = max(0.05, now - tr["last_t"])
                pred_x = tr["x"] + tr["vx"] * min(dt, 0.4)
                pred_y = tr["y"] + tr["vy"] * min(dt, 0.4)
                d = math.hypot(cx - pred_x, cy - pred_y)
                max_gate = min(self.match_dist_m, 0.25 + self.max_speed_mps * dt)
                if d <= max_gate:
                    pairs.append((d, tid, oi))
        pairs.sort(key=lambda item: item[0])

        for _d, tid, oi in pairs:
            if tid not in unmatched_tracks or oi in used_objects:
                continue
            unmatched_tracks.remove(tid)
            used_objects.add(oi)
            cx, cy, width, dist, npts = objects[oi]
            tr = self._tracks[tid]
            dt = now - tr["last_t"]
            step_dist = math.hypot(cx - tr["x"], cy - tr["y"])
            tr["path_len"] += step_dist
            if dt >= 0.04:
                inst_vx = (cx - tr["x"]) / dt
                inst_vy = (cy - tr["y"]) / dt
                inst_speed = math.hypot(inst_vx, inst_vy)
                alpha = 0.35
                tr["vx"] = (1.0 - alpha) * tr["vx"] + alpha * inst_vx
                tr["vy"] = (1.0 - alpha) * tr["vy"] + alpha * inst_vy
                if self.min_avg_speed_mps <= inst_speed <= self.max_speed_mps:
                    tr["moving_streak"] += 1
                else:
                    tr["moving_streak"] = 0
            tr["x"] = cx
            tr["y"] = cy
            tr["width"] = width
            tr["dist"] = dist
            tr["npts"] = npts
            tr["last_t"] = now
            tr["hits"] += 1

        # Create new tracks for unmatched clusters
        for oi, (cx, cy, width, dist, npts) in enumerate(objects):
            if oi in used_objects:
                continue
            tid = self._next_id
            self._next_id += 1
            self._tracks[tid] = {
                "id": f"person-{tid}",
                "x0": cx,
                "y0": cy,
                "x": cx,
                "y": cy,
                "vx": 0.0,
                "vy": 0.0,
                "path_len": 0.0,
                "moving_streak": 0,
                "width": width,
                "dist": dist,
                "npts": npts,
                "first_t": now,
                "last_t": now,
                "hits": 1,
            }

        walking = []
        for tr in self._tracks.values():
            if tr["hits"] < self.min_hits:
                continue
            if tr["moving_streak"] < self.min_moving_steps:
                continue
            if (now - tr["last_t"]) > 0.45:
                continue
            elapsed = tr["last_t"] - tr["first_t"]
            if elapsed < self.min_track_duration_s:
                continue
            speed = math.hypot(tr["vx"], tr["vy"])
            disp = math.hypot(tr["x"] - tr["x0"], tr["y"] - tr["y0"])
            avg_speed = disp / elapsed
            path_eff = disp / max(tr["path_len"], 1e-6)
            if (
                self.min_speed_mps <= speed <= self.max_speed_mps
                and avg_speed >= self.min_avg_speed_mps
                and disp >= self.min_displacement_m
                and path_eff >= self.min_path_efficiency
            ):
                conf = min(1.0, 0.55 + 0.08 * min(tr["moving_streak"], 6))
                walking.append({
                    "id": tr["id"],
                    "x": round(tr["x"], 3),
                    "y": round(tr["y"], 3),
                    "vx": round(tr["vx"], 2),
                    "vy": round(tr["vy"], 2),
                    "speed": round(speed, 2),
                    "distance": round(tr["dist"], 2),
                    "width": round(tr["width"], 2),
                    "confidence": round(conf, 2),
                })
        walking.sort(key=lambda p: p["distance"])
        return walking


class State:
    def __init__(self, node):
        from diagnostic_msgs.msg import DiagnosticArray
        from geometry_msgs.msg import PoseStamped, TwistStamped
        from nav_msgs.msg import OccupancyGrid, Odometry
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from rcl_interfaces.srv import SetParametersAtomically
        from sensor_msgs.msg import Image, Imu, JointState, LaserScan
        from std_srvs.srv import SetBool
        from tf2_ros import Buffer, TransformListener

        self.node = node
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)
        self.lock = threading.RLock()
        self.token = secrets.token_urlsafe(32)
        self.armed = False
        self.force_armed = False
        self.arm_pending = False
        self.arm_cancelled = False
        self.wheel_rpm = DEFAULT_WHEEL_RPM
        self.pwm_limit = MAX_MANUAL_PWM
        self.deadline = 0.
        self.request = (0., 0.)
        self.error = ""
        self.goal = None
        self.navigating = False
        self.roaming = False
        self.roam_paused_for_request = False
        self.roam_next_pick_at = 0.
        self.roam_history = deque(maxlen=6)
        self._roam_spawning = False
        self.nav_state = "IDLE"
        self.nav_info = {}
        self.nav_cmd = (0., 0.)
        self.nav_deadline = 0.
        self.nav_started_at = 0.
        self.nav_progress_time = 0.
        self.nav_progress_pose = None
        self.nav_min_dist = math.inf
        self.nav_approached_goal = False
        self.nav_prev_yaw = None
        self.nav_prev_yaw_time = 0.
        self.base_pos_reached = False
        self.nav_path = []
        self.nav_path_index = 0
        self.nav_last_replan = 0.
        self.map_grid = None
        self.bridge_disarmed_since = None
        self.turn180_active = False
        self.turn180_done = False
        self.turn180_accum = 0.
        self.turn180_prev_yaw = None
        self.turn180_dir = 1.
        self.final_approach_start = 0.
        self.final_min_dist = math.inf
        self.people_tracker = LidarPeopleTracker()
        self.walking_people = []
        self.turn360_active = False
        self.turn360_accum = 0.
        self.turn360_prev_yaw = None
        self.turn360_dir = 1.
        self.turn360_arc_sign = 1.
        self.turn360_last_spin = 0.
        self.spin_last_ok = 0.
        self.spin_nudge_sign = 1.
        self.mpu_yaw_rad = 0.
        self.mpu_last_time = None
        self.turn_skid_since = None
        self.turn_skid = False
        self.turn_skid_nudge_until = 0.
        self.turn_skid_nudge_sign = 1.
        self.latest = {}
        self.frames = {}
        self.last_image = {}
        self.publisher = node.create_publisher(TwistStamped, "/cmd_vel_smoothed", 1)
        self.goal_publisher = node.create_publisher(PoseStamped, "/goal_pose", 1)
        self.enable_client = node.create_client(SetBool, "/kenny/drive/enable")
        self.manual_client = node.create_client(SetParametersAtomically, "/kenny/drive/manual_enable")
        for key, topic, kind in (
            ("lidar", "/scan", LaserScan), ("rgb", "/camera/color/image_raw", Image),
            ("depth", "/camera/depth/image_raw", Image), ("odom", "/odom", Odometry),
            ("fused", "/kenny/odom/fused_candidate", Odometry),
            ("wheels", "/kenny/drive/wheel_states", JointState),
            ("boards", "/kenny/drive/board_status", DiagnosticArray),
            ("imu", "/kenny/imu/unverified", Imu),
        ):
            qos = qos_profile_sensor_data if key in ("lidar", "rgb", "depth") else 10
            node.create_subscription(kind, topic, lambda msg, k=key: self.receive(k, msg), qos)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, "/map", self.receive_map, map_qos)
        node.create_timer(.05, self.tick)

    def receive_map(self, msg):
        now = time.monotonic()
        try:
            import cv2
            import numpy as np
            w, h = int(msg.info.width), int(msg.info.height)
            if w < 1 or h < 1 or len(msg.data) != w * h:
                return
            cells = np.asarray(msg.data, dtype=np.int16).reshape(h, w)
            # Flip vertically so row 0 is north (+y) just like saved PGM maps.
            img = np.full((h, w), 120, dtype=np.uint8)
            img[(cells >= 0) & (cells < 20)] = 245
            img[cells >= 20] = 20
            ok, encoded = cv2.imencode(".png", img[::-1])
            if not ok:
                return
            meta = {
                "width": w, "height": h,
                "resolution": float(msg.info.resolution),
                "origin_x": float(msg.info.origin.position.x),
                "origin_y": float(msg.info.origin.position.y),
            }
            with self.lock:
                self.frames["live_map"] = bytes(encoded)
                self.latest["live_map"] = (now, meta)
                self.map_grid = (cells, meta)
        except Exception as exc:
            with self.lock:
                self.error = f"live map view: {exc}"

    def reset_map(self):
        with self.lock:
            was_active = bool(self.armed or self.navigating or getattr(self, "roaming", False))
        if was_active:
            try:
                self.disarm("Map reset by operator", keep_roaming=False)
            except Exception:
                pass
        with self.lock:
            self.map_grid = None
            if hasattr(self, "frames"):
                self.frames.pop("live_map", None)
            if hasattr(self, "latest"):
                self.latest.pop("live_map", None)
            self.goal = None
            self.navigating = False
            self.roaming = False
            self.nav_state = "IDLE"
            self.nav_path = []
            self.nav_path_index = 0
            if hasattr(self, "roam_history"):
                self.roam_history.clear()
            self.people_tracker = LidarPeopleTracker()
            self.walking_people = []
            node = getattr(self, "node", None)

        slam_reset = False
        if node is not None:
            try:
                from slam_toolbox.srv import Reset as SlamReset
                client = getattr(self, "_slam_reset_client", None)
                if client is None:
                    client = node.create_client(SlamReset, "/slam_toolbox/reset")
                    self._slam_reset_client = client
                if client.wait_for_service(timeout_sec=0.5):
                    client.call_async(SlamReset.Request())
                    slam_reset = True
            except Exception:
                pass
        return {"ok": True, "slam_reset": slam_reset}

    def set_goal(self, x, y, yaw=0.0, source="map"):
        from geometry_msgs.msg import PoseStamped
        if not all(type(v) in (int, float) and math.isfinite(v) for v in (x, y, yaw)):
            raise ValueError("goal coordinates must be finite numbers")
        msg = PoseStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)
        self.goal_publisher.publish(msg)
        with self.lock:
            if str(source) != "roam" and self.roaming:
                self.roam_paused_for_request = True
            self.goal = {"x": round(float(x), 3), "y": round(float(y), 3),
                         "yaw": round(math.degrees(yaw), 1), "source": str(source)}

    def clear_goal(self):
        with self.lock:
            self.goal = None
            if self.navigating:
                self.disarm("Goal cleared; stopped")

    def _lidar_sectors(self):
        item = self.latest.get("lidar")
        if not item:
            return (0.0, 0.0, 0.0, 0.0, 0.0)
        lidar = item[1]
        front, look_cone, left, right, rear = [], [], [], [], []
        for i, r in enumerate(lidar["ranges"]):
            if r is None:
                continue
            deg = ((math.degrees(lidar["angle_min"] + i * lidar["angle_increment"]) + 180.0) % 360.0) - 180.0
            if -25.0 <= deg <= 25.0:
                look_cone.append(r)
            if -40.0 <= deg <= 40.0:
                front.append(r)
            elif 40.0 < deg <= 135.0:
                left.append(r)
            elif -135.0 <= deg < -40.0:
                right.append(r)
            else:
                rear.append(r)

        def rmin(vals):
            if not vals:
                return 8.0
            vals.sort()
            return vals[min(2, len(vals) - 1)]

        return rmin(front), rmin(left), rmin(right), rmin(rear), rmin(look_cone)

    def start_goal_nav(self, seconds=35.0):
        with self.lock:
            if not self.goal:
                raise ValueError("drop a goal pin on the map first")
        self.arm(60, MAX_MANUAL_PWM, force=True)
        with self.lock:
            if not self.armed:
                return
            now = time.monotonic()
            self.navigating = True
            self.turn360_active = False
            self.nav_state = "FORWARD"
            self.nav_cmd = (0.0, 0.0)
            self.nav_started_at = now
            self.nav_deadline = now + max(5.0, min(60.0, float(seconds)))
            self.nav_progress_time = now
            self.nav_progress_pose = None
            self.nav_min_dist = math.inf
            self.nav_approached_goal = False
            self.nav_prev_yaw = None
            self.nav_prev_yaw_time = now
            self.base_pos_reached = False
            self.nav_path = []
            self.nav_path_index = 0
            self.nav_last_replan = 0.
            self.bridge_disarmed_since = None
            self.turn180_active = False
            self.turn180_done = False
            self.turn180_accum = 0.0
            self.turn180_prev_yaw = None
            self.turn180_dir = 1.0
            self.final_approach_start = 0.0
            self.final_min_dist = math.inf
            self.spin_last_ok = now
            self.pivot_phase_start = None
            self.pivot_phase_sign = 1.0
            self.turn_skid_since = None
            self.turn_skid = False
            self.turn_skid_nudge_until = 0.0
            self.error = f"Navigating to ({self.goal['x']:.2f}, {self.goal['y']:.2f})"

    def return_to_base(self, seconds=45.0):
        self.set_goal(0.0, 0.0, 0.0, source="return_to_base")
        self.start_goal_nav(seconds=seconds)
        with self.lock:
            self.error = "Returning to base (0.00, 0.00, 0.0°)"

    def set_roaming(self, enabled):
        flag = bool(enabled)
        with self.lock:
            self.roaming = flag
            self.roam_paused_for_request = False
            if flag:
                self.roam_next_pick_at = time.monotonic()
                self.error = "Roaming mode enabled — selecting nearby free path"
            else:
                if self.navigating and self.goal and self.goal.get("source") == "roam":
                    self.disarm("Roaming mode stopped", keep_roaming=False)
                else:
                    self.error = "Roaming mode disabled"

    def handle_gesture_done(self, gesture="ok", seconds=45.0):
        g = str(gesture or "").strip().lower()
        with self.lock:
            if self.roaming:
                self.roam_paused_for_request = False
                self.roam_next_pick_at = time.monotonic() + 0.4
                if self.navigating and self.goal and self.goal.get("source") != "roam":
                    self.disarm(f"Gesture '{g}' received — resuming roaming", keep_roaming=True)
                else:
                    self.error = f"Gesture '{g}' received — resuming roaming"
                return {
                    "ok": True,
                    "action": "resume_roaming",
                    "message": f"Gesture '{g}' — resuming roaming mode",
                }
        if g == "ok":
            self.return_to_base(seconds=seconds)
            return {"ok": True, "action": "return_to_base", "message": "Returning to base"}
        return {"ok": True, "action": "noop", "message": f"Gesture '{g}' acknowledged"}

    def _pick_roam_target(self):
        with self.lock:
            if not self.fresh("odom", 0.50):
                return None
            pose, _ = self._nav_pose()
            map_grid = self.map_grid
            recent = list(self.roam_history)
            front, left, right, rear, _ = self._lidar_sectors()

        rx, ry = float(pose["x"]), float(pose["y"])
        cur_yaw = math.radians(float(pose.get("yaw", 0.0)))

        if map_grid is not None:
            grid, meta = map_grid
            chosen = select_roaming_goal(
                grid,
                meta,
                (rx, ry),
                min_dist=0.75,
                max_dist=2.2,
                robot_radius=0.28,
                recent_goals=recent,
            )
            if chosen is not None:
                return chosen

        # Fallback if SLAM OccupancyGrid is not yet populated: pick clearest LiDAR sector
        sectors = [
            (front, 0.0),
            (left, math.pi / 2.0),
            (right, -math.pi / 2.0),
            (rear, math.pi),
        ]
        sectors.sort(key=lambda item: item[0], reverse=True)
        best_clear, rel_ang = sectors[0]
        if best_clear >= 1.25:
            step_d = min(1.3, max(0.75, best_clear - 0.55))
            ang = cur_yaw + rel_ang
            gx = round(rx + step_d * math.cos(ang), 3)
            gy = round(ry + step_d * math.sin(ang), 3)
            return (gx, gy, round(ang, 3))
        return None

    def _spawn_next_roam_goal(self):
        try:
            target = self._pick_roam_target()
            if target is None:
                with self.lock:
                    if self.roaming and not self.roam_paused_for_request:
                        self.roam_next_pick_at = time.monotonic() + 2.0
                        self.error = "Roaming: waiting for clear nearby path..."
                return
            gx, gy, gyaw = target
            with self.lock:
                if not self.roaming or self.roam_paused_for_request or self.navigating:
                    return
                self.roam_history.append((gx, gy))
            self.set_goal(gx, gy, gyaw, source="roam")
            self.start_goal_nav(seconds=25.0)
            with self.lock:
                if self.navigating:
                    self.error = f"Roaming to ({gx:.2f}, {gy:.2f})"
                else:
                    self.roam_next_pick_at = time.monotonic() + 2.5
        except Exception as exc:
            with self.lock:
                if self.roaming and not self.roam_paused_for_request:
                    self.roam_next_pick_at = time.monotonic() + 2.5
                    self.error = f"Roaming retry: {exc}"
        finally:
            with self.lock:
                self._roam_spawning = False

    def _measure_yaw_rate_dps(self, now, cur_yaw):
        """Return live IMU gyro Z (deg/s) when fresh, else derive yaw rate from pose."""
        if self.fresh("imu", 0.50):
            return self.latest["imu"][1]["gyro_dps"][2]
        prev_yaw = getattr(self, "nav_prev_yaw", None)
        prev_t = getattr(self, "nav_prev_yaw_time", 0.0)
        self.nav_prev_yaw = cur_yaw
        self.nav_prev_yaw_time = now
        if prev_yaw is None or now - prev_t <= 1e-3:
            return 0.0
        dyaw = (cur_yaw - prev_yaw + math.pi) % math.tau - math.pi
        return math.degrees(dyaw) / (now - prev_t)

    def _validate_turn_with_mpu(self, now, direction, front, rear, yaw_rate_dps):
        """Validate in-place turn against live MPU gyro Z; detect wheel skid and trigger breakaway nudge."""
        if not self.fresh("imu", 0.50):
            self.turn_skid_since = None
            self.turn_skid = False
            return 0.0
        # Active breakaway nudge pulse to get off a slippery/skidding spot.
        if now < getattr(self, "turn_skid_nudge_until", 0.0):
            nudge_sign = getattr(self, "turn_skid_nudge_sign", 1.0)
            if (nudge_sign > 0 and front > 0.55) or (nudge_sign < 0 and rear > 0.55):
                return 0.12 * nudge_sign
            self.turn_skid_nudge_until = 0.0
        # MPU confirms physical rotation in the commanded direction (>= 5 deg/s).
        if yaw_rate_dps * direction >= 5.0:
            self.turn_skid_since = None
            self.turn_skid = False
            return 0.0
        skid_since = getattr(self, "turn_skid_since", None)
        if skid_since is None:
            self.turn_skid_since = now
            self.turn_skid = False
            return 0.0
        if now - skid_since >= 1.0:
            self.turn_skid = True
            # Try a brief 0.35 s breakaway nudge if there is safe clearance (> 0.55 m).
            nudge_sign = getattr(self, "turn_skid_nudge_sign", 1.0)
            if nudge_sign > 0 and front <= 0.55 and rear > 0.55:
                nudge_sign = -1.0
            elif nudge_sign < 0 and rear <= 0.55 and front > 0.55:
                nudge_sign = 1.0
            if (nudge_sign > 0 and front > 0.55) or (nudge_sign < 0 and rear > 0.55):
                self.turn_skid_nudge_sign = -nudge_sign
                self.turn_skid_nudge_until = now + 0.35
                self.turn_skid_since = now + 0.35
                return 0.12 * nudge_sign
        return 0.0

    def _in_place_spin(self, now, direction, front, rear, yaw_rate_dps, err_rad=None):
        """Pure 4-wheel counter-rotation in place (-100% / +100%, 210 PWM in drive bridge).

        Uses vx = 0.0 so Kenny spins cleanly on the spot with zero forward/back
        drift, relying on the 210 PWM in-place turn authority in pi5_nav2_drive.py.
        When the MPU gyro is fresh and detects sustained wheel skid (< 5 deg/s
        for >= 1.0 s), applies a brief clearance-checked breakaway nudge.
        """
        vx = self._validate_turn_with_mpu(now, direction, front, rear, yaw_rate_dps)
        if err_rad is None or abs(err_rad) >= math.radians(40.0):
            wz = direction * 2.2
        else:
            gyro_rad = abs(math.radians(yaw_rate_dps))
            mag = max(1.4, min(2.2, 2.8 * abs(err_rad) - 0.12 * gyro_rad))
            wz = direction * mag
        return (vx, wz)

    def _turn_toward(self, now, err, front, rear, yaw_rate_dps):
        """Turn in place via zero-stall alternating pivot to aim directly at the waypoint."""
        direction = 1.0 if err > 0 else -1.0
        return self._in_place_spin(now, direction, front, rear, yaw_rate_dps, err_rad=err)

    @staticmethod
    def _dodge_dir(err, left, right):
        """Prefer dodging toward the goal/waypoint side whenever it has >= 0.55 m clearance."""
        if err > 0.15 and left >= 0.55:
            return 1.0
        if err < -0.15 and right >= 0.55:
            return -1.0
        return 1.0 if left >= right else -1.0

    def _plan_nav_path(self, now, pose):
        """Plan or refresh the shortest A* path on the live SLAM /map to self.goal."""
        goal_xy = (self.goal["x"], self.goal["y"])
        if self.map_grid is None:
            self.nav_path = [goal_xy]
        else:
            grid, meta = self.map_grid
            self.nav_path = plan_shortest_path(grid, meta, (pose["x"], pose["y"]), goal_xy)
        self.nav_path_index = 0
        self.nav_last_replan = now

    def _select_waypoint(self, now, pose):
        """Return the active (wx, wy) lookahead waypoint along the shortest A* path."""
        goal_xy = (self.goal["x"], self.goal["y"])
        if not self.nav_path or (self.map_grid is not None and now - self.nav_last_replan >= 3.0):
            self._plan_nav_path(now, pose)
        # Advance past waypoints Kenny has already reached (within 0.30 m).
        while self.nav_path_index < len(self.nav_path) - 1:
            wx, wy = self.nav_path[self.nav_path_index]
            if math.hypot(wx - pose["x"], wy - pose["y"]) <= 0.30:
                self.nav_path_index += 1
            else:
                break
        return self.nav_path[self.nav_path_index] if self.nav_path else goal_xy

    def start_turn_360(self, direction=1.0, seconds=60.0):
        self.arm(120, MAX_MANUAL_PWM, force=True)
        with self.lock:
            if not self.armed:
                return
            now = time.monotonic()
            self.navigating = True
            self.turn360_active = True
            self.turn180_active = False
            self.turn180_done = False
            self.nav_state = "TURN_360"
            self.nav_cmd = (0.0, 0.0)
            self.nav_started_at = now
            self.nav_deadline = now + max(10.0, min(90.0, float(seconds)))
            self.nav_progress_time = now
            self.nav_progress_pose = None
            self.nav_min_dist = math.inf
            self.nav_approached_goal = False
            self.nav_prev_yaw = None
            self.nav_prev_yaw_time = now
            self.base_pos_reached = False
            self.nav_path = []
            self.nav_path_index = 0
            self.nav_last_replan = 0.
            self.bridge_disarmed_since = None
            self.turn360_accum = 0.0
            self.turn360_prev_yaw = None
            self.turn360_dir = 1.0 if float(direction) >= 0 else -1.0
            self.turn360_arc_sign = 1.0
            self.turn360_last_spin = now
            self.spin_last_ok = now
            self.pivot_phase_start = None
            self.pivot_phase_sign = 1.0
            self.turn_skid_since = None
            self.turn_skid = False
            self.turn_skid_nudge_until = 0.0
            self.error = "Executing 360° MPU-validated turn"

    def _compute_turn360_cmd(self, now):
        if now > self.nav_deadline:
            self.disarm(f"360° turn timed out at {math.degrees(self.turn360_accum):.0f}° (MPU)")
            return (0.0, 0.0)
        if not self.fresh("odom", 0.35) or not self.fresh("lidar", 0.35):
            self.disarm("LiDAR or odometry stale during 360° turn")
            return (0.0, 0.0)
        imu_fresh = self.fresh("imu", 0.50)
        use_mpu = self.fresh("fused", 0.50) and imu_fresh
        pose = self.latest["fused"][1] if use_mpu else self.latest["odom"][1]
        cur_yaw = getattr(self, "mpu_yaw_rad", 0.0) if (imu_fresh and not use_mpu) else math.radians(pose["yaw"])
        gyro_z = self.latest["imu"][1]["gyro_dps"][2] if imu_fresh else 0.0
        if self.turn360_prev_yaw is None:
            self.turn360_prev_yaw = cur_yaw
        dyaw = (cur_yaw - self.turn360_prev_yaw + math.pi) % math.tau - math.pi
        self.turn360_prev_yaw = cur_yaw
        # Only accumulate rotation in the commanded direction (ignores vibration).
        if dyaw * self.turn360_dir > 0:
            self.turn360_accum += abs(dyaw)
        if abs(gyro_z) >= 2.5:
            self.turn360_last_spin = now
        front, left, right, rear, look_clear = self._lidar_sectors()
        deg_done = round(math.degrees(self.turn360_accum), 1)
        cmd = self._in_place_spin(now, self.turn360_dir, front, rear, gyro_z)
        self.nav_info = {
            "source": "MPU+EKF" if use_mpu else ("MPU-gyro" if imu_fresh else "wheel-odom"),
            "dist_m": 0.0,
            "err_deg": round(360.0 - deg_done, 1),
            "gyro_z_dps": round(gyro_z, 1),
            "look_clear_m": round(look_clear, 2),
            "turn360_deg": deg_done,
            "mpu_validated": imu_fresh,
            "turn_skid": bool(getattr(self, "turn_skid", False)),
        }
        if self.turn360_accum >= math.radians(355.0):
            self.disarm(f"360° in-place turn complete! ({deg_done:.0f}° validated by {self.nav_info['source']})")
            return (0.0, 0.0)
        return cmd

    def _check_nav_progress(self, now, pose, cur_yaw):
        """Return False and disarm if Kenny makes no position/yaw progress for NAV_STUCK_SECONDS.

        When the MPU gyro is fresh, yaw progress is validated against MPU-integrated
        rotation so wheel skid on a slippery floor cannot reset the stuck timer.
        """
        imu_fresh = self.fresh("imu", 0.50)
        mpu_yaw = getattr(self, "mpu_yaw_rad", 0.0)
        if self.nav_progress_pose is None:
            self.nav_progress_pose = (pose["x"], pose["y"], cur_yaw, mpu_yaw)
            self.nav_progress_time = now
            return True
        px, py, pyaw = self.nav_progress_pose[:3]
        pmpu = self.nav_progress_pose[3] if len(self.nav_progress_pose) > 3 else mpu_yaw
        moved = math.hypot(pose["x"] - px, pose["y"] - py)
        turned = (
            abs(mpu_yaw - pmpu)
            if imu_fresh
            else abs((cur_yaw - pyaw + math.pi) % math.tau - math.pi)
        )
        if moved >= 0.05 or turned >= math.radians(10.0):
            self.nav_progress_pose = (pose["x"], pose["y"], cur_yaw, mpu_yaw)
            self.nav_progress_time = now
            return True
        if now - self.nav_progress_time >= NAV_STUCK_SECONDS:
            reason = (
                "Navigation stopped: wheels skidding / no MPU rotation progress"
                if getattr(self, "turn_skid", False)
                else "Navigation stopped: no progress (stuck or blocked)"
            )
            self.disarm(reason)
            return False
        return True

    def _update_map_pose(self, now):
        """Query TF2 map -> base_link so goal navigation uses the exact SLAM map frame."""
        tf_buffer = getattr(self, "tf_buffer", None)
        if tf_buffer is None:
            return
        try:
            from rclpy.time import Time
            t = tf_buffer.lookup_transform("map", "base_link", Time())
            tr = t.transform.translation
            q = t.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            self.latest["map_pose"] = (now, {
                "x": round(tr.x, 3),
                "y": round(tr.y, 3),
                "yaw": round(math.degrees(yaw), 1),
            })
        except Exception:
            pass

    def _nav_pose(self):
        """Return (pose_dict, source_label) preferring SLAM map_pose over IMU-fused or raw odom."""
        if self.fresh("map_pose", 0.50):
            return self.latest["map_pose"][1], "SLAM-map"
        if self.fresh("fused", 0.50) and self.fresh("imu", 0.50):
            return self.latest["fused"][1], "MPU+EKF"
        return self.latest["odom"][1], "wheel-odom"

    def _compute_nav_cmd(self, now):
        if self.turn360_active:
            return self._compute_turn360_cmd(now)
        if not self.goal or now > self.nav_deadline:
            self.disarm("Goal navigation timed out")
            return (0.0, 0.0)
        if not self.fresh("odom", 0.35) or not self.fresh("lidar", 0.35):
            self.disarm("LiDAR or odometry stale during navigation")
            return (0.0, 0.0)
        pose, pose_source = self._nav_pose()
        goal_dx = self.goal["x"] - pose["x"]
        goal_dy = self.goal["y"] - pose["y"]
        dist = math.hypot(goal_dx, goal_dy)
        wx, wy = self._select_waypoint(now, pose)
        wp_dx = wx - pose["x"]
        wp_dy = wy - pose["y"]
        front, left, right, rear, look_clear = self._lidar_sectors()
        goal_yaw = math.atan2(goal_dy, goal_dx)
        target_yaw = goal_yaw if dist < GOAL_FINAL_APPROACH_DIST else math.atan2(wp_dy, wp_dx)
        cur_yaw = math.radians(pose["yaw"])
        err = (target_yaw - cur_yaw + math.pi) % math.tau - math.pi
        goal_err = (goal_yaw - cur_yaw + math.pi) % math.tau - math.pi
        gyro_z = self._measure_yaw_rate_dps(now, cur_yaw)
        is_return_base = self.goal.get("source") == "return_to_base"
        self.nav_info = {
            "source": pose_source,
            "dist_m": round(dist, 2),
            "err_deg": round(math.degrees(err), 1),
            "gyro_z_dps": round(gyro_z, 1),
            "look_clear_m": round(look_clear, 2),
            "waypoints": max(0, len(self.nav_path) - self.nav_path_index),
            "mpu_validated": self.fresh("imu", 0.50),
            "turn_skid": bool(getattr(self, "turn_skid", False)),
        }

        if not self._check_nav_progress(now, pose, cur_yaw):
            return (0.0, 0.0)

        # Return-to-base final heading alignment at (0, 0, 0°):
        if is_return_base and (self.base_pos_reached or dist <= GOAL_STOP_DIST):
            self.base_pos_reached = True
            base_yaw_err = (BASE_YAW - cur_yaw + math.pi) % math.tau - math.pi
            self.nav_info["err_deg"] = round(math.degrees(base_yaw_err), 1)
            if abs(base_yaw_err) <= math.radians(BASE_YAW_TOLERANCE_DEG):
                self.disarm(f"Returned to base (0.00, 0.00, 0.0°) [{pose_source}]")
                return (0.0, 0.0)
            self.nav_state = "ALIGN_BASE_YAW"
            return self._in_place_spin(now, 1.0 if base_yaw_err > 0 else -1.0, front, rear, gyro_z, err_rad=base_yaw_err)

        # Exact goal stop: disarm immediately once within GOAL_STOP_DIST (12 cm).
        if dist <= GOAL_STOP_DIST:
            self.disarm(f"Goal reached! ({self.goal['x']:.2f}, {self.goal['y']:.2f}) [{pose_source}]")
            return (0.0, 0.0)

        # Overshoot / closest-approach guard: if Kenny got within 25 cm of the
        # pin and starts moving away by > 4 cm, stop right there instead of orbiting.
        self.nav_min_dist = min(self.nav_min_dist, dist)
        if self.nav_min_dist <= GOAL_OVERSHOOT_ARM_DIST and dist > self.nav_min_dist + GOAL_OVERSHOOT_MARGIN:
            if is_return_base:
                self.base_pos_reached = True
                base_yaw_err = (BASE_YAW - cur_yaw + math.pi) % math.tau - math.pi
                if abs(base_yaw_err) <= math.radians(BASE_YAW_TOLERANCE_DEG):
                    self.disarm(f"Returned to base (closest {self.nav_min_dist:.2f} m, 0.0°) [{pose_source}]")
                    return (0.0, 0.0)
                self.nav_state = "ALIGN_BASE_YAW"
                return self._in_place_spin(now, 1.0 if base_yaw_err > 0 else -1.0, front, rear, gyro_z, err_rad=base_yaw_err)
            self.disarm(
                f"Goal reached (closest {self.nav_min_dist:.2f} m; {pose_source})"
            )
            return (0.0, 0.0)

        # Hard emergency obstacle stop (essential because goal nav uses force=True):
        # never drive forward into an obstacle within the commissioning stop radius.
        if front < EMERGENCY_STOP_FRONT or look_clear < EMERGENCY_STOP_LOOK:
            if dist <= 0.45:
                self.disarm(f"Stopped at goal boundary ({dist:.2f} m; obstacle at {min(front, look_clear):.2f} m)")
                return (0.0, 0.0)
            if rear > 0.45:
                self.nav_state = "REVERSE"
                rev_wz = 1.25 if (err > 0 if abs(err) > 0.2 else left >= right) else -1.25
                return (-0.14, rev_wz)
            self.disarm(f"Emergency obstacle stop (front {front:.2f} m, rear {rear:.2f} m)")
            return (0.0, 0.0)

        # Precision final approach (< 0.65 m): never drive forward if the goal is
        # off to the side or behind Kenny; spin cleanly in place to aim dead-on
        # at the pin (<= 8 deg hysteresis), then creep straight in with tapered speed.
        if dist < GOAL_FINAL_APPROACH_DIST:
            if abs(goal_err) <= math.radians(45.0):
                self.nav_approached_goal = True
            turn_thresh = math.radians(8.0) if self.nav_state == "TURN_TO_GOAL" else math.radians(14.0)
            if abs(goal_err) > turn_thresh:
                # If Kenny was approaching the pin, passed close beside it, and the goal
                # is now behind it, stop right here instead of driving past or orbiting.
                if (
                    getattr(self, "nav_approached_goal", False)
                    and self.nav_min_dist <= GOAL_OVERSHOOT_ARM_DIST
                    and abs(goal_err) > math.radians(75.0)
                ):
                    if is_return_base:
                        self.base_pos_reached = True
                        base_yaw_err = (BASE_YAW - cur_yaw + math.pi) % math.tau - math.pi
                        if abs(base_yaw_err) <= math.radians(BASE_YAW_TOLERANCE_DEG):
                            self.disarm(f"Returned to base (closest {self.nav_min_dist:.2f} m, 0.0°) [{pose_source}]")
                            return (0.0, 0.0)
                        self.nav_state = "ALIGN_BASE_YAW"
                        return self._in_place_spin(now, 1.0 if base_yaw_err > 0 else -1.0, front, rear, gyro_z, err_rad=base_yaw_err)
                    self.disarm(f"Goal reached (passed at {self.nav_min_dist:.2f} m; {pose_source})")
                    return (0.0, 0.0)
                self.nav_state = "TURN_TO_GOAL"
                return self._turn_toward(now, goal_err, front, rear, gyro_z)
            self.nav_state = "FINAL_APPROACH"
            speed = max(0.05, 0.13 * (dist / GOAL_FINAL_APPROACH_DIST)) * max(0.0, math.cos(goal_err))
            gyro_rad = math.radians(gyro_z)
            wz = max(-0.85, min(0.85, 1.8 * goal_err - 0.18 * gyro_rad))
            return (speed, wz)

        # Even outside final approach (0.65..0.90 m), never drive forward if
        # the goal is already beside or behind Kenny (> 65 deg off heading).
        if dist < 0.90 and abs(goal_err) > math.radians(65.0):
            self.nav_state = "TURN_TO_GOAL"
            return self._turn_toward(now, goal_err, front, rear, gyro_z)

        if self.nav_state == "REVERSE":
            if rear < EMERGENCY_STOP_REAR:
                if front < EMERGENCY_STOP_FRONT + 0.05:
                    self.disarm(f"Emergency obstacle stop: boxed in (front {front:.2f} m, rear {rear:.2f} m)")
                    return (0.0, 0.0)
                self.nav_state = "TURN_TO_GOAL"
            elif rear < 0.45 or front >= 0.55:
                self.nav_state = "TURN_TO_GOAL"
            else:
                rev_wz = 1.25 if (err > 0 if abs(err) > 0.2 else left >= right) else -1.25
                return (-0.14, rev_wz)

        # Validate where Kenny is looking with the live LiDAR forward cone (+/-25 deg).
        # When blocked, spin in place (-100%/100% at 210 PWM) toward the clearer side.
        required_clear = min(0.62, max(0.42, dist - 0.10))
        clear_hyst = 0.08 if self.nav_state == "TURN_CLEAR" else 0.0
        if front < 0.58 + clear_hyst or look_clear < required_clear + clear_hyst:
            dodge_sign = self._dodge_dir(err, left, right)
            if rear > 0.55 and front < 0.42:
                self.nav_state = "REVERSE"
                return (-0.14, 1.25 * dodge_sign)
            self.nav_state = "TURN_CLEAR"
            return self._in_place_spin(now, dodge_sign, front, rear, gyro_z)

        # Not facing near the goal (> 35 deg, or finishing an in-place turn down to 12 deg):
        # spin in place (-100% / 100% at 210 PWM) to face the goal FIRST before proceeding.
        spin_thresh = math.radians(12.0) if self.nav_state == "TURN_TO_GOAL" else math.radians(35.0)
        if abs(err) > spin_thresh:
            self.nav_state = "TURN_TO_GOAL"
            return self._turn_toward(now, err, front, rear, gyro_z)

        # Base forward speed (150 PWM default run in pi5_nav2_drive), tapering near goal.
        base_speed = 0.18 if dist > 0.60 else max(0.10, 0.18 * (dist / 0.60))

        # Side-wall gentle curve avoidance (60% / 100%).
        if left < 0.36 and right > left + 0.12:
            self.nav_state = "DODGE_RIGHT"
            return differential_curve_cmd(base_speed, 100, 60)
        if right < 0.36 and left > right + 0.12:
            self.nav_state = "DODGE_LEFT"
            return differential_curve_cmd(base_speed, 60, 100)

        # Facing near the goal -> proceed forward and adjust heading with differential curves:
        #   24..35 deg -> Sharper curve (30% / 100%)
        #   10..24 deg -> Gentle curve  (60% / 100%)
        #    0..10 deg -> Straight      (100% / 100%)
        abs_err_deg = math.degrees(abs(err))
        if abs_err_deg > 24.0:
            self.nav_state = "CURVE_SHARP"
            return differential_curve_cmd(base_speed, 30, 100) if err > 0 else differential_curve_cmd(base_speed, 100, 30)
        if abs_err_deg > 10.0:
            self.nav_state = "CURVE_GENTLE"
            return differential_curve_cmd(base_speed, 60, 100) if err > 0 else differential_curve_cmd(base_speed, 100, 60)

        self.nav_state = "FORWARD"
        gyro_rad = math.radians(gyro_z)
        wz = max(-0.45, min(0.45, 1.2 * err - 0.15 * gyro_rad))
        return (base_speed, wz)

    def receive(self, key, msg):
        now = time.monotonic()
        if key in ("rgb", "depth"):
            # Decode at most five frames/s per stream; never hold the state lock
            # while converting a full-sized camera frame.
            if now - self.last_image.get(key, 0) < .2:
                return
            self.last_image[key] = now
            try:
                from cv_bridge import CvBridge
                import cv2
                import numpy as np
                array = CvBridge().imgmsg_to_cv2(msg, desired_encoding="bgr8" if key == "rgb" else "passthrough")
                if key == "depth":
                    values = array.astype(np.float32)
                    if msg.encoding == "16UC1":
                        values *= .001  # millimeters -> meters
                    valid = np.isfinite(values) & (values > 0)
                    normalized = np.uint8(np.clip(values / 4., 0, 1) * 255)
                    array = cv2.applyColorMap(normalized, cv2.COLORMAP_TURBO)
                    array[~valid] = 0
                ok, encoded = cv2.imencode(".jpg", array, [cv2.IMWRITE_JPEG_QUALITY, 72])
                if not ok:
                    raise ValueError("JPEG encoding failed")
                with self.lock:
                    self.frames[key] = bytes(encoded)
                    self.latest[key] = (now, {"width": msg.width, "height": msg.height})
            except Exception as exc:
                with self.lock:
                    self.error = f"{key} view: {exc}"
            return
        if key == "lidar":
            ranges = [round(v, 2) if math.isfinite(v) and msg.range_min <= v <= msg.range_max else None
                      for v in msg.ranges]
            angle_min = msg.angle_min + LASER_YAW_OFFSET
            data = {"angle_min": angle_min, "angle_increment": msg.angle_increment,
                    "ranges": ranges, "range_max": msg.range_max,
                    "nearest": min((v for v in ranges if v is not None), default=None)}
            with self.lock:
                pose, _ = self._nav_pose()
                rx = float(pose.get("x", 0.0)) if isinstance(pose, dict) else 0.0
                ry = float(pose.get("y", 0.0)) if isinstance(pose, dict) else 0.0
                yaw_rad = math.radians(float(pose.get("yaw", 0.0))) if isinstance(pose, dict) else 0.0
                self.walking_people = self.people_tracker.update(
                    now, ranges, angle_min, msg.angle_increment, rx=rx, ry=ry, yaw_rad=yaw_rad
                )
        elif key in ("odom", "fused"):
            p = msg.pose.pose
            data = {"x": round(p.position.x, 3), "y": round(p.position.y, 3),
                    "yaw": round(math.degrees(2 * math.atan2(p.orientation.z, p.orientation.w)), 1)}
        elif key == "wheels":
            data = {"names": list(msg.name), "rpm": [round(v * 60 / math.tau, 1) for v in msg.velocity]}
        elif key == "imu":
            data = {"frame": msg.header.frame_id,
                    "gyro_dps": [round(math.degrees(v), 2) for v in
                                 (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z)],
                    "accel_mps2": [round(v, 2) for v in
                                   (msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z)]}
            wz = float(msg.angular_velocity.z)
            if math.isfinite(wz):
                prev_t = getattr(self, "mpu_last_time", None)
                if prev_t is not None:
                    dt = now - prev_t
                    if 0.0 < dt <= 0.5:
                        self.mpu_yaw_rad = getattr(self, "mpu_yaw_rad", 0.0) + wz * dt
                self.mpu_last_time = now
        else:
            data = {item.hardware_id: {"state": item.message,
                    **{value.key: value.value for value in item.values}} for item in msg.status}
        with self.lock:
            self.latest[key] = (now, data)

    def fresh(self, key, seconds):
        item = self.latest.get(key)
        return item is not None and time.monotonic() - item[0] < seconds

    def input_available(self):
        # The web app must be the only publisher at the monitor input; Nav2's
        # velocity smoother and a manual joystick must never compete.
        publishers = self.node.get_publishers_info_by_topic("/cmd_vel_smoothed")
        return len(publishers) == 1 and publishers[0].node_name == self.node.get_name()

    def _publish_twist(self, linear, angular):
        if self.publisher is None or self.node is None:
            return
        from geometry_msgs.msg import TwistStamped
        msg = TwistStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x, msg.twist.angular.z = float(linear), float(angular)
        self.publisher.publish(msg)

    def _filter_nav_cmd(self, target_vx, target_wz):
        """Smooth navigation commands while snapping stops and pivot transitions cleanly."""
        if abs(target_vx) < 1e-4 and abs(target_wz) < 1e-4:
            self.nav_cmd = (0.0, 0.0)
            return self.nav_cmd
        alpha = 0.30
        prev_vx, prev_wz = self.nav_cmd
        # Pivot phase flip (forward pivot <-> reverse pivot) or reversal: snap both
        # components so the inactive side stays at 0 RPM instead of counter-rotating.
        if target_vx * prev_vx < 0:
            self.nav_cmd = (target_vx, target_wz)
            return self.nav_cmd
        # Never carry forward/reverse momentum into an in-place spin.
        if abs(target_vx) < 1e-4:
            linear = 0.0
        else:
            linear = alpha * target_vx + (1.0 - alpha) * prev_vx
        # Never carry high turn angular velocity into straight forward motion.
        if abs(prev_wz) > 0.8 and abs(target_wz) < 0.5 and abs(target_vx) >= 1e-4:
            angular = target_wz
        elif abs(target_wz) < 1e-4 or target_wz * prev_wz < 0:
            angular = 0.0 if abs(target_wz) < 1e-4 else 0.65 * target_wz
        else:
            alpha_w = 0.65 if (abs(target_wz) >= 1.0 and abs(prev_wz) < 0.8) else alpha
            angular = alpha_w * target_wz + (1.0 - alpha_w) * prev_wz
        self.nav_cmd = (linear, angular)
        return self.nav_cmd

    def _sync_bridge_disarm(self, now):
        """Sync debugger state if pi5_nav2_drive self-disarmed (e.g. wheel fault)."""
        if not self.navigating or (now - self.nav_started_at) < BRIDGE_DISARM_SYNC_SECONDS:
            self.bridge_disarmed_since = None
            return False
        if not self.fresh("boards", 0.35):
            self.bridge_disarmed_since = None
            return False
        boards = self.latest["boards"][1]
        if len(boards) == 2 and all(int(b.get("armed", "0")) == 0 for b in boards.values()):
            if self.bridge_disarmed_since is None:
                self.bridge_disarmed_since = now
            elif now - self.bridge_disarmed_since >= 0.5:
                self.disarm("Drive bridge disarmed (wheel fault or safety stop)")
                return True
        else:
            self.bridge_disarmed_since = None
        return False

    def disarm(self, reason="", *, keep_roaming=True):
        with self.lock:
            self.armed = False
            self.force_armed = False
            self.navigating = False
            if not keep_roaming:
                self.roaming = False
                self.roam_paused_for_request = False
            elif self.roaming and not self.roam_paused_for_request:
                self.roam_next_pick_at = time.monotonic() + 1.5
            self.turn180_active = False
            self.turn180_done = False
            self.turn360_active = False
            self.nav_state = "IDLE"
            self.nav_cmd = (0., 0.)
            self.manual_stick = (0., 0.)
            self.manual_pivot_start = None
            self.manual_pivot_sign = 1.0
            self.base_pos_reached = False
            self.nav_path = []
            self.nav_path_index = 0
            self.bridge_disarmed_since = None
            self.arm_cancelled = self.arm_pending
            self.request = (0., 0.)
            self.deadline = 0.
            if reason:
                self.error = reason
            # Immediately publish a zero TwistStamped so pi5_nav2_drive halts
            # without waiting for the next 50 ms timer tick or async service reply.
            self._publish_twist(0.0, 0.0)
            if self.manual_client is not None and self.manual_client.service_is_ready():
                from rcl_interfaces.srv import SetParametersAtomically
                self.manual_client.call_async(SetParametersAtomically.Request())
            elif self.enable_client is not None and self.enable_client.service_is_ready():
                from std_srvs.srv import SetBool
                self.enable_client.call_async(SetBool.Request(data=False))

    def arm(self, wheel_rpm, pwm_limit, force=False):
        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
        from rcl_interfaces.srv import SetParametersAtomically

        wheel_rpm = valid_wheel_rpm(wheel_rpm)
        pwm_limit = valid_manual_pwm(pwm_limit)
        with self.lock:
            if self.armed or self.arm_pending:
                raise ValueError("STOP before arming again")
            if not self.fresh("odom", .35):
                raise ValueError("fresh wheel odometry required")
            if not force and not self.fresh("lidar", .35):
                raise ValueError("fresh LiDAR and wheel odometry required")
            if not self.fresh("boards", .35):
                raise ValueError("fresh motor-controller diagnostics required")
            boards = self.latest["boards"][1]
            if len(boards) != 2 or any(
                int(board.get(key, "1")) != 0
                for board in boards.values()
                for key in ("armed", "pwm0", "pwm1")
            ):
                raise ValueError("motor controllers must be disarmed and at zero PWM")
            if not self.input_available():
                raise ValueError("another publisher owns cmd_vel_smoothed; stop Nav2 first")
            if not self.manual_client.service_is_ready():
                raise ValueError("PWM-capable guarded drive bridge unavailable")
            params = [Parameter(name="pwm_limit", value=ParameterValue(
                type=ParameterType.PARAMETER_INTEGER, integer_value=pwm_limit))]
            if force:
                params.append(Parameter(name="force", value=ParameterValue(
                    type=ParameterType.PARAMETER_BOOL, bool_value=True)))
            request = self.manual_client.call_async(SetParametersAtomically.Request(parameters=params))
            self.arm_pending = True
            self.arm_cancelled = False
        try:
            finished = threading.Event()
            request.add_done_callback(lambda _: finished.set())
            if not finished.wait(2):
                self.disarm("drive enable timed out")
                raise ValueError("drive enable timed out")
            result = request.result().result
            with self.lock:
                if self.arm_cancelled:
                    self.disarm("Arm cancelled by STOP")
                    raise ValueError("Arm cancelled by STOP")
                if not result.successful:
                    raise ValueError(result.reason)
                self.wheel_rpm = wheel_rpm
                self.pwm_limit = pwm_limit
                self.armed = True
                self.force_armed = bool(force)
                self.deadline = time.monotonic() + DEADMAN_SECONDS
                self.error = ""
        finally:
            with self.lock:
                self.arm_pending = False

    def drive(self, x, y):
        with self.lock:
            if not self.armed:
                raise ValueError("drive is disarmed")
            # Validate coordinates eagerly so invalid inputs still raise HTTP 400.
            cmd = joystick_command(x, y, self.wheel_rpm)
            self.manual_stick = (float(x), float(y))
            if abs(x) < 0.78 or abs(y) > 0.25:
                self.manual_pivot_start = None
                self.manual_pivot_sign = 1.0
                self.request = cmd
            else:
                now = time.monotonic()
                if getattr(self, "manual_pivot_start", None) is None:
                    self.manual_pivot_start = now
                    self.manual_pivot_sign = 1.0
                self.request = joystick_command(x, y, self.wheel_rpm, pivot_sign=self.manual_pivot_sign)
            self.deadline = time.monotonic() + DEADMAN_SECONDS

    def tick(self):
        with self.lock:
            now = time.monotonic()
            self._update_map_pose(now)
            if self.armed and self.navigating:
                self.deadline = now + DEADMAN_SECONDS
                if self._sync_bridge_disarm(now):
                    linear, angular = (0., 0.)
                else:
                    target_vx, target_wz = self._compute_nav_cmd(now)
                    if self.armed and self.navigating:
                        linear, angular = self._filter_nav_cmd(target_vx, target_wz)
                    else:
                        linear, angular = (0., 0.)
                        self.nav_cmd = (0., 0.)
            else:
                if self.armed and now > self.deadline:
                    self.disarm("joystick heartbeat lost; disarmed")
                if self.armed and (not self.fresh("odom", .35) or (not self.force_armed and not self.fresh("lidar", .35))):
                    self.disarm("sensor or odometry stale; disarmed")
                if self.armed:
                    mx, my = getattr(self, "manual_stick", (0.0, 0.0))
                    if abs(mx) >= 0.78 and abs(my) <= 0.25:
                        pstart = getattr(self, "manual_pivot_start", None)
                        psign = getattr(self, "manual_pivot_sign", 1.0)
                        if pstart is None:
                            pstart = now
                            psign = 1.0
                        elif now - pstart >= 0.40:
                            psign *= -1.0
                            pstart = now
                        self.manual_pivot_start = pstart
                        self.manual_pivot_sign = psign
                        self.request = joystick_command(mx, my, self.wheel_rpm, pivot_sign=psign)
                    linear, angular = self.request
                else:
                    linear, angular = (0., 0.)
                    if (
                        self.roaming
                        and not self.roam_paused_for_request
                        and not self.arm_pending
                        and not self._roam_spawning
                        and now >= self.roam_next_pick_at
                    ):
                        self._roam_spawning = True
                        threading.Thread(target=self._spawn_next_roam_goal, daemon=True).start()
        self._publish_twist(linear, angular)

    def snapshot(self):
        with self.lock:
            now = time.monotonic()
            return {"armed": self.armed, "force_armed": self.force_armed, "arm_pending": self.arm_pending,
                    "navigating": self.navigating, "roaming": self.roaming,
                    "roam_paused_for_request": self.roam_paused_for_request,
                    "nav_state": self.nav_state, "nav_info": self.nav_info,
                    "nav_path": [[x, y] for x, y in self.nav_path[self.nav_path_index:]] if self.navigating else [],
                    "wheel_rpm": self.wheel_rpm, "pwm_limit": self.pwm_limit, "error": self.error,
                    "goal": self.goal,
                    "walking_people": list(self.walking_people),
                    "streams": {k: {"age": round(now - t, 2), **data}
                                for k, (t, data) in self.latest.items()},
                    "bridge_ready": self.manual_client.service_is_ready(),
                    "joystick_available": self.input_available()}


def handler_for(state):
    html = ASSET.read_bytes()

    class Handler(BaseHTTPRequestHandler):
        def respond(self, code, body, mime):
            self.send_response(code)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Security-Policy", "default-src 'self'; script-src 'self' 'unsafe-inline'; style-src 'self' 'unsafe-inline'; img-src 'self' data:; connect-src 'self'")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = urlsplit(self.path).path
            if path == "/":
                self.respond(200, html, "text/html; charset=utf-8")
            elif path == "/api/state":
                self.respond(200, json.dumps({"token": state.token, **state.snapshot()}).encode(), "application/json")
            elif path == "/api/maps":
                items = []
                for name, info in saved_maps().items():
                    entry = {"id": name, "label": info["label"]}
                    try:
                        entry.update(map_metadata(name))
                    except Exception:
                        pass
                    items.append(entry)
                self.respond(200, json.dumps(items).encode(), "application/json")
            elif path == "/api/live-map.png":
                with state.lock:
                    image = state.frames.get("live_map")
                self.respond(200 if image else 503, image or b"live map unavailable",
                             "image/png" if image else "text/plain")
            elif path.startswith("/api/map/") and path.endswith(".png"):
                try:
                    self.respond(200, map_image(path.removeprefix("/api/map/").removesuffix(".png")), "image/png")
                except (FileNotFoundError, ValueError, KeyError):
                    self.respond(404, b"saved map unavailable", "text/plain")
            elif path in ("/api/rgb.jpg", "/api/depth.jpg"):
                with state.lock:
                    image = state.frames.get("rgb" if "rgb" in path else "depth")
                self.respond(200 if image else 503, image or b"camera not available", "image/jpeg" if image else "text/plain")
            elif path == "/api/gesture":
                self.respond(200, json.dumps(fetch_gesture_status()).encode(), "application/json")
            else:
                self.respond(404, b"not found", "text/plain")

        def do_POST(self):
            if self.headers.get("Origin") != f"http://{self.headers.get('Host')}" or self.headers.get("X-Kenny-Token") != state.token:
                self.respond(403, b"forbidden", "text/plain")
                return
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 <= size <= 512 or self.headers.get("Content-Type") != "application/json":
                    raise ValueError("invalid request")
                data = json.loads(self.rfile.read(size))
                path = urlsplit(self.path).path
                if path == "/api/stop":
                    state.disarm("Stopped by operator", keep_roaming=bool(data.get("keep_roaming", False)))
                elif path == "/api/arm":
                    if "force" in data:
                        state.arm(data["wheel_rpm"], data["pwm_limit"], bool(data["force"]))
                    else:
                        state.arm(data["wheel_rpm"], data["pwm_limit"])
                elif path == "/api/drive":
                    state.drive(data["x"], data["y"])
                elif path == "/api/goal":
                    state.set_goal(data["x"], data["y"], data.get("yaw", 0.0), data.get("source", "map"))
                elif path == "/api/goal/go":
                    state.start_goal_nav(data.get("seconds", 35.0))
                elif path == "/api/turn360":
                    state.start_turn_360(data.get("direction", 1.0), data.get("seconds", 30.0))
                elif path == "/api/goal/clear":
                    state.clear_goal()
                elif path == "/api/return-to-base":
                    state.return_to_base(data.get("seconds", 45.0))
                elif path == "/api/roam":
                    state.set_roaming(bool(data.get("enabled", True)))
                elif path == "/api/map/reset":
                    reply = state.reset_map()
                    self.respond(200, json.dumps(reply).encode(), "application/json")
                    return
                elif path == "/api/gesture/done":
                    reply = state.handle_gesture_done(data.get("gesture", "ok"), seconds=data.get("seconds", 45.0))
                    self.respond(200, json.dumps(reply).encode(), "application/json")
                    return
                elif path == "/api/lid":
                    reply = send_lid_command(action=data.get("action"), angle=data.get("angle"))
                    self.respond(200, json.dumps(reply).encode(), "application/json")
                    return
                else:
                    self.respond(404, b"not found", "text/plain")
                    return
                self.respond(200, b'{"ok":true}', "application/json")
            except (KeyError, ValueError, TypeError) as exc:
                self.respond(400, json.dumps({"error": str(exc)}).encode(), "application/json")

    return Handler


def main():
    import rclpy

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("kenny_web_debugger")
    state = State(node)
    thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    thread.start()
    server = ThreadingHTTPServer(("127.0.0.1", args.port), handler_for(state))
    print(f"Kenny debugger: http://127.0.0.1:{args.port}/ (local only, starts disarmed)", flush=True)
    try:
        server.serve_forever(poll_interval=.1)
    except KeyboardInterrupt:
        pass
    finally:
        state.disarm("server stopped")
        server.server_close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
