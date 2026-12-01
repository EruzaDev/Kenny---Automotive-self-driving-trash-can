#!/usr/bin/env python3
"""Pi5 <-> Render Cloud Sync Bridge with Room-Like Architectural Map Vectorizer.

Converts Kenny's ROS 2 SLAM OccupancyGrid (/api/live-map.png or saved .yaml/.pgm)
into a clean, room-like architectural floorplan (rooms, straight walls, obstacle
blocks — no noisy point clouds) and syncs it two-way with the Render Sync API.

When a user drops a goal pin in Kenny-NEW-App, this bridge receives the command
from Render and triggers Kenny's guarded goal navigation via the local
pi5_web_debugger.py HTTP API (which routes through Collision Monitor and
pi5_nav2_drive.py safety stops).

Usage:
  python3 scripts/pi5_render_sync.py --render-url https://your-app.onrender.com
  KENNY_RENDER_URL=https://your-app.onrender.com python3 scripts/pi5_render_sync.py
  python3 scripts/pi5_render_sync.py --render-url http://127.0.0.1:3001 \\
      --map-yaml artifacts/pi5/manual-room-joystick/after-joystick-stop.yaml --once
"""
import argparse
from collections import deque
from datetime import datetime, timezone
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import math
import os
from pathlib import Path
import queue
import shutil
import socket
import subprocess
import sys
import threading
import time
from urllib.error import HTTPError, URLError
from urllib.parse import parse_qs, urlparse
from urllib.request import Request as UrlRequest, urlopen

import numpy as np
from PIL import Image

try:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import pi5_find_components
except Exception:
    pi5_find_components = None

HARDWARE_HINT_MAP = {
    "lidar": "LDR",
    "rplidar": "LDR",
    "left esp32": "LMC",
    "left_esp32": "LMC",
    "left wheel": "LMC",
    "right esp32": "RMC",
    "right_esp32": "RMC",
    "right wheel": "RMC",
    "esp32": "ESP",
    "microcontroller": "MCU",
    "mcu": "MCU",
    "arduino": "ARD",
    "stm32": "STM",
    "imu": "IMU",
    "camera": "CAM",
    "depth": "DEP",
    "ultrasonic": "USR",
    "motor": "MTR",
    "motors": "MTR",
    "encoder": "ENC",
    "encoders": "ENC",
    "servo": "SRV",
    "gesture servo": "SRV",
    "serial": "SER",
    "i2c": "I2C",
}


def hardware_three_letter_hint(name):
    key = str(name or "").strip().lower().replace("_", " ").replace("-", " ")
    if key in HARDWARE_HINT_MAP:
        return HARDWARE_HINT_MAP[key]
    if "lidar" in key:
        return "LDR"
    if "left" in key and any(tok in key for tok in ("esp", "wheel", "motor")):
        return "LMC"
    if "right" in key and any(tok in key for tok in ("esp", "wheel", "motor")):
        return "RMC"
    if "esp" in key:
        return "ESP"
    if "imu" in key:
        return "IMU"
    if "cam" in key or "rgb" in key:
        return "CAM"
    if "arduino" in key:
        return "ARD"
    if "servo" in key or "gesture" in key:
        return "SRV"
    letters = "".join(ch for ch in key.upper() if ch.isalnum())
    return (letters + "HWD")[:3]


def discover_lan_urls(port):
    if not port or int(port) <= 0:
        return []
    port = int(port)
    urls = []
    seen = set()

    def _add(url):
        if url and url not in seen:
            seen.add(url)
            urls.append(url)

    # 1. Gather non-loopback IPv4 addresses via `hostname -I`
    try:
        out = subprocess.check_output(["hostname", "-I"], text=True, timeout=1.5).strip()
        for tok in out.split():
            if "." in tok and not tok.startswith("127.") and not tok.startswith("169.254."):
                _add(f"http://{tok}:{port}/api")
    except Exception:
        pass

    # 2. Fallback UDP socket trick to detect primary outbound LAN IP
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.connect(("192.168.1.1", 80))
            ip = s.getsockname()[0]
            if ip and not ip.startswith("127."):
                _add(f"http://{ip}:{port}/api")
        finally:
            s.close()
    except Exception:
        pass

    # 3. mDNS .local hostname (works on Wi-Fi/hotspot with avahi-daemon)
    try:
        host = socket.gethostname().strip()
        if host and host not in ("localhost", "sandbox"):
            local_host = host if host.endswith(".local") else f"{host}.local"
            _add(f"http://{local_host}:{port}/api")
    except Exception:
        pass
    _add(f"http://kenny.local:{port}/api")
    return urls


# ============================================================================
# Pure-NumPy Morphological Ops & Room-Like Floorplan Vectorizer
# ============================================================================
def _binary_dilate(mask, radius=1):
    if radius <= 0:
        return mask.copy()
    h, w = mask.shape
    padded = np.pad(mask, radius, mode="constant", constant_values=False)
    out = np.zeros_like(mask, dtype=bool)
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            if dx * dx + dy * dy <= radius * radius + 1:
                out |= padded[radius + dy : radius + dy + h, radius + dx : radius + dx + w]
    return out


def _binary_erode(mask, radius=1):
    return ~_binary_dilate(~mask, radius=radius)


def _binary_close(mask, radius=2):
    return _binary_erode(_binary_dilate(mask, radius=radius), radius=radius)


def _binary_open(mask, radius=1):
    return _binary_dilate(_binary_erode(mask, radius=radius), radius=radius)


def _connected_components(mask):
    """Return list of (count, ys_list, xs_list, bbox) for 4-connected True regions."""
    h, w = mask.shape
    visited = np.zeros((h, w), dtype=bool)
    comps = []
    ys, xs = np.nonzero(mask)
    for sy, sx in zip(ys.tolist(), xs.tolist()):
        if visited[sy, sx]:
            continue
        q = deque([(sy, sx)])
        visited[sy, sx] = True
        c_ys = []
        c_xs = []
        min_y = max_y = sy
        min_x = max_x = sx
        while q:
            cy, cx = q.popleft()
            c_ys.append(cy)
            c_xs.append(cx)
            if cy < min_y:
                min_y = cy
            if cy > max_y:
                max_y = cy
            if cx < min_x:
                min_x = cx
            if cx > max_x:
                max_x = cx
            for ny, nx in ((cy - 1, cx), (cy + 1, cx), (cy, cx - 1), (cy, cx + 1)):
                if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not visited[ny, nx]:
                    visited[ny, nx] = True
                    q.append((ny, nx))
        comps.append((len(c_ys), c_ys, c_xs, (min_y, max_y, min_x, max_x)))
    comps.sort(key=lambda item: item[0], reverse=True)
    return comps


def _fill_holes(mask):
    """Fill enclosed False regions inside a True mask via border flood-fill."""
    h, w = mask.shape
    outside = np.zeros((h + 2, w + 2), dtype=bool)
    padded = np.zeros((h + 2, w + 2), dtype=bool)
    padded[1 : h + 1, 1 : w + 1] = mask
    q = deque([(0, 0)])
    outside[0, 0] = True
    while q:
        cy, cx = q.popleft()
        for ny, nx in ((cy - 1, cx), (cy + 1, cx), (cy, cx - 1), (cy, cx + 1)):
            if 0 <= ny < h + 2 and 0 <= nx < w + 2 and not padded[ny, nx] and not outside[ny, nx]:
                outside[ny, nx] = True
                q.append((ny, nx))
    return ~outside[1 : h + 1, 1 : w + 1]


def _trace_outer_polygon(mask):
    """Trace the longest closed outer boundary loop of a binary mask as grid-corner vertices.

    Each pixel (r, c) spans corners (c, r) .. (c+1, r+1). Boundary directed edges
    keep the True region on the right, producing clean closed polygon loops.
    """
    h, w = mask.shape
    edges = {}

    def add_edge(p0, p1):
        edges.setdefault(p0, []).append(p1)

    ys, xs = np.nonzero(mask)
    for r, c in zip(ys.tolist(), xs.tolist()):
        if r == 0 or not mask[r - 1, c]:
            add_edge((c, r), (c + 1, r))
        if c == w - 1 or not mask[r, c + 1]:
            add_edge((c + 1, r), (c + 1, r + 1))
        if r == h - 1 or not mask[r + 1, c]:
            add_edge((c + 1, r + 1), (c, r + 1))
        if c == 0 or not mask[r, c - 1]:
            add_edge((c, r + 1), (c, r))

    best_loop = []
    used = set()
    for start, targets in list(edges.items()):
        for nxt in targets:
            if (start, nxt) in used:
                continue
            loop = [start]
            curr = start
            step = nxt
            while (curr, step) not in used:
                used.add((curr, step))
                loop.append(step)
                prev_dx = step[0] - curr[0]
                prev_dy = step[1] - curr[1]
                curr = step
                cands = [p for p in edges.get(curr, []) if (curr, p) not in used]
                if not cands:
                    break
                if len(cands) == 1:
                    step = cands[0]
                else:
                    # Prefer turning right / going straight to stay on outer contour
                    def turn_rank(p):
                        dx, dy = p[0] - curr[0], p[1] - curr[1]
                        cross = prev_dx * dy - prev_dy * dx
                        dot = prev_dx * dx + prev_dy * dy
                        if cross > 0:
                            return 0
                        if dot > 0:
                            return 1
                        return 2

                    cands.sort(key=turn_rank)
                    step = cands[0]
                if curr == start:
                    break
            if len(loop) > len(best_loop):
                best_loop = loop
    if len(best_loop) > 1 and best_loop[0] == best_loop[-1]:
        best_loop.pop()
    return best_loop


def _rdp(points, epsilon):
    """Ramer-Douglas-Peucker simplification for a closed polygon."""
    if len(points) <= 3:
        return points

    def perp_dist(pt, a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]
        denom = math.hypot(dx, dy)
        if denom < 1e-9:
            return math.hypot(pt[0] - a[0], pt[1] - a[1])
        return abs(dy * pt[0] - dx * pt[1] + b[0] * a[1] - b[1] * a[0]) / denom

    def simplify_open(pts):
        if len(pts) <= 2:
            return pts
        max_d = -1.0
        idx = 0
        for i in range(1, len(pts) - 1):
            d = perp_dist(pts[i], pts[0], pts[-1])
            if d > max_d:
                max_d = d
                idx = i
        if max_d > epsilon:
            left = simplify_open(pts[: idx + 1])
            right = simplify_open(pts[idx:])
            return left[:-1] + right
        return [pts[0], pts[-1]]

    # Split closed polygon at the two farthest vertices for symmetry
    n = len(points)
    p0 = points[0]
    far_i = max(range(1, n), key=lambda i: (points[i][0] - p0[0]) ** 2 + (points[i][1] - p0[1]) ** 2)
    part1 = simplify_open(points[: far_i + 1])
    part2 = simplify_open(points[far_i:] + [points[0]])
    merged = part1[:-1] + part2[:-1]
    return merged if len(merged) >= 3 else points[:3]


def _snap_architectural_polygon(pts, snap_deg=14.0, min_edge_m=0.18):
    """Snap near-orthogonal wall edges to fixed world axes (0/90 deg) so walls never tilt between SLAM updates."""
    if len(pts) < 3:
        return pts

    # Lock to world axes (0 deg / 90 deg) so incremental SLAM never rotates existing walls.
    rot = [[float(x), float(y)] for x, y in pts]
    thresh = math.radians(snap_deg)
    for i in range(len(rot)):
        a = rot[i]
        b = rot[(i + 1) % len(rot)]
        dx, dy = b[0] - a[0], b[1] - a[1]
        if math.hypot(dx, dy) < 1e-6:
            continue
        ang = abs(math.atan2(dy, dx))
        if ang <= thresh or abs(ang - math.pi) <= thresh:
            mid_y = 0.5 * (a[1] + b[1])
            a[1] = b[1] = mid_y
        elif abs(ang - math.pi / 2.0) <= thresh:
            mid_x = 0.5 * (a[0] + b[0])
            a[0] = b[0] = mid_x

    # Drop tiny edges & collinear redundant vertices
    cleaned = []
    for p in rot:
        if not cleaned or math.hypot(p[0] - cleaned[-1][0], p[1] - cleaned[-1][1]) >= min_edge_m:
            cleaned.append(p)
    if len(cleaned) >= 2 and math.hypot(cleaned[0][0] - cleaned[-1][0], cleaned[0][1] - cleaned[-1][1]) < min_edge_m:
        cleaned.pop()

    # Collinear pass
    if len(cleaned) >= 4:
        pruned = []
        m = len(cleaned)
        for i in range(m):
            prev_p = cleaned[(i - 1) % m]
            cur_p = cleaned[i]
            next_p = cleaned[(i + 1) % m]
            v1 = (cur_p[0] - prev_p[0], cur_p[1] - prev_p[1])
            v2 = (next_p[0] - cur_p[0], next_p[1] - cur_p[1])
            l1, l2 = math.hypot(*v1), math.hypot(*v2)
            if l1 < 1e-6 or l2 < 1e-6:
                continue
            cross = abs(v1[0] * v2[1] - v1[1] * v2[0]) / (l1 * l2)
            if cross > 0.08:  # keep corners > ~4.5 deg
                pruned.append(cur_p)
        if len(pruned) >= 3:
            cleaned = pruned

    return [(round(x, 3), round(y, 3)) for x, y in cleaned]


def _polygon_area(pts):
    if len(pts) < 3:
        return 0.0
    area = 0.0
    n = len(pts)
    for i in range(n):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]
        area += x1 * y2 - x2 * y1
    return abs(area) * 0.5


def vectorize_room_map(
    gray_image,
    meta,
    *,
    map_name="Kenny SLAM Map",
    map_id="kenny-slam-live",
    robot_pose=None,
    prev_bounds=None,
):
    """Convert a grayscale ROS OccupancyGrid image into a clean room-like floorplan dict.

    gray_image: 2D uint8 numpy array (row 0 = North/+Y, >=200 free, <=60 occupied)
    meta: dict with resolution, origin_x, origin_y (and width, height)
    """
    h, w = gray_image.shape
    res = float(meta.get("resolution", 0.05))
    ox = float(meta.get("origin_x", 0.0))
    oy = float(meta.get("origin_y", 0.0))

    def corner_to_world(col, row):
        return (round(ox + col * res, 3), round(oy + (h - row) * res, 3))

    def cell_to_world(col, row):
        return (round(ox + (col + 0.5) * res, 3), round(oy + (h - 1 - row + 0.5) * res, 3))

    # Both ROS map_saver PGM (free=254, unknown=205, occ=0) and
    # pi5_web_debugger live-map.png (free=245, unknown=120, occ=20)
    # have free >= 230 and occupied <= 80.
    free_raw = gray_image >= 230
    occ_raw = gray_image <= 80

    # Clean speckles & close small LiDAR ray gaps so the floorplan looks room-like
    close_r = max(1, min(3, int(round(0.12 / res))))
    open_r = max(1, min(2, int(round(0.08 / res))))
    free_clean = _binary_open(_binary_close(free_raw, radius=close_r), radius=open_r)

    min_room_cells = max(25, int(round(0.35 / (res * res))))
    room_comps = _connected_components(free_clean)
    kept_rooms = [c for c in room_comps if c[0] >= min_room_cells][:6]

    # Fallback if map is very small/early in SLAM
    if not kept_rooms and room_comps:
        kept_rooms = room_comps[:1]

    rooms = []
    wall_segments = []
    obstacles = []
    all_x = [0.0]
    all_y = [0.0]
    if robot_pose:
        all_x.append(float(robot_pose.get("x", 0.0)))
        all_y.append(float(robot_pose.get("y", 0.0)))

    for idx, (count, c_ys, c_xs, bbox) in enumerate(kept_rooms):
        comp_mask = np.zeros((h, w), dtype=bool)
        comp_mask[c_ys, c_xs] = True
        filled = _fill_holes(comp_mask)

        # Trace outer architectural room contour
        grid_loop = _trace_outer_polygon(filled)
        world_loop = [corner_to_world(c, r) for c, r in grid_loop]
        simplified = _rdp(world_loop, epsilon=max(0.14, 2.8 * res))
        snapped = _snap_architectural_polygon(simplified)
        if len(snapped) < 3:
            min_y, max_y, min_x, max_x = bbox
            x0, y1 = corner_to_world(min_x, min_y)
            x1, y0 = corner_to_world(max_x + 1, max_y + 1)
            snapped = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]

        xs_p = [p[0] for p in snapped]
        ys_p = [p[1] for p in snapped]
        rx0, rx1 = min(xs_p), max(xs_p)
        ry0, ry1 = min(ys_p), max(ys_p)
        rw = max(0.2, rx1 - rx0)
        rh = max(0.2, ry1 - ry0)
        area_sqm = round(_polygon_area(snapped), 2)

        # Label anchor at median free-space point so it's always inside the room
        med_c = float(np.median(c_xs))
        med_r = float(np.median(c_ys))
        cx, cy = cell_to_world(med_c, med_r)

        aspect = max(rw, rh) / max(0.2, min(rw, rh))
        if idx == 0:
            name = "Main Room"
        elif aspect >= 2.4:
            name = f"Corridor {idx}"
        else:
            name = f"Room {idx + 1}"

        rooms.append({
            "id": f"room-{idx + 1}",
            "name": name,
            "x": round(rx0, 3),
            "y": round(ry0, 3),
            "w": round(rw, 3),
            "h": round(rh, 3),
            "centerX": cx,
            "centerY": cy,
            "areaSqm": area_sqm,
            "points": [{"x": p[0], "y": p[1]} for p in snapped],
        })

        all_x.extend(xs_p)
        all_y.extend(ys_p)

        # Classify each outer polygon edge:
        #   - 'wall': backed by actual LiDAR occupied returns (thick solid wall)
        #   - 'frontier': no LiDAR return / open unseen edge (thin dashed line)
        occ_near = _binary_dilate(occ_raw, radius=max(2, int(round(0.14 / res))))

        def _edge_has_lidar_wall(p1, p2):
            seg_len = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
            steps = max(3, int(math.ceil(seg_len / max(res, 0.05))))
            hits = 0
            for k in range(steps + 1):
                t = k / steps
                wx = p1[0] + (p2[0] - p1[0]) * t
                wy = p1[1] + (p2[1] - p1[1]) * t
                col = int(round((wx - ox) / res - 0.5))
                row = int(round(h - 1 - ((wy - oy) / res - 0.5)))
                if 0 <= row < h and 0 <= col < w and occ_near[row, col]:
                    hits += 1
            return (hits / (steps + 1)) >= 0.35

        n_pts = len(snapped)
        for i in range(n_pts):
            p1 = snapped[i]
            p2 = snapped[(i + 1) % n_pts]
            if math.hypot(p2[0] - p1[0], p2[1] - p1[1]) >= 0.12:
                is_wall = _edge_has_lidar_wall(p1, p2)
                wall_segments.append({
                    "x1": p1[0],
                    "y1": p1[1],
                    "x2": p2[0],
                    "y2": p2[1],
                    "kind": "wall" if is_wall else "frontier",
                    "thickness": 0.16 if is_wall else 0.04,
                })

        # Extract interior furniture / obstacle blocks inside the room
        interior_holes = filled & (~comp_mask)
        interior_occ = _binary_close(interior_holes | (filled & occ_raw), radius=1)
        # Exclude pixels right against the outer perimeter wall
        eroded_room = _binary_erode(filled, radius=2)
        interior_obs = _binary_open(interior_occ & eroded_room, radius=1)

        min_obs_cells = max(6, int(round(0.06 / (res * res))))
        max_obs_cells = int(round(6.0 / (res * res)))
        for o_count, o_ys, o_xs, o_bbox in _connected_components(interior_obs):
            if not (min_obs_cells <= o_count <= max_obs_cells):
                continue
            omin_y, omax_y, omin_x, omax_x = o_bbox
            ox0, oy1 = corner_to_world(omin_x, omin_y)
            ox1, oy0 = corner_to_world(omax_x + 1, omax_y + 1)
            ow = round(max(0.12, ox1 - ox0), 3)
            oh = round(max(0.12, oy1 - oy0), 3)
            obstacles.append({
                "x": ox0,
                "y": oy0,
                "w": ow,
                "h": oh,
                "label": "Obstacle",
            })

    # Monotonic 1m-quantized viewport bounds so the existing room stays pinned in
    # place on screen and smoothly expands outward as Kenny explores (like SLAM).
    min_wx = float(math.floor(min(min(all_x) - 0.8, -3.0)))
    max_wx = float(math.ceil(max(max(all_x) + 0.8, 3.0)))
    min_wy = float(math.floor(min(min(all_y) - 0.8, -3.0)))
    max_wy = float(math.ceil(max(max(all_y) + 0.8, 3.0)))
    if prev_bounds is not None:
        min_wx = min(min_wx, prev_bounds[0])
        max_wx = max(max_wx, prev_bounds[1])
        min_wy = min(min_wy, prev_bounds[2])
        max_wy = max(max_wy, prev_bounds[3])
    width_m = round(max(4.0, max_wx - min_wx), 3)
    height_m = round(max(4.0, max_wy - min_wy), 3)

    return {
        "id": map_id,
        "name": map_name,
        "resolution": res,
        "widthMeters": width_m,
        "heightMeters": height_m,
        "origin": [round(min_wx, 3), round(min_wy, 3), 0.0],
        "coordinateFrame": "ros",
        "rooms": rooms,
        "walls": [],
        "wallSegments": wall_segments,
        "obstacles": obstacles[:25],
    }


def load_yaml_map(yaml_path):
    """Load a ROS saved map (.yaml + .pgm/.png) and return (gray_array, meta_dict)."""
    import yaml

    yaml_file = Path(yaml_path).resolve()
    data = yaml.safe_load(yaml_file.read_text())
    img_path = yaml_file.parent / data["image"]
    gray = np.asarray(Image.open(img_path).convert("L"), dtype=np.uint8)
    origin = data.get("origin", [0.0, 0.0, 0.0])
    meta = {
        "width": int(gray.shape[1]),
        "height": int(gray.shape[0]),
        "resolution": float(data.get("resolution", 0.05)),
        "origin_x": float(origin[0]),
        "origin_y": float(origin[1]),
    }
    return gray, meta


# ============================================================================
# HTTP Helpers (Render Cloud & Local pi5_web_debugger)
# ============================================================================
def _http_json(url, method="GET", payload=None, headers=None, timeout=8.0):
    hdrs = dict(headers or {})
    body = None
    if payload is not None:
        body = json.dumps(payload).encode("utf-8")
        hdrs.setdefault("Content-Type", "application/json")
    req = UrlRequest(url, data=body, headers=hdrs, method=method)
    with urlopen(req, timeout=timeout) as resp:
        raw = resp.read()
        return json.loads(raw.decode("utf-8")) if raw else {}


def _http_bytes(url, timeout=6.0):
    with urlopen(url, timeout=timeout) as resp:
        return resp.read()


DEFAULT_CACHE_DIR = Path(__file__).resolve().parents[1] / "artifacts" / "pi5" / "render-map-cache"
DEFAULT_ARTIFACTS_DIR = Path(__file__).resolve().parents[1] / "artifacts" / "pi5"


def find_latest_saved_yaml(artifacts_dir=DEFAULT_ARTIFACTS_DIR):
    """Find the most recently modified ROS saved map YAML under artifacts/pi5."""
    candidates = []
    if not artifacts_dir.is_dir():
        return None
    for path in artifacts_dir.rglob("*.yaml"):
        if path.name in ("nav2-params.yaml",):
            continue
        try:
            text = path.read_text(errors="ignore")
            if "image:" in text and "resolution:" in text:
                candidates.append((path.stat().st_mtime, path))
        except OSError:
            continue
    if not candidates:
        return None
    candidates.sort(key=lambda item: item[0], reverse=True)
    return candidates[0][1]


class CumulativeWorldMap:
    """Persistent world-aligned occupancy map that preserves all previously known areas.

    Grid convention matches ROS / pi5_web_debugger (row 0 = North / +Y):
      245 = known free space
       20 = known wall / obstacle
      120 = unknown
    """

    def __init__(self, npz_path):
        self.npz_path = Path(npz_path)
        self.grid = None  # 2D uint8 (H, W)
        self.res = 0.05
        self.ox = 0.0
        self.oy = 0.0
        self._load()

    def _load(self):
        if not self.npz_path.is_file():
            return
        try:
            data = np.load(self.npz_path)
            grid = data["grid"]
            if grid.ndim == 2 and grid.size > 0:
                self.grid = grid.astype(np.uint8)
                self.res = float(data["res"])
                self.ox = float(data["ox"])
                self.oy = float(data["oy"])
                print(
                    f"[render-sync] Loaded persistent world map ({self.grid.shape[1]}x{self.grid.shape[0]} @ {self.res}m)",
                    flush=True,
                )
        except Exception as exc:
            print(f"[render-sync] Could not load cumulative map: {exc}", flush=True)

    def save(self):
        if self.grid is None:
            return
        try:
            self.npz_path.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.npz_path.with_name(self.npz_path.stem + ".tmp.npz")
            np.savez_compressed(tmp, grid=self.grid, res=self.res, ox=self.ox, oy=self.oy)
            tmp.replace(self.npz_path)
        except OSError as exc:
            print(f"[render-sync] Failed to save cumulative map: {exc}", flush=True)

    def reset(self):
        self.grid = None
        self.ox = 0.0
        self.oy = 0.0
        try:
            if self.npz_path.exists():
                self.npz_path.unlink()
        except OSError as exc:
            print(f"[render-sync] Failed to remove cumulative map cache: {exc}", flush=True)

    def meta(self):
        if self.grid is None:
            return None
        h, w = self.grid.shape
        return {
            "width": int(w),
            "height": int(h),
            "resolution": float(self.res),
            "origin_x": float(self.ox),
            "origin_y": float(self.oy),
        }

    def merge(self, gray, meta):
        """Merge a new OccupancyGrid image into the persistent world map.

        Previously known free/wall cells are preserved so transient LiDAR
        occlusions or ray flicker never erase already-mapped rooms.
        Returns (new_free_cells, new_occ_cells).
        """
        res = float(meta.get("resolution", 0.05))
        iox = float(meta.get("origin_x", 0.0))
        ioy = float(meta.get("origin_y", 0.0))
        ih, iw = gray.shape

        inc_free = gray >= 230
        inc_occ = gray <= 80

        if self.grid is None or abs(res - self.res) > 1e-4:
            self.res = res
            self.ox = iox
            self.oy = ioy
            self.grid = np.full((ih, iw), 120, dtype=np.uint8)
            self.grid[inc_free] = 245
            self.grid[inc_occ] = 20
            return int(inc_free.sum()), int(inc_occ.sum())

        # Align both grids on a shared world cell lattice (South-up index -> North-up row)
        ch, cw = self.grid.shape
        c_x0 = int(round(self.ox / self.res))
        c_y0 = int(round(self.oy / self.res))
        c_x1 = c_x0 + cw
        c_y1 = c_y0 + ch

        i_x0 = int(round(iox / self.res))
        i_y0 = int(round(ioy / self.res))
        i_x1 = i_x0 + iw
        i_y1 = i_y0 + ih

        u_x0 = min(c_x0, i_x0)
        u_y0 = min(c_y0, i_y0)
        u_x1 = max(c_x1, i_x1)
        u_y1 = max(c_y1, i_y1)
        uw = u_x1 - u_x0
        uh = u_y1 - u_y0

        # Safety cap: avoid runaway grid from corrupted TF/origin spikes (> 80m x 80m)
        if uw > 1600 or uh > 1600:
            return 0, 0

        if uw != cw or uh != ch or u_x0 != c_x0 or u_y0 != c_y0:
            new_grid = np.full((uh, uw), 120, dtype=np.uint8)
            # In North-up arrays, y_top = u_y1, so south-up [c_y0..c_y1] sits at rows [u_y1 - c_y1 .. u_y1 - c_y0]
            r0 = u_y1 - c_y1
            c0 = c_x0 - u_x0
            new_grid[r0 : r0 + ch, c0 : c0 + cw] = self.grid
            self.grid = new_grid
            self.ox = u_x0 * self.res
            self.oy = u_y0 * self.res

        ir0 = u_y1 - i_y1
        ic0 = i_x0 - u_x0
        target = self.grid[ir0 : ir0 + ih, ic0 : ic0 + iw]

        unknown_mask = target == 120
        add_free = unknown_mask & inc_free
        add_occ = unknown_mask & inc_occ
        target[add_free] = 245
        target[add_occ] = 20

        return int(add_free.sum()), int(add_occ.sum())


class KennyRenderBridge:
    def __init__(
        self,
        render_url,
        *,
        debugger_url="http://127.0.0.1:8765",
        api_token="",
        fallback_map_yaml=None,
        cache_dir=DEFAULT_CACHE_DIR,
        robot_name="Kenny-01",
        poll_hz=4.0,
        map_sync_interval=3.0,
        lan_port=None,
    ):
        self.render_url = render_url.rstrip("/")
        if self.render_url.endswith("/api"):
            self.render_api = self.render_url
        else:
            self.render_api = f"{self.render_url}/api"
        self.debugger_url = debugger_url.rstrip("/")
        self.api_token = api_token.strip()
        self.fallback_map_yaml = Path(fallback_map_yaml) if fallback_map_yaml else None
        self.cache_dir = Path(cache_dir)
        self.cache_json = self.cache_dir / "cached-room-map.json"
        self.world_map = CumulativeWorldMap(self.cache_dir / "cumulative-map.npz")
        self.robot_name = robot_name
        self.poll_period = 1.0 / max(0.5, float(poll_hz))
        self.map_sync_interval = max(1.0, float(map_sync_interval))
        if lan_port is None:
            lan_port = int(os.environ.get("KENNY_LAN_PORT", "3001"))
        self.lan_port = int(lan_port)

        self.local_token = ""
        self.last_map_hash = None
        self.last_map_sync = 0.0
        self.last_map_push = 0.0
        self.cells_since_push = 0
        self.live_map_pushed = False
        self.viewport_bounds = None
        self.last_uploaded_floorplan = None
        self.cached_map_pushed = False
        self.handled_commands = set()
        self.prev_navigating = False
        self.initial_goal_dist = 0.0
        self.last_pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
        self.last_hw_probe_at = 0.0
        self.cached_hw_health = {
            "missingSensors": [],
            "sensorHealth": {},
            "hardwareFault": None,
        }
        self.last_recovery = None
        self.last_autofix_sig = ""
        self.last_autofix_at = 0.0

        # Local LAN API & SSE state (works with zero internet over Wi-Fi / hotspot)
        self._lan_lock = threading.RLock()
        self._lan_sse_clients = []
        self._lan_server = None
        self._lan_urls_cache = []
        self._lan_urls_at = 0.0
        self._last_cloud_err_at = 0.0
        now_iso = datetime.now(timezone.utc).isoformat()
        self._lan_waypoints = [
            {"id": "wp-dock", "name": "Base Dock", "x": 0.0, "y": 0.0, "yaw": 0.0, "category": "dock"}
        ]
        self._lan_user_pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
        self._lan_active_goal = None
        self._lan_sync_log = [
            {
                "id": "lan-init-1",
                "timestamp": now_iso,
                "direction": "robot",
                "title": "Kenny LAN API ready",
                "detail": f"Direct Wi-Fi / hotspot control listening on port {self.lan_port}",
                "status": "ok",
            }
        ]
        self._lan_state = {
            "robotName": self.robot_name,
            "online": True,
            "robotConnected": True,
            "connectionMode": "lan",
            "lanUrls": self.get_lan_urls(),
            "armed": False,
            "roaming": False,
            "roamPausedForRequest": False,
            "navState": "IDLE",
            "navDetail": "Ready on LAN",
            "missingSensors": [],
            "sensorHealth": {},
            "hardwareFault": None,
            "hardwareRecovery": None,
            "walkingPeople": [],
            "battery": 88,
            "status": "idle",
            "pose": dict(self.last_pose),
            "userPose": dict(self._lan_user_pose),
            "activeGoal": None,
            "plannedPath": [],
            "progress": 0.0,
            "remainingMeters": 0.0,
            "waypoints": list(self._lan_waypoints),
            "syncLog": list(self._lan_sync_log),
            "lastUpdatedAt": now_iso,
        }

    def get_lan_urls(self, force=False):
        now = time.monotonic()
        if force or (now - self._lan_urls_at) > 15.0:
            self._lan_urls_cache = discover_lan_urls(self.lan_port)
            self._lan_urls_at = now
        return list(self._lan_urls_cache)

    def _add_lan_log(self, direction, title, detail, status="info"):
        entry = {
            "id": f"lan-{int(time.time() * 1000)}-{len(self._lan_sync_log)}",
            "timestamp": datetime.now(timezone.utc).isoformat(),
            "direction": direction,
            "title": title,
            "detail": detail,
            "status": status,
        }
        with self._lan_lock:
            self._lan_sync_log = [entry, *self._lan_sync_log][:30]
            self._lan_state["syncLog"] = list(self._lan_sync_log)

    def _broadcast_lan_event(self, event_name, data):
        payload = f"event: {event_name}\ndata: {json.dumps(data)}\n\n".encode("utf-8")
        with self._lan_lock:
            clients = list(self._lan_sse_clients)
        for q in clients:
            try:
                q.put_nowait(payload)
            except queue.Full:
                try:
                    q.get_nowait()
                    q.put_nowait(payload)
                except Exception:
                    pass

    def get_lan_map(self):
        with self._lan_lock:
            fp = self.last_uploaded_floorplan
        if fp is None:
            fp = self._load_or_build_cached_floorplan(pose=self.last_pose)
        if fp is not None:
            return fp
        return {
            "id": "kenny-lan-default",
            "name": "Kenny Live LAN Map",
            "resolution": 0.05,
            "widthMeters": 10.0,
            "heightMeters": 10.0,
            "origin": [-5.0, -5.0, 0.0],
            "coordinateFrame": "ros",
            "updatedAt": datetime.now(timezone.utc).isoformat(),
            "imageDataUrl": None,
            "rooms": [],
            "walls": [],
            "wallSegments": [],
            "obstacles": [],
        }

    def get_lan_state(self):
        with self._lan_lock:
            snap = dict(self._lan_state)
            snap["lanUrls"] = self.get_lan_urls()
            snap["waypoints"] = list(self._lan_waypoints)
            snap["syncLog"] = list(self._lan_sync_log)
            snap["userPose"] = dict(self._lan_user_pose)
            snap["activeGoal"] = dict(self._lan_active_goal) if self._lan_active_goal else None
            return snap

    def _update_lan_state_from_payload(self, payload):
        now_iso = datetime.now(timezone.utc).isoformat()
        with self._lan_lock:
            prev_status = self._lan_state.get("status")
            self._lan_state.update({
                "robotName": payload.get("robotName", self.robot_name),
                "online": True,
                "robotConnected": True,
                "connectionMode": "lan",
                "lanUrls": self.get_lan_urls(),
                "armed": bool(payload.get("armed", False)),
                "roaming": bool(payload.get("roaming", False)),
                "roamPausedForRequest": bool(payload.get("roamPausedForRequest", False)),
                "navState": str(payload.get("navState") or "IDLE"),
                "navDetail": str(payload.get("navDetail") or ""),
                "missingSensors": list(payload.get("missingSensors") or []),
                "sensorHealth": dict(payload.get("sensorHealth") or {}),
                "hardwareFault": payload.get("hardwareFault"),
                "hardwareRecovery": payload.get("hardwareRecovery", self.last_recovery),
                "walkingPeople": list(payload.get("walkingPeople") or []),
                "status": str(payload.get("status") or "idle"),
                "pose": dict(payload.get("pose") or self.last_pose),
                "plannedPath": list(payload.get("plannedPath") or []),
                "remainingMeters": float(payload.get("remainingMeters") or 0.0),
                "progress": float(payload.get("progress") or 0.0),
                "lastUpdatedAt": now_iso,
            })
            roam_goal = payload.get("roamGoal")
            if isinstance(roam_goal, dict) and "x" in roam_goal and "y" in roam_goal:
                self._lan_active_goal = {
                    "id": f"roam-lan-{roam_goal['x']:.2f}-{roam_goal['y']:.2f}",
                    "x": round(float(roam_goal["x"]), 3),
                    "y": round(float(roam_goal["y"]), 3),
                    "yaw": round(float(roam_goal.get("yaw", 0.0)), 3),
                    "label": "Roaming Nearby",
                    "sourceDevice": "Kenny Roam",
                    "createdAt": self._lan_active_goal["createdAt"] if (self._lan_active_goal and self._lan_active_goal.get("isRoam")) else now_iso,
                    "syncedBackAt": now_iso,
                    "status": "navigating" if self._lan_state["status"] == "navigating" else "reached",
                    "isRoam": True,
                }
            if self._lan_active_goal:
                st = self._lan_state["status"]
                if st in ("navigating", "reached", "canceled"):
                    self._lan_active_goal["status"] = st
            snap = self.get_lan_state()
        if prev_status == "navigating" and snap["status"] == "reached" and snap.get("activeGoal") and not snap["activeGoal"].get("isRoam"):
            self._broadcast_lan_event("goal_reached", snap)
        self._broadcast_lan_event("state", snap)

    def _run_direct_command(self, cmd):
        """Execute a command directly on Pi5 (used by both LAN API and Render command queue)."""
        ctype = cmd.get("type")
        ok = True
        msg = ""
        recovery_status = None
        try:
            if ctype == "goal":
                x = float(cmd["x"])
                y = float(cmd["y"])
                yaw = float(cmd.get("yaw", 0.0))
                label = cmd.get("label", "App Goal")
                if self.prev_navigating:
                    self._local_post("/api/stop", {"keep_roaming": True})
                    time.sleep(0.2)
                self._local_post("/api/goal", {"x": x, "y": y, "yaw": yaw, "source": "render_app"})
                self._local_post("/api/goal/go", {"seconds": 45.0})
                msg = f"Navigating to {label} ({x:.2f}m, {y:.2f}m)"
                print(f"[render-sync] Executing goal -> {msg}", flush=True)
            elif ctype == "return_to_base":
                if self.prev_navigating:
                    self._local_post("/api/stop", {"keep_roaming": True})
                    time.sleep(0.2)
                bx = float(cmd.get("x", 0.0))
                by = float(cmd.get("y", 0.0))
                byaw = float(cmd.get("yaw", 0.0))
                if math.hypot(bx, by) <= 0.05:
                    self._local_post("/api/return-to-base", {"seconds": 50.0})
                    msg = "Returning to Base Dock (0.00, 0.00)"
                else:
                    self._local_post("/api/goal", {"x": bx, "y": by, "yaw": byaw, "source": "return_to_base"})
                    self._local_post("/api/goal/go", {"seconds": 50.0})
                    msg = f"Returning to Base Dock ({bx:.2f}m, {by:.2f}m)"
                print(f"[render-sync] Executing return_to_base -> {msg}", flush=True)
            elif ctype == "roam":
                enabled = bool(cmd.get("enabled", True))
                self._local_post("/api/roam", {"enabled": enabled})
                msg = "Roaming mode enabled on Pi5" if enabled else "Roaming mode stopped on Pi5"
                print(f"[render-sync] Executing roam -> {msg}", flush=True)
            elif ctype == "reset_map":
                slam_reset = self._reset_local_map()
                msg = (
                    "SLAM map reset on Pi5 — rebuilding from live LiDAR"
                    if slam_reset
                    else "Cached map cleared on Pi5 — rebuilding from live LiDAR"
                )
                print(f"[render-sync] Executing reset_map -> {msg}", flush=True)
            elif ctype == "cancel":
                self._local_post("/api/stop", {"keep_roaming": False})
                msg = "Emergency stop — drive bridge disarmed"
                print("[render-sync] Executing cancel/stop", flush=True)
            elif ctype == "find_hardware":
                requested_missing = [str(x).strip() for x in (cmd.get("missing") or []) if str(x).strip()]
                requested_codes = [str(x).strip().upper() for x in (cmd.get("codes") or []) if str(x).strip()]
                print(
                    f"[render-sync] Executing find_hardware (requested={requested_codes or requested_missing})",
                    flush=True,
                )
                hw = self._probe_hardware_health(force=True)
                still_missing = list(hw.get("missingSensors") or [])
                if still_missing:
                    time.sleep(1.5)
                    hw = self._probe_hardware_health(force=True)
                    still_missing = list(hw.get("missingSensors") or [])
                if not still_missing:
                    recovery_status = "fixed"
                    msg = "All missing sensors & controllers found on Pi5"
                    self.last_recovery = {
                        "status": "fixed",
                        "target": [],
                        "codes": [],
                        "message": msg,
                        "updatedAt": datetime.now(timezone.utc).isoformat(),
                    }
                    print(f"[render-sync] find_hardware -> {msg}", flush=True)
                else:
                    still_codes = [hardware_three_letter_hint(m) for m in still_missing]
                    launched, launch_msg = self._trigger_agy_autofix(still_missing, still_codes)
                    recovery_status = "autofix_triggered" if launched else "error"
                    ok = launched
                    msg = launch_msg
                    self.last_recovery = {
                        "status": recovery_status,
                        "target": still_missing,
                        "codes": still_codes,
                        "message": msg,
                        "updatedAt": datetime.now(timezone.utc).isoformat(),
                    }
            else:
                ok = False
                msg = f"Unknown command type: {ctype}"
        except HTTPError as exc:
            ok = False
            try:
                err_body = exc.read().decode("utf-8", errors="replace")
                parsed = json.loads(err_body)
                msg = parsed.get("error", err_body)
            except Exception:
                msg = f"HTTP {exc.code}: {exc.reason}"
            print(f"[render-sync] Command {ctype} rejected by Pi5: {msg}", flush=True)
        except Exception as exc:
            ok = False
            msg = str(exc)
            print(f"[render-sync] Command {ctype} failed: {msg}", flush=True)
        return ok, msg, recovery_status

    def start_lan_server(self):
        if not self.lan_port or self.lan_port <= 0 or self._lan_server is not None:
            return
        bridge = self

        class LanHandler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, format, *args):
                return

            def _send_cors(self):
                self.send_header("Access-Control-Allow-Origin", "*")
                self.send_header("Access-Control-Allow-Methods", "GET, POST, DELETE, OPTIONS")
                self.send_header("Access-Control-Allow-Headers", "Content-Type, Authorization")
                self.send_header("Access-Control-Allow-Private-Network", "true")

            def _check_auth(self, parsed):
                if not bridge.api_token:
                    return True
                if parsed.path == "/api/health":
                    return True
                auth = self.headers.get("Authorization", "")
                if auth == f"Bearer {bridge.api_token}":
                    return True
                qs = parse_qs(parsed.query)
                if qs.get("token", [""])[0] == bridge.api_token:
                    return True
                self._send_json(401, {"error": "Unauthorized"})
                return False

            def _read_json(self):
                try:
                    length = int(self.headers.get("Content-Length", "0"))
                except ValueError:
                    length = 0
                if length <= 0:
                    return {}
                raw = self.rfile.read(length)
                try:
                    return json.loads(raw.decode("utf-8"))
                except Exception:
                    return {}

            def _send_json(self, code, data):
                body = json.dumps(data).encode("utf-8")
                self.send_response(code)
                self._send_cors()
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_OPTIONS(self):
                self.send_response(204)
                self._send_cors()
                self.send_header("Content-Length", "0")
                self.end_headers()

            def do_GET(self):
                parsed = urlparse(self.path)
                if not self._check_auth(parsed):
                    return
                if parsed.path == "/api/health":
                    now_iso = datetime.now(timezone.utc).isoformat()
                    self._send_json(200, {
                        "ok": True,
                        "mode": "lan",
                        "robotConnected": True,
                        "robotLastSeenAt": now_iso,
                        "robotName": bridge.robot_name,
                        "lanUrls": bridge.get_lan_urls(),
                        "hostname": socket.gethostname(),
                    })
                elif parsed.path == "/api/map":
                    self._send_json(200, bridge.get_lan_map())
                elif parsed.path == "/api/state":
                    self._send_json(200, bridge.get_lan_state())
                elif parsed.path == "/api/events":
                    self.send_response(200)
                    self._send_cors()
                    self.send_header("Content-Type", "text/event-stream")
                    self.send_header("Cache-Control", "no-cache")
                    self.send_header("Connection", "keep-alive")
                    self.end_headers()
                    q = queue.Queue(maxsize=32)
                    with bridge._lan_lock:
                        bridge._lan_sse_clients.append(q)
                    try:
                        init = {"map": bridge.get_lan_map(), "state": bridge.get_lan_state()}
                        self.wfile.write(f"event: connected\ndata: {json.dumps(init)}\n\n".encode("utf-8"))
                        self.wfile.flush()
                        while True:
                            try:
                                msg = q.get(timeout=15.0)
                                self.wfile.write(msg)
                                self.wfile.flush()
                            except queue.Empty:
                                self.wfile.write(b": ping\n\n")
                                self.wfile.flush()
                    except Exception:
                        pass
                    finally:
                        with bridge._lan_lock:
                            if q in bridge._lan_sse_clients:
                                bridge._lan_sse_clients.remove(q)
                else:
                    self._send_json(404, {"error": "Not found"})

            def do_POST(self):
                parsed = urlparse(self.path)
                if not self._check_auth(parsed):
                    return
                body = self._read_json()
                now_iso = datetime.now(timezone.utc).isoformat()

                if parsed.path == "/api/goal":
                    x = body.get("x")
                    y = body.get("y")
                    if not isinstance(x, (int, float)) or not isinstance(y, (int, float)):
                        self._send_json(400, {"error": "x and y coordinates are required"})
                        return
                    yaw = float(body.get("yaw", 0.0) or 0.0)
                    label = str(body.get("label") or "LAN Goal")
                    return_to_base = bool(body.get("returnToBase", False))
                    device_id = str(body.get("deviceId") or "LAN Device")
                    goal = {
                        "id": f"goal-lan-{int(time.time() * 1000)}",
                        "x": round(float(x), 3),
                        "y": round(float(y), 3),
                        "yaw": round(yaw, 3),
                        "label": label,
                        "sourceDevice": device_id,
                        "createdAt": now_iso,
                        "syncedBackAt": now_iso,
                        "status": "navigating",
                    }
                    ok, msg, _ = bridge._run_direct_command({
                        "type": "return_to_base" if return_to_base else "goal",
                        "x": goal["x"],
                        "y": goal["y"],
                        "yaw": goal["yaw"],
                        "label": label,
                    })
                    goal["status"] = "navigating" if ok else "canceled"
                    with bridge._lan_lock:
                        bridge._lan_active_goal = goal
                        bridge._lan_state["status"] = goal["status"]
                        bridge._lan_state["navDetail"] = msg
                    bridge._add_lan_log("outbound", f"LAN goal: {label}", msg, "ok" if ok else "warn")
                    snap = bridge.get_lan_state()
                    bridge._broadcast_lan_event("goal_synced", {"goal": goal, "state": snap})
                    bridge._broadcast_lan_event("state", snap)
                    self._send_json(200 if ok else 500, {"ok": ok, "goal": goal, "state": snap, "message": msg})

                elif parsed.path == "/api/roam":
                    enabled = bool(body.get("enabled", True))
                    ok, msg, _ = bridge._run_direct_command({"type": "roam", "enabled": enabled})
                    with bridge._lan_lock:
                        bridge._lan_state["roaming"] = enabled if ok else bridge._lan_state.get("roaming", False)
                        bridge._lan_state["navDetail"] = msg
                    bridge._add_lan_log("outbound", "LAN Roaming Mode", msg, "ok" if ok else "warn")
                    snap = bridge.get_lan_state()
                    bridge._broadcast_lan_event("state", snap)
                    self._send_json(200 if ok else 500, {"ok": ok, "roaming": snap["roaming"], "state": snap})

                elif parsed.path == "/api/hardware/find":
                    missing = [str(s).strip() for s in (body.get("missing") or []) if str(s).strip()]
                    codes = [str(s).strip().upper() for s in (body.get("codes") or []) if str(s).strip()]
                    ok, msg, rec_status = bridge._run_direct_command({
                        "type": "find_hardware",
                        "missing": missing,
                        "codes": codes,
                    })
                    recovery = bridge.last_recovery or {
                        "status": rec_status or ("fixed" if ok else "error"),
                        "target": missing,
                        "codes": codes,
                        "message": msg,
                        "updatedAt": now_iso,
                    }
                    with bridge._lan_lock:
                        bridge._lan_state["hardwareRecovery"] = recovery
                    bridge._add_lan_log("outbound", "LAN Hardware Recovery", msg, "ok" if rec_status == "fixed" else "warn")
                    snap = bridge.get_lan_state()
                    bridge._broadcast_lan_event("state", snap)
                    self._send_json(200, {"ok": ok, "dispatchedToRobot": True, "recovery": recovery, "state": snap})

                elif parsed.path == "/api/dock":
                    x = body.get("x")
                    y = body.get("y")
                    if not isinstance(x, (int, float)) or not isinstance(y, (int, float)):
                        self._send_json(400, {"error": "x and y coordinates are required"})
                        return
                    dock = {
                        "id": "wp-dock",
                        "name": str(body.get("name") or "Base Dock"),
                        "x": round(float(x), 2),
                        "y": round(float(y), 2),
                        "yaw": round(float(body.get("yaw", 0.0) or 0.0), 3),
                        "category": "dock",
                    }
                    with bridge._lan_lock:
                        others = [w for w in bridge._lan_waypoints if w.get("category") != "dock" and w.get("id") != "wp-dock"]
                        bridge._lan_waypoints = [dock, *others]
                    snap = bridge.get_lan_state()
                    bridge._broadcast_lan_event("state", snap)
                    self._send_json(200, {"ok": True, "dock": dock, "state": snap})

                elif parsed.path == "/api/user-pose":
                    with bridge._lan_lock:
                        bridge._lan_user_pose = {
                            "x": float(body.get("x", 0.0) or 0.0),
                            "y": float(body.get("y", 0.0) or 0.0),
                            "yaw": float(body.get("yaw", 0.0) or 0.0),
                        }
                        user_pose = dict(bridge._lan_user_pose)
                    bridge._broadcast_lan_event("state", bridge.get_lan_state())
                    self._send_json(200, user_pose)

                elif parsed.path == "/api/waypoints":
                    name = str(body.get("name") or "").strip()[:32]
                    x = body.get("x")
                    y = body.get("y")
                    if not name or not isinstance(x, (int, float)) or not isinstance(y, (int, float)):
                        self._send_json(400, {"error": "name, x, and y are required"})
                        return
                    wp = {
                        "id": f"wp-{int(time.time() * 1000)}",
                        "name": name,
                        "x": round(float(x), 2),
                        "y": round(float(y), 2),
                        "yaw": float(body.get("yaw", 0.0) or 0.0),
                        "category": "custom",
                    }
                    with bridge._lan_lock:
                        bridge._lan_waypoints.append(wp)
                    bridge._broadcast_lan_event("state", bridge.get_lan_state())
                    self._send_json(201, wp)

                elif parsed.path == "/api/map/reset":
                    ok, msg, _ = bridge._run_direct_command({"type": "reset_map"})
                    bridge._add_lan_log("outbound", "LAN Map Reset", msg, "ok" if ok else "warn")
                    snap = bridge.get_lan_state()
                    fp = bridge.get_lan_map()
                    bridge._broadcast_lan_event("map", fp)
                    bridge._broadcast_lan_event("state", snap)
                    self._send_json(200 if ok else 500, {"ok": ok, "dispatchedToRobot": True, "map": fp, "state": snap, "message": msg})

                elif parsed.path == "/api/map":
                    fp = dict(bridge.get_lan_map())
                    fp.update({
                        "id": f"lan-custom-{int(time.time() * 1000)}",
                        "name": str(body.get("name") or fp.get("name") or "Custom Map"),
                        "resolution": float(body.get("resolution", fp.get("resolution", 0.05)) or 0.05),
                        "widthMeters": float(body.get("widthMeters", fp.get("widthMeters", 10.0)) or 10.0),
                        "heightMeters": float(body.get("heightMeters", fp.get("heightMeters", 10.0)) or 10.0),
                        "imageDataUrl": body.get("imageDataUrl"),
                        "updatedAt": now_iso,
                    })
                    with bridge._lan_lock:
                        bridge.last_uploaded_floorplan = fp
                    bridge._broadcast_lan_event("map", fp)
                    self._send_json(200, fp)
                else:
                    self._send_json(404, {"error": "Not found"})

            def do_DELETE(self):
                parsed = urlparse(self.path)
                if not self._check_auth(parsed):
                    return
                if parsed.path == "/api/goal":
                    ok, msg, _ = bridge._run_direct_command({"type": "cancel"})
                    with bridge._lan_lock:
                        bridge._lan_state["roaming"] = False
                        bridge._lan_state["roamPausedForRequest"] = False
                        bridge._lan_state["status"] = "canceled"
                        bridge._lan_state["navDetail"] = msg
                        if bridge._lan_active_goal:
                            bridge._lan_active_goal["status"] = "canceled"
                    bridge._add_lan_log("outbound", "LAN Emergency Stop", msg, "warn")
                    snap = bridge.get_lan_state()
                    bridge._broadcast_lan_event("state", snap)
                    self._send_json(200, {"ok": ok, "state": snap})
                elif parsed.path.startswith("/api/waypoints/"):
                    wp_id = parsed.path.split("/api/waypoints/", 1)[1]
                    with bridge._lan_lock:
                        bridge._lan_waypoints = [w for w in bridge._lan_waypoints if w.get("id") != wp_id]
                    bridge._broadcast_lan_event("state", bridge.get_lan_state())
                    self._send_json(200, {"ok": True})
                else:
                    self._send_json(404, {"error": "Not found"})

        class ReusableThreadingHTTPServer(ThreadingHTTPServer):
            allow_reuse_address = True
            daemon_threads = True

        try:
            self._lan_server = ReusableThreadingHTTPServer(("0.0.0.0", self.lan_port), LanHandler)
            t = threading.Thread(target=self._lan_server.serve_forever, daemon=True, name="kenny-lan-api")
            t.start()
            urls = ", ".join(self.get_lan_urls(force=True))
            print(f"[render-sync] LAN API server listening on 0.0.0.0:{self.lan_port} ({urls})", flush=True)
        except OSError as exc:
            print(f"[render-sync] Failed to start LAN API server on port {self.lan_port}: {exc}", flush=True)

    def _save_local_cache(self, floorplan, png_bytes=None, live_meta=None):
        try:
            self.cache_dir.mkdir(parents=True, exist_ok=True)
            tmp = self.cache_json.with_suffix(".json.tmp")
            tmp.write_text(json.dumps(floorplan, indent=2), encoding="utf-8")
            tmp.replace(self.cache_json)
            if png_bytes and live_meta:
                png_path = self.cache_dir / "cached-live-map.png"
                png_path.write_bytes(png_bytes)
                yaml_path = self.cache_dir / "cached-live-map.yaml"
                yaml_path.write_text(
                    f"image: cached-live-map.png\n"
                    f"mode: trinary\n"
                    f"resolution: {float(live_meta.get('resolution', 0.05)):.4f}\n"
                    f"origin: [{float(live_meta.get('origin_x', 0.0)):.4f}, {float(live_meta.get('origin_y', 0.0)):.4f}, 0]\n"
                    f"negate: 0\n"
                    f"occupied_thresh: 0.65\n"
                    f"free_thresh: 0.196\n",
                    encoding="utf-8",
                )
        except OSError as exc:
            print(f"[render-sync] local cache write failed: {exc}", flush=True)

    def _load_or_build_cached_floorplan(self, pose=None):
        if self.last_uploaded_floorplan is not None:
            return self.last_uploaded_floorplan
        if self.cache_json.is_file():
            try:
                data = json.loads(self.cache_json.read_text(encoding="utf-8"))
                if isinstance(data, dict) and data.get("widthMeters") and data.get("heightMeters"):
                    self.last_uploaded_floorplan = data
                    return data
            except Exception as exc:
                print(f"[render-sync] cached JSON unreadable: {exc}", flush=True)

        yaml_path = self.fallback_map_yaml
        if yaml_path is None or not yaml_path.is_file():
            yaml_path = find_latest_saved_yaml()
        if yaml_path and yaml_path.is_file():
            try:
                gray, meta = load_yaml_map(yaml_path)
                fp = vectorize_room_map(gray, meta, map_name=yaml_path.name, robot_pose=pose)
                self._save_local_cache(fp)
                self.last_uploaded_floorplan = fp
                return fp
            except Exception as exc:
                print(f"[render-sync] fallback YAML load failed ({yaml_path}): {exc}", flush=True)
        return None

    def _push_floorplan(self, floorplan, label="room map"):
        with self._lan_lock:
            self.last_uploaded_floorplan = floorplan
        self._broadcast_lan_event("map", floorplan)
        reply = _http_json(
            f"{self.render_api}/robot/map",
            method="POST",
            payload=floorplan,
            headers=self._render_headers(),
            timeout=15.0,
        )
        self.cached_map_pushed = True
        print(
            f"[render-sync] Synced & autosaved {label} ({floorplan['name']}): "
            f"{len(floorplan.get('rooms', []))} room(s), "
            f"{len(floorplan.get('wallSegments', []))} walls, "
            f"{len(floorplan.get('obstacles', []))} obstacles",
            flush=True,
        )
        return reply

    def _render_headers(self):
        hdrs = {"Accept": "application/json"}
        if self.api_token:
            hdrs["Authorization"] = f"Bearer {self.api_token}"
        return hdrs

    def _local_post(self, path, payload):
        if not self.local_token:
            st = _http_json(f"{self.debugger_url}/api/state", timeout=2.0)
            self.local_token = st.get("token", "")
        headers = {
            "Content-Type": "application/json",
            "Origin": self.debugger_url,
            "X-Kenny-Token": self.local_token,
        }
        return _http_json(f"{self.debugger_url}{path}", method="POST", payload=payload, headers=headers, timeout=4.0)

    def _extract_pose(self, dbg_state):
        streams = dbg_state.get("streams") or {}
        for key in ("map_pose", "fused", "odom"):
            item = streams.get(key)
            if item and "x" in item and "y" in item:
                yaw_deg = float(item.get("yaw", 0.0))
                return {
                    "x": round(float(item["x"]), 3),
                    "y": round(float(item["y"]), 3),
                    "yaw": round(math.radians(yaw_deg), 3),
                }
        return {"x": 0.0, "y": 0.0, "yaw": 0.0}

    def _reset_local_map(self):
        slam_reset = False
        try:
            reply = self._local_post("/api/map/reset", {})
            slam_reset = bool((reply or {}).get("slam_reset", False))
        except Exception as exc:
            print(f"[render-sync] local debugger /api/map/reset warning: {exc}", flush=True)

        self.world_map.reset()
        for fname in (
            self.cache_json,
            self.cache_dir / "cached-live-map.png",
            self.cache_dir / "cached-live-map.yaml",
        ):
            try:
                if fname.exists():
                    fname.unlink()
            except OSError:
                pass

        self.viewport_bounds = None
        self.last_map_hash = None
        self.cells_since_push = 0
        self.live_map_pushed = False
        self.cached_map_pushed = False
        self.last_map_sync = 0.0
        self.last_map_push = 0.0

        now_iso = datetime.now(timezone.utc).isoformat()
        blank_fp = {
            "id": f"kenny-slam-reset-{int(time.time() * 1000)}",
            "name": "Kenny SLAM Map",
            "resolution": 0.05,
            "widthMeters": 10.0,
            "heightMeters": 10.0,
            "origin": [-5.0, -5.0, 0.0],
            "coordinateFrame": "ros",
            "imageDataUrl": None,
            "rooms": [],
            "walls": [],
            "wallSegments": [],
            "obstacles": [],
            "updatedAt": now_iso,
        }
        with self._lan_lock:
            self.last_uploaded_floorplan = blank_fp
            self._lan_state["activeGoal"] = None
            self._lan_state["plannedPath"] = []
            self._lan_state["walkingPeople"] = []
            self._lan_state["roaming"] = False
            self._lan_state["navStatus"] = "idle"
            self._lan_state["navDetail"] = "Map reset — rebuilding from live LiDAR"
            self._lan_state["progress"] = 0
        self._broadcast_lan_event("map", blank_fp)
        try:
            self._push_floorplan(blank_fp, label="reset blank SLAM map")
        except Exception as exc:
            print(f"[render-sync] remote blank map push skipped: {exc}", flush=True)
        return slam_reset

    def sync_map_from_yaml(self, yaml_path, pose=None):
        gray, meta = load_yaml_map(yaml_path)
        floorplan = vectorize_room_map(gray, meta, map_name=Path(yaml_path).name, robot_pose=pose)
        self._save_local_cache(floorplan)
        return self._push_floorplan(floorplan, label="saved room map")

    def _maybe_sync_map(self, dbg_state, pose, force=False):
        now = time.monotonic()
        if not force and now - self.last_map_sync < self.map_sync_interval:
            return
        streams = (dbg_state or {}).get("streams") or {}
        live_meta = streams.get("live_map")

        if live_meta and live_meta.get("width") and live_meta.get("height"):
            try:
                png_bytes = _http_bytes(f"{self.debugger_url}/api/live-map.png", timeout=3.0)
                digest = hashlib.sha1(png_bytes).hexdigest()
                if force or digest != self.last_map_hash:
                    gray = np.asarray(Image.open(io.BytesIO(png_bytes)).convert("L"), dtype=np.uint8)
                    new_free, new_occ = self.world_map.merge(gray, live_meta)
                    self.cells_since_push += new_free
                    self.last_map_hash = digest
                    self.last_map_sync = now

                    # Only re-vectorize & push to Render when genuinely new area is
                    # discovered (prevents random flickering while stationary or
                    # revisiting already-mapped space).
                    since_push = now - self.last_map_push
                    should_push = (
                        force
                        or not self.live_map_pushed
                        or self.cells_since_push >= 80  # >= ~0.20 m^2 new floor while travelling
                        or (self.cells_since_push >= 30 and since_push >= 8.0)
                    )
                    if should_push and self.world_map.grid is not None:
                        c_meta = self.world_map.meta()
                        floorplan = vectorize_room_map(
                            self.world_map.grid,
                            c_meta,
                            map_name="Kenny SLAM Map",
                            map_id="kenny-slam-live",
                            robot_pose=pose,
                            prev_bounds=self.viewport_bounds,
                        )
                        ox0, oy0 = floorplan["origin"][0], floorplan["origin"][1]
                        self.viewport_bounds = (
                            ox0,
                            ox0 + floorplan["widthMeters"],
                            oy0,
                            oy0 + floorplan["heightMeters"],
                        )
                        self.world_map.save()
                        self._save_local_cache(floorplan, png_bytes=png_bytes, live_meta=c_meta)
                        self._push_floorplan(
                            floorplan,
                            label=f"incremental SLAM map (+{self.cells_since_push} new cells)",
                        )
                        self.cells_since_push = 0
                        self.last_map_push = now
                        self.live_map_pushed = True
                    return
                self.last_map_sync = now
                return
            except Exception as exc:
                print(f"[render-sync] live map fetch/sync skipped: {exc}", flush=True)

        # Fallback: stream locally cached / latest saved room map to Render
        if force or not self.cached_map_pushed:
            cached = self._load_or_build_cached_floorplan(pose=pose)
            if cached is not None:
                try:
                    self._push_floorplan(cached, label="cached room map")
                    self.last_map_sync = now
                    self.last_map_push = now
                except Exception as exc:
                    print(f"[render-sync] cached map push failed: {exc}", flush=True)

    def _probe_hardware_health(self, dbg=None, force=False):
        now = time.monotonic()
        if not force and (now - self.last_hw_probe_at) < 6.0:
            return dict(self.cached_hw_health)

        missing = []
        health = {}

        if pi5_find_components is not None:
            try:
                lidar, left, right, disc_missing = pi5_find_components.discover()
                health["LiDAR"] = bool(lidar)
                health["Left ESP32"] = bool(left)
                health["Right ESP32"] = bool(right)
                for item in disc_missing:
                    if item not in missing:
                        missing.append(item)
            except Exception as exc:
                health["Serial"] = f"error: {exc}"
                missing.append("Serial")

        imu_present = Path("/dev/i2c-1").exists()
        health["IMU"] = imu_present
        if not imu_present:
            missing.append("IMU")

        if isinstance(dbg, dict):
            err_lower = str(dbg.get("error") or "").lower()
            if "no lidar" in err_lower or "lidar" in err_lower and "missing" in err_lower:
                health["LiDAR"] = False
                if "LiDAR" not in missing:
                    missing.append("LiDAR")

        fault = None
        if missing:
            codes = [hardware_three_letter_hint(m) for m in missing]
            fault = f"Missing {', '.join(codes)} ({', '.join(missing)})"
        elif self.last_recovery and self.last_recovery.get("status") != "fixed":
            self.last_recovery = {
                "status": "fixed",
                "target": [],
                "codes": [],
                "message": "All sensors & controllers online",
                "updatedAt": datetime.now(timezone.utc).isoformat(),
            }

        result = {
            "missingSensors": missing,
            "sensorHealth": health,
            "hardwareFault": fault,
        }
        self.cached_hw_health = result
        self.last_hw_probe_at = now
        return dict(result)

    def _trigger_agy_autofix(self, missing_items, missing_codes):
        missing_label = ", ".join(missing_items) if missing_items else "Hardware"
        codes_label = ", ".join(missing_codes) if missing_codes else "HWD"
        sig = "|".join(sorted(missing_codes or missing_items))
        now = time.monotonic()
        if sig == self.last_autofix_sig and (now - self.last_autofix_at) < 60.0:
            return True, f"Auto-fix already running for missing {codes_label}"

        repo_root = str(Path(__file__).resolve().parent.parent)
        prompt = (
            f"Fix missing {missing_label} ({codes_label}) on Kenny Pi 5. "
            f"Automated component discovery via scripts/pi5_find_components.py ran and "
            f"the following hardware is still missing: {missing_label}. "
            f"Check USB/serial ports (/dev/serial/by-path, lsusb, dmesg), I2C (/dev/i2c-1), "
            f"and logs in {repo_root}/artifacts/pi5/web-drive-logs/, "
            f"diagnose why {missing_label} is missing, and fix it so Kenny comes back online."
        )

        # 1. If running inside an active Antigravity language-server session, create a conversation directly.
        ls_addr = os.environ.get("ANTIGRAVITY_LS_ADDRESS", "").strip()
        csrf = os.environ.get("ANTIGRAVITY_CSRF_TOKEN", "").strip()
        if ls_addr and csrf:
            try:
                body = {
                    "title": f"Auto-fix missing {codes_label}",
                    "prompt": [{"text": prompt}],
                }
                project_id = os.environ.get("ANTIGRAVITY_PROJECT_ID", "").strip()
                if project_id:
                    body["projectId"] = project_id
                _http_json(
                    f"http://{ls_addr}/product.v1.ConversationService/CreateConversation",
                    method="POST",
                    payload=body,
                    headers={
                        "Connect-Protocol-Version": "1",
                        "x-antigravity-csrf-token": csrf,
                    },
                    timeout=6.0,
                )
                self.last_autofix_sig = sig
                self.last_autofix_at = now
                print(f"[render-sync] Opened Antigravity conversation to fix missing {missing_label}", flush=True)
                return True, f"Opened Antigravity prompt to fix missing {codes_label}"
            except Exception as exc:
                print(f"[render-sync] ConversationService call failed, falling back to agy CLI: {exc}", flush=True)

        # 2. Launch `agy` CLI detached in auto mode to open a new session and execute the fix prompt.
        agy_bin = (
            os.environ.get("KENNY_AGY_BIN", "").strip()
            or shutil.which("agy")
            or "/home/kenny/.local/bin/agy"
        )
        if not Path(agy_bin).is_file():
            return False, f"agy CLI not found at {agy_bin} to auto-fix missing {codes_label}"

        log_dir = Path(repo_root) / "artifacts" / "pi5" / "web-drive-logs"
        log_dir.mkdir(parents=True, exist_ok=True)
        log_path = log_dir / "agy_autofix.log"
        cmd_args = [
            agy_bin,
            "--mode",
            "auto",
            "--dangerously-skip-permissions",
            "-p",
            prompt,
        ]
        try:
            log_file = open(log_path, "ab")
            log_file.write(
                f"\n=== [{datetime.now(timezone.utc).isoformat()}] Auto-fix missing {missing_label} ({codes_label}) ===\n".encode("utf-8")
            )
            log_file.flush()
            subprocess.Popen(
                cmd_args,
                cwd="/home/kenny",
                stdin=subprocess.DEVNULL,
                stdout=log_file,
                stderr=subprocess.STDOUT,
                start_new_session=True,
                close_fds=True,
            )
            log_file.close()
            self.last_autofix_sig = sig
            self.last_autofix_at = now
            print(f"[render-sync] Launched agy auto-fix for missing {missing_label} (log: {log_path})", flush=True)
            return True, f"Still missing {codes_label} — opened Antigravity prompt to fix"
        except Exception as exc:
            return False, f"Failed to launch agy auto-fix for {codes_label}: {exc}"

    def _execute_command(self, cmd):
        cmd_id = cmd.get("id")
        if not cmd_id or cmd_id in self.handled_commands:
            return
        self.handled_commands.add(cmd_id)
        if len(self.handled_commands) > 100:
            self.handled_commands = set(list(self.handled_commands)[-50:])

        ok, msg, recovery_status = self._run_direct_command(cmd)
        ack_payload = {"ok": ok, "message": msg}
        if recovery_status:
            ack_payload["recoveryStatus"] = recovery_status
        try:
            _http_json(
                f"{self.render_api}/robot/commands/{cmd_id}/ack",
                method="POST",
                payload=ack_payload,
                headers=self._render_headers(),
                timeout=8.0,
            )
        except Exception as exc:
            print(f"[render-sync] Failed to ack command {cmd_id}: {exc}", flush=True)

    def step_once(self):
        dbg = None
        try:
            dbg = _http_json(f"{self.debugger_url}/api/state", timeout=2.5)
            self.local_token = dbg.get("token", self.local_token)
            pose = self._extract_pose(dbg)
            self.last_pose = pose
        except (URLError, HTTPError, OSError, TimeoutError, ValueError):
            pose = self.last_pose

        self._maybe_sync_map(dbg, pose)
        hw_health = self._probe_hardware_health(dbg=dbg)

        if dbg is None:
            # Local debugger / hardware stack still starting or recovering:
            # keep cached map streamed and report standby status to LAN + Render.
            payload = {
                "robotName": self.robot_name,
                "armed": False,
                "navigating": False,
                "navState": "WAITING_HARDWARE",
                "navDetail": hw_health.get("hardwareFault") or "Searching for robot components (LiDAR / wheels)...",
                "missingSensors": hw_health.get("missingSensors", []),
                "sensorHealth": hw_health.get("sensorHealth", {}),
                "hardwareFault": hw_health.get("hardwareFault"),
                "walkingPeople": [],
                "lanUrls": self.get_lan_urls(),
                "status": "idle",
                "pose": pose,
                "plannedPath": [],
                "remainingMeters": 0.0,
                "progress": 0.0,
            }
            if self.last_recovery is not None:
                payload["hardwareRecovery"] = self.last_recovery
            self._update_lan_state_from_payload(payload)
            try:
                reply = _http_json(
                    f"{self.render_api}/robot/state",
                    method="POST",
                    payload=payload,
                    headers=self._render_headers(),
                    timeout=6.0,
                )
                if reply.get("needsMap"):
                    self._maybe_sync_map(None, pose, force=True)
                for cmd in reply.get("commands") or []:
                    self._execute_command(cmd)
                return reply
            except (URLError, HTTPError, OSError, TimeoutError, ValueError) as exc:
                now_m = time.monotonic()
                if (now_m - self._last_cloud_err_at) > 15.0:
                    print(f"[render-sync] Cloud unreachable (LAN still active): {exc}", flush=True)
                    self._last_cloud_err_at = now_m
                return {"ok": False, "lanOnly": True}

        navigating = bool(dbg.get("navigating"))
        nav_info = dbg.get("nav_info") or {}
        err_text = str(dbg.get("error") or "")
        dist_m = float(nav_info.get("dist_m", 0.0))

        if navigating and not self.prev_navigating:
            self.initial_goal_dist = max(dist_m, 0.1)

        if navigating:
            status = "navigating"
            progress = max(0.0, min(0.99, 1.0 - dist_m / max(self.initial_goal_dist, 0.1)))
        elif self.prev_navigating and ("reached" in err_text.lower() or "returned to base" in err_text.lower()):
            status = "reached"
            progress = 1.0
            dist_m = 0.0
        elif self.prev_navigating and ("stopped" in err_text.lower() or "disarm" in err_text.lower() or "timed out" in err_text.lower()):
            status = "canceled"
            progress = 0.0
        else:
            status = "idle"
            progress = 0.0
        self.prev_navigating = navigating

        raw_path = dbg.get("nav_path") or []
        planned_path = [{"x": round(float(pt[0]), 3), "y": round(float(pt[1]), 3)} for pt in raw_path if len(pt) >= 2]
        if navigating and planned_path:
            planned_path = [{"x": pose["x"], "y": pose["y"]}] + planned_path

        dbg_goal = dbg.get("goal") or {}
        roam_goal = None
        if isinstance(dbg_goal, dict) and dbg_goal.get("source") == "roam" and "x" in dbg_goal and "y" in dbg_goal:
            roam_goal = {
                "x": round(float(dbg_goal["x"]), 3),
                "y": round(float(dbg_goal["y"]), 3),
                "yaw": round(math.radians(float(dbg_goal.get("yaw", 0.0))), 3),
            }

        walking_people = dbg.get("walking_people") or []
        payload = {
            "robotName": self.robot_name,
            "armed": bool(dbg.get("armed")),
            "navigating": navigating,
            "roaming": bool(dbg.get("roaming")),
            "roamPausedForRequest": bool(dbg.get("roam_paused_for_request")),
            "roamGoal": roam_goal,
            "navState": str(dbg.get("nav_state") or "IDLE"),
            "navDetail": err_text,
            "missingSensors": hw_health.get("missingSensors", []),
            "sensorHealth": hw_health.get("sensorHealth", {}),
            "hardwareFault": hw_health.get("hardwareFault"),
            "walkingPeople": walking_people,
            "lanUrls": self.get_lan_urls(),
            "status": status,
            "pose": pose,
            "plannedPath": planned_path,
            "remainingMeters": round(dist_m, 2),
            "progress": round(progress, 3),
        }
        if self.last_recovery is not None:
            payload["hardwareRecovery"] = self.last_recovery

        self._update_lan_state_from_payload(payload)

        try:
            reply = _http_json(
                f"{self.render_api}/robot/state",
                method="POST",
                payload=payload,
                headers=self._render_headers(),
                timeout=6.0,
            )
            if reply.get("needsMap"):
                self._maybe_sync_map(dbg, pose, force=True)
            for cmd in reply.get("commands") or []:
                self._execute_command(cmd)
            return reply
        except (URLError, HTTPError, OSError, TimeoutError, ValueError) as exc:
            now_m = time.monotonic()
            if (now_m - self._last_cloud_err_at) > 15.0:
                print(f"[render-sync] Cloud unreachable (LAN still active): {exc}", flush=True)
                self._last_cloud_err_at = now_m
            return {"ok": False, "lanOnly": True}

    def run_forever(self):
        self.start_lan_server()
        print(
            f"[render-sync] Bridging local {self.debugger_url} <-> Render {self.render_api} (LAN port {self.lan_port})",
            flush=True,
        )
        while True:
            t0 = time.monotonic()
            try:
                self.step_once()
            except (URLError, HTTPError, OSError, TimeoutError, ValueError) as exc:
                print(f"[render-sync] sync tick waiting: {exc}", flush=True)
                time.sleep(1.5)
                continue
            elapsed = time.monotonic() - t0
            sleep_s = self.poll_period - elapsed
            if sleep_s > 0:
                time.sleep(sleep_s)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--render-url",
        default=os.environ.get("KENNY_RENDER_URL", "https://kenny-new-api.onrender.com"),
        help="Render API base URL (default https://kenny-new-api.onrender.com or KENNY_RENDER_URL env)",
    )
    parser.add_argument(
        "--token",
        default=os.environ.get("KENNY_API_TOKEN", ""),
        help="Optional Bearer token matching KENNY_API_TOKEN on Render",
    )
    parser.add_argument(
        "--debugger-url",
        default=os.environ.get("KENNY_DEBUGGER_URL", "http://127.0.0.1:8765"),
        help="Local pi5_web_debugger.py URL (default http://127.0.0.1:8765)",
    )
    parser.add_argument(
        "--map-yaml",
        default=None,
        help="Optional saved ROS map .yaml to sync immediately or as fallback before live SLAM",
    )
    parser.add_argument(
        "--once",
        action="store_true",
        help="Sync --map-yaml once (or one telemetry tick) and exit",
    )
    parser.add_argument("--poll-hz", type=float, default=4.0)
    parser.add_argument("--map-interval", type=float, default=3.0)
    parser.add_argument(
        "--lan-port",
        type=int,
        default=int(os.environ.get("KENNY_LAN_PORT", "3001")),
        help="Local LAN API port for direct Wi-Fi/hotspot control without internet (0 to disable, default 3001)",
    )
    args = parser.parse_args()

    if not args.render_url:
        parser.error("Provide --render-url or set KENNY_RENDER_URL")

    bridge = KennyRenderBridge(
        args.render_url,
        debugger_url=args.debugger_url,
        api_token=args.token,
        fallback_map_yaml=args.map_yaml,
        poll_hz=args.poll_hz,
        map_sync_interval=args.map_interval,
        lan_port=args.lan_port,
    )

    if args.once:
        if args.map_yaml:
            bridge.sync_map_from_yaml(args.map_yaml)
        else:
            bridge.step_once()
        return

    bridge.run_forever()


if __name__ == "__main__":
    main()
