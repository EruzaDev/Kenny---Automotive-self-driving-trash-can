"""Plan one-room sweep waypoints in connected, known-free map space; no motor I/O.

Each sweep endpoint is intended as a Nav2 goal. Nav2 must plan the connectors:
the robot must never drive a straight line between arbitrary sweep segments.
"""
import argparse
from collections import deque
import json
import math
from pathlib import Path

import numpy as np

if __package__:
    from .pi5_map_plan_check import load_map
else:
    from pi5_map_plan_check import load_map


def connected_free(grid, start, clearance):
    """The 4-connected region reachable from a checked start cell."""
    grid.endpoint(start, "start")
    col = math.floor((start[0] - grid.ox) / grid.res)
    row = grid.height - 1 - math.floor((start[1] - grid.oy) / grid.res)
    safe = (grid.distance - math.sqrt(2) * grid.res) >= clearance
    if not safe[row, col]:
        raise ValueError("start cell is not known free with the requested clearance")
    region = np.zeros_like(safe, dtype=bool)
    region[row, col] = True
    queue = deque([(row, col)])
    while queue:
        r, c = queue.popleft()
        for nr, nc in ((r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)):
            if 0 <= nr < grid.height and 0 <= nc < grid.width and safe[nr, nc] and not region[nr, nc]:
                region[nr, nc] = True
                queue.append((nr, nc))
    return region


def plan(grid, start, *, clearance, lane_spacing):
    if not math.isfinite(lane_spacing) or lane_spacing <= 0 or lane_spacing > 2 * clearance:
        raise ValueError("lane spacing must be positive and no greater than twice the clearance")
    region = connected_free(grid, start, clearance)
    stride = max(1, round(lane_spacing / grid.res))
    start_row = grid.height - 1 - math.floor((start[1] - grid.oy) / grid.res)
    # Sweep the reachable known-free patch, starting at the closer edge.
    rows = np.flatnonzero(region.any(axis=1)).tolist()
    if not rows:
        raise ValueError("no reachable known-free cells")
    anchor = rows[0] + (start_row - rows[0]) % stride
    scan_rows = list(range(anchor, rows[-1] + 1, stride))
    scan_rows.sort(reverse=abs(rows[-1] - start_row) < abs(rows[0] - start_row))
    waypoints = []
    forward = True
    for row in scan_rows:
        cols = np.flatnonzero(region[row]).tolist()
        segments = []
        for col in cols:
            if not segments or col > segments[-1][-1] + 1:
                segments.append([col])
            else:
                segments[-1].append(col)
        if not forward:
            segments.reverse()
        for segment in segments:
            if len(segment) < 2:
                continue
            endpoints = (segment[0], segment[-1]) if forward else (segment[-1], segment[0])
            for col in endpoints:
                point = (grid.ox + (col + .5) * grid.res,
                         grid.oy + (grid.height - row - .5) * grid.res)
                grid.endpoint(point, "sweep waypoint")
                waypoints.append(point)
            forward = not forward
    if not waypoints:
        raise ValueError("no sweep segments inside the connected known-free area")
    return waypoints, int(region.sum())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", type=Path)
    parser.add_argument("--start", type=float, nargs=2, required=True, metavar=("X", "Y"),
                        help="measured robot pose in map frame, not an offline example")
    parser.add_argument("--clearance", type=float, required=True,
                        help="measured robot radius plus safety margin, in meters")
    parser.add_argument("--lane-spacing", type=float, required=True, help="sweep spacing in meters")
    args = parser.parse_args()
    try:
        if not math.isfinite(args.clearance) or args.clearance <= 0:
            raise ValueError("clearance must be positive and finite")
        grid = load_map(args.map, args.clearance)
        points, cells = plan(grid, args.start, clearance=args.clearance, lane_spacing=args.lane_spacing)
        print(json.dumps({"map": str(args.map), "start": args.start, "clearance_m": args.clearance,
                          "reachable_known_free_cells": cells, "waypoints": points}, indent=2))
    except (ValueError, OSError, KeyError) as exc:
        parser.exit(1, f"Coverage planning: {exc}\n")


if __name__ == "__main__":
    main()
