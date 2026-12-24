"""Independent check of a planned path (replication code, does not use the planner's functions)."""
import csv
import math

import cv2
import numpy as np

FOOTPRINTS = {
    1: [(-1, 0), (-2, -1), (2, -1), (2, 1), (-2, 1)],
    2: [(0, 0), (1, -1), (2, -1), (2, 1), (-2, 1), (-2, -1), (-1, -1)],
    3: [(0, 0), (0.5, 1), (-2, 1), (-2, -1), (2, -1), (2, 1)],
}
BASE, START, GOAL, MAX_TETHER = (80.5, 44.5), (88.5, 9.5), (41.5, 71.5), 80.0


def load_obstacles(map_file):
    """Boolean grid [x, y], y upwards, True for an obstacle; the border is an obstacle, as in the planner."""
    image = cv2.imread(str(map_file), cv2.IMREAD_GRAYSCALE)
    grid = (image[::-1] == 0).T.copy()
    grid[0, :] = grid[-1, :] = grid[:, 0] = grid[:, -1] = True
    return grid


def sample(a, b, step):
    n = max(1, int(math.dist(a, b) / step))
    t = np.linspace(0, 1, n + 1)[:, None]
    return np.array(a) * (1 - t) + np.array(b) * t


def outline(case):
    """Corners and edges of the 4 x 2 body, every 0.1 grid."""
    body = [(-2, -1), (2, -1), (2, 1), (-2, 1), (-2, -1)] if case != 1 else FOOTPRINTS[1] + FOOTPRINTS[1][:1]
    return np.vstack([sample(p, q, 0.1) for p, q in zip(body, body[1:])])


def inside(points, grid, margin):
    """Number of points deeper than `margin` inside an obstacle cell region."""
    hit = np.ones(len(points), bool)
    for dx in (-margin, margin):
        for dy in (-margin, margin):
            c = np.floor(points + [dx, dy]).astype(int)
            ok = (c >= 0).all(1) & (c < grid.shape).all(1)
            v = np.ones(len(points), bool)
            v[ok] = grid[c[ok, 0], c[ok, 1]]
            hit &= v
    return int(hit.sum())


def read_path(path_file):
    """States written by bench.cpp: (x, y, theta, tether contact points, waypoints of the motion to this state)."""
    with open(path_file, newline="") as f:
        return [(float(r[0]), float(r[1]), float(r[2]), np.array(r[6].split(), float).reshape(-1, 2),
                 np.array(r[7].split(), float).reshape(-1, 3)) for r in csv.reader(f)]


def check_states(states, foot, body, map_file, base, start, goal):
    grid = load_obstacles(map_file)
    body_grid = grid.copy()
    bx, by = int(base[0]), int(base[1])
    body_grid[bx - 1:bx + 2, by - 1:by + 2] = True  # the base is an obstacle for the body, not for the tether
    phi_1 = math.atan2(foot[-1][1] - foot[0][1], foot[-1][0] - foot[0][0]) % (2 * math.pi)
    phi_2 = math.atan2(foot[1][1] - foot[0][1], foot[1][0] - foot[0][0]) % (2 * math.pi)
    res = dict(nodes_path=len(states), waypoints=0, body_hits=0, body_deep=0, tether_hits=0, phi_bad=0,
               longest=0.0, ends_ok=False, contacts=0)
    if not states:
        return res, False
    for x, y, theta, contacts, poses in states:
        for px, py, pt in np.vstack([poses, [x, y, theta]]):
            c, s = math.cos(pt), math.sin(pt)
            pts = body @ np.array([[c, s], [-s, c]]) + [px, py]
            res["waypoints"] += 1
            res["body_hits"] += inside(pts, body_grid, 0.0) > 0
            res["body_deep"] += inside(pts, body_grid, 0.25) > 0
        c, s = math.cos(theta), math.sin(theta)
        anchor = (x + c * foot[0][0] - s * foot[0][1], y + s * foot[0][0] + c * foot[0][1])
        tether = [tuple(v) for v in contacts] + [anchor]
        res["contacts"] = max(res["contacts"], len(tether) - 2)
        res["longest"] = max(res["longest"], sum(math.dist(p, q) for p, q in zip(tether, tether[1:])))
        res["tether_hits"] += any(inside(sample(p, q, 0.05), grid, 0.05) for p, q in zip(tether, tether[1:]))
        phi = (math.atan2(tether[-2][1] - anchor[1], tether[-2][0] - anchor[0]) - theta) % (2 * math.pi)
        res["phi_bad"] += not phi_1 <= phi <= phi_2
    res["ends_ok"] = math.dist(states[0][:2], start) < 1e-6 and math.dist(states[-1][:2], goal) < 2.0
    valid = (res["ends_ok"] and res["body_hits"] == 0 and res["tether_hits"] == 0 and res["phi_bad"] == 0
             and res["longest"] < MAX_TETHER)
    return res, valid


def check(path_file, case, map_file):
    return check_states(read_path(path_file), FOOTPRINTS[case], outline(case), map_file, BASE, START, GOAL)
