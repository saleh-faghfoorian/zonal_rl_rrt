#!/usr/bin/env python3
import argparse
import numpy as np
import random
from pathlib import Path

ARENA_MIN = 0.0
ARENA_MAX = 200.0

def sample_circle_points(n, center=(100.0, 100.0), radius=50.0, rng=None):
    if rng is None:
        rng = np.random
    angles = rng.rand(n) * 2.0 * np.pi
    radii = np.sqrt(rng.rand(n)) * radius  # sqrt for uniform area density
    x = radii * np.cos(angles) + center[0]
    y = radii * np.sin(angles) + center[1]
    return np.column_stack((x, y))

def clip_to_arena(p, lo=ARENA_MIN, hi=ARENA_MAX):
    return np.array([np.clip(p[0], lo, hi), np.clip(p[1], lo, hi)], dtype=float)

def too_close(pt, points, min_dist):
    if points.size == 0:
        return False
    diff = points - pt
    d2 = np.sum(diff * diff, axis=1)
    return np.any(d2 < (min_dist ** 2))

def jitter_point(pt, rng, step=5.0):
    angle = rng.rand() * 2.0 * np.pi
    r = rng.rand() * step
    return np.array([pt[0] + r * np.cos(angle), pt[1] + r * np.sin(angle)], dtype=float)

def ensure_clear(pt, obstacles, min_clearance, rng, max_tries=200):
    cand = np.array(pt, dtype=float)
    for _ in range(max_tries):
        if not too_close(cand, obstacles, min_clearance):
            return clip_to_arena(cand)
        cand = jitter_point(cand, rng)
    return clip_to_arena(cand)

def main():
    ap = argparse.ArgumentParser(description="Generate map, start, and goal .npy files.")
    ap.add_argument("--outdir", default="data", help="Directory to write outputs (default: data)")
    ap.add_argument("--num-points", type=int, default=500, help="Number of obstacle points (default: 500)")
    ap.add_argument("--radius", type=float, default=50.0, help="Obstacle cluster radius (default: 50)")
    ap.add_argument("--center-x", type=float, default=100.0)
    ap.add_argument("--center-y", type=float, default=100.0)
    ap.add_argument("--seed", type=int, default=20, help="Random seed (default: 20)")
    ap.add_argument("--start-x", type=float, default=25.0)
    ap.add_argument("--start-y", type=float, default=25.0)
    ap.add_argument("--goal-x", type=float, default=190.0)
    ap.add_argument("--goal-y", type=float, default=190.0)
    ap.add_argument("--min-clearance", type=float, default=10.0,
                    help="Min distance start/goal from nearest obstacle (default: 10)")
    args = ap.parse_args()

    # Seeds for reproducibility
    np.random.seed(args.seed)
    random.seed(args.seed)

    outdir = Path(args.outdir)
    outdir.mkdir(parents=True, exist_ok=True)

    # 1) Generate obstacle points
    data = sample_circle_points(
        args.num_points,
        center=(args.center_x, args.center_y),
        radius=args.radius,
        rng=np.random
    ).astype(float)

    # 2) Start & goal (ensure not too close to obstacles)
    start = np.array([args.start_x, args.start_y], dtype=float)
    goal  = np.array([args.goal_x, args.goal_y], dtype=float)

    start = ensure_clear(start, data, args.min_clearance, np.random)
    goal  = ensure_clear(goal,  data, args.min_clearance, np.random)

    # 3) Clip to arena bounds (0..200)
    start = clip_to_arena(start)
    goal  = clip_to_arena(goal)

    # 4) Save
    map_path   = outdir / "map.npy"
    start_path = outdir / "start.npy"
    goal_path  = outdir / "goal.npy"

    np.save(map_path, data)         # shape: (N, 2)
    np.save(start_path, start)      # shape: (2,)
    np.save(goal_path, goal)        # shape: (2,)

    print(f"Saved map to   : {map_path}")
    print(f"Saved start to : {start_path} (val={start.tolist()})")
    print(f"Saved goal to  : {goal_path} (val={goal.tolist()})")

if __name__ == "__main__":
    main()
