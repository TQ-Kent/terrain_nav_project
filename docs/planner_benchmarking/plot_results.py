#!/usr/bin/env python3
"""Create per-planner path overlays and a CSV from Nav2 planner benchmark pickles."""

import argparse
import csv
import gzip
import math
import pickle
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def path_length(path):
    points = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def load_pickle(folder, name):
    compressed = folder / f"{name}.gz"
    plain = folder / name
    path = compressed if compressed.exists() else plain
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rb") as stream:
        return pickle.load(stream)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True, help="folder with results.pickle, costmap.pickle, planners.pickle")
    parser.add_argument("--output", type=Path, required=True, help="folder for CSV and PNG files")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)

    results = load_pickle(args.input, "results.pickle")
    costmap = load_pickle(args.input, "costmap.pickle")
    planners = load_pickle(args.input, "planners.pickle")

    width = int(costmap.metadata.size_x)
    height = int(costmap.metadata.size_y)
    resolution = float(costmap.metadata.resolution)
    origin_x = float(costmap.metadata.origin.position.x)
    origin_y = float(costmap.metadata.origin.position.y)
    grid = np.asarray(costmap.data, dtype=np.uint8).reshape((height, width))
    display_grid = np.ma.masked_where(grid >= 253, grid)

    rows = []
    for planner_index, planner in enumerate(planners):
        lengths, times, mean_costs, max_costs = [], [], [], []
        paths = []
        for group in results:
            if planner_index >= len(group):
                continue
            result = group[planner_index]
            path = result.path
            if not path.poses:
                continue
            paths.append(path)
            lengths.append(path_length(path))
            times.append(float(result.planning_time.sec) + float(result.planning_time.nanosec) / 1e9)
            path_costs = []
            for pose in path.poses:
                col = int((pose.pose.position.x - origin_x) / resolution)
                row = int((pose.pose.position.y - origin_y) / resolution)
                if 0 <= row < height and 0 <= col < width:
                    path_costs.append(int(grid[row, col]))
            if path_costs:
                mean_costs.append(float(np.mean(path_costs)))
                max_costs.append(max(path_costs))

        rows.append({
            "planner": planner,
            "successful_paths": len(paths),
            "mean_path_length_m": float(np.mean(lengths)) if lengths else float("nan"),
            "mean_planning_time_s": float(np.mean(times)) if times else float("nan"),
            "mean_costmap_cost": float(np.mean(mean_costs)) if mean_costs else float("nan"),
            "mean_max_path_cost": float(np.mean(max_costs)) if max_costs else float("nan"),
        })

        fig, ax = plt.subplots(figsize=(9, 9), constrained_layout=True)
        ax.imshow(display_grid, origin="lower", cmap="gray_r", vmin=0, vmax=252,
                  extent=(origin_x, origin_x + width * resolution,
                          origin_y, origin_y + height * resolution),
                  interpolation="nearest")
        for path in paths:
            xs = [p.pose.position.x for p in path.poses]
            ys = [p.pose.position.y for p in path.poses]
            ax.plot(xs, ys, linewidth=0.7, alpha=0.55)
        ax.set_title(f"{planner}: {len(paths)} successful paths")
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        ax.set_aspect("equal", adjustable="box")
        fig.savefig(args.output / f"{planner}.png", dpi=180)
        plt.close(fig)

    with (args.output / "summary.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(f"Saved {len(rows)} planner plots and {args.output / 'summary.csv'}")


if __name__ == "__main__":
    main()
