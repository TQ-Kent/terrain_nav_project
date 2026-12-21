#!/usr/bin/env python3
"""Run the four Nav2 global planners on shared deterministic start/goal pairs."""

import argparse
import csv
import math
import pickle
import random
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator

PLANNERS = ["Navfn", "ThetaStar", "Smac2d", "SmacHybrid"]


def pose(x, y, yaw, stamp):
    msg = PoseStamped()
    msg.header.frame_id = "map"
    msg.header.stamp = stamp
    msg.pose.position.x = float(x)
    msg.pose.position.y = float(y)
    msg.pose.orientation.z = math.sin(yaw / 2.0)
    msg.pose.orientation.w = math.cos(yaw / 2.0)
    return msg


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", type=Path, required=True, help="map YAML file")
    parser.add_argument("--output", type=Path, required=True, help="output folder for ROS pickle files")
    parser.add_argument("--pairs", type=int, default=100)
    parser.add_argument("--seed", type=int, default=33)
    parser.add_argument("--max-attempts", type=int, default=20000)
    args = parser.parse_args()
    if args.pairs < 1:
        parser.error("--pairs must be at least 1")
    args.output.mkdir(parents=True, exist_ok=True)
    rng = random.Random(args.seed)

    rclpy.init()
    navigator = BasicNavigator()
    try:
        navigator.changeMap(str(args.map.resolve()))
        time.sleep(2.0)
        costmap_msg = navigator.getGlobalCostmap()
        if costmap_msg is None:
            raise RuntimeError("No global costmap received from planner_server")
        width = int(costmap_msg.metadata.size_x)
        height = int(costmap_msg.metadata.size_y)
        resolution = float(costmap_msg.metadata.resolution)
        origin_x = float(costmap_msg.metadata.origin.position.x)
        origin_y = float(costmap_msg.metadata.origin.position.y)
        grid = np.asarray(costmap_msg.data, dtype=np.uint8).reshape((height, width))
        margin = 100
        cells = np.argwhere(grid[margin:height - margin, margin:width - margin] < 210)
        if not len(cells):
            raise RuntimeError("No free cells available inside the 100-cell map margin")

        results = []
        attempts_log = []
        attempts = 0
        while len(results) < args.pairs and attempts < args.max_attempts:
            attempts += 1
            start_rc = cells[rng.randrange(len(cells))]
            goal_rc = cells[rng.randrange(len(cells))]
            start_y, start_x = (int(start_rc[0]) + margin, int(start_rc[1]) + margin)
            goal_y, goal_x = (int(goal_rc[0]) + margin, int(goal_rc[1]) + margin)
            sx, sy = origin_x + start_x * resolution, origin_y + start_y * resolution
            gx, gy = origin_x + goal_x * resolution, origin_y + goal_y * resolution
            if math.dist((sx, sy), (gx, gy)) <= 3.0:
                continue

            stamp = navigator.get_clock().now().to_msg()
            start_yaw = rng.random() * 2.0 * math.pi
            goal_yaw = rng.random() * 2.0 * math.pi
            start = pose(sx, sy, start_yaw, stamp)
            goal = pose(gx, gy, goal_yaw, stamp)
            group = []
            failed_planner = ""
            error_code = ""
            attempt_started = time.perf_counter()
            for planner in PLANNERS:
                result = navigator._getPathImpl(start, goal, planner, use_start=True)
                if result is None or result.error_code != 0 or not result.path.poses:
                    group = []
                    failed_planner = planner
                    error_code = "no_result" if result is None else str(result.error_code)
                    print(f"Attempt {attempts}: {planner} failed; discarding pair", flush=True)
                    break
                group.append(result)
            accepted_index = ""
            if len(group) == len(PLANNERS):
                results.append(group)
                accepted_index = len(results)
                print(f"Accepted {len(results)}/{args.pairs} after {attempts} attempts", flush=True)
            attempts_log.append({
                "attempt": attempts,
                "accepted_pair": accepted_index,
                "start_x_m": f"{sx:.6f}",
                "start_y_m": f"{sy:.6f}",
                "start_yaw_rad": f"{start_yaw:.6f}",
                "goal_x_m": f"{gx:.6f}",
                "goal_y_m": f"{gy:.6f}",
                "goal_yaw_rad": f"{goal_yaw:.6f}",
                "failed_planner": failed_planner,
                "error_code": error_code,
                "attempt_wall_time_s": f"{time.perf_counter() - attempt_started:.6f}",
            })

        if len(results) != args.pairs:
            raise RuntimeError(f"Only {len(results)} shared successful pairs after {attempts} attempts")
        for filename, value in (("results.pickle", results),
                                ("costmap.pickle", costmap_msg),
                                ("planners.pickle", PLANNERS)):
            with (args.output / filename).open("wb") as stream:
                pickle.dump(value, stream, pickle.HIGHEST_PROTOCOL)
        with (args.output / "attempts.csv").open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(attempts_log[0]))
            writer.writeheader()
            writer.writerows(attempts_log)
        print(f"Saved {args.pairs} pairs for {', '.join(PLANNERS)} to {args.output}")
    finally:
        navigator.destroyNode()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
