#!/usr/bin/env python3
from __future__ import annotations

import csv
import math
import time
from dataclasses import dataclass
from typing import List, Tuple, Dict, Any

import numpy as np
import rclpy
from rclpy.node import Node

from std_msgs.msg import Header
from geometry_msgs.msg import Pose
from shape_msgs.msg import SolidPrimitive
from moveit_msgs.msg import CollisionObject

from moveit.planning import MoveItPy
from builtin_interfaces.msg import Duration as DurationMsg

# inside any node file under z_rrt/nodes/
# from zonal_rl_rrt.utils.x import some_helper
from zonal_rl_rrt.utils.path_helpers import share_file, default_out_file
from zonal_rl_rrt.utils.paths import default_data_file

from zonal_rl_rrt.utils.paths import load_paths

paths, params = load_paths("../config.yaml")

# inside any node file under z_rrt/nodes/
# from z_rrt.utils.x import some_helper
# from z_rrt.utils.path_helpers import share_file, default_out_file


@dataclass
class PlanMetrics:
    planner_id: str
    run_idx: int
    success: bool
    planning_time: float
    path_length: float
    num_points: int


class MotionPlannerNode(Node):
    """
    Benchmarks multiple MoveIt planners for a 2D 'point robot' with joints [x, y].
    Inputs (.npy):
      - data/map.npy   : (N,2) obstacle centers (circles)
      - data/start.npy : (2,)  [x, y]
      - data/goal.npy  : (2,)  [x, y]
    Outputs:
      - output/final_path.npy             : best overall path (by metric)
      - output/benchmark_results.csv      : metrics for all runs
      - output/final_path_<planner>.npy   : best per planner (optional)
    """

    def __init__(self):
        super().__init__("motion_planner_node")

        # --- Robot/group config ---
        self.declare_parameter("group_name", "point_bot")     # MoveIt group with 2 joints
        self.declare_parameter("joint_x_name", "x")
        self.declare_parameter("joint_y_name", "y")
        self.declare_parameter("base_frame", "world")

        # --- Planning/benchmark config ---
        self.declare_parameter("planners",
                               "RRTConnectkConfigDefault,PRMstarkConfigDefault,KPIECEkConfigDefault")
        self.declare_parameter("planning_time", 3.0)
        self.declare_parameter("planning_attempts", 1)
        self.declare_parameter("runs_per_planner", 5)
        self.declare_parameter("metric_key", "path_length")   # or "planning_time"
        self.declare_parameter("save_per_planner_paths", True)

        # --- I/O paths (match your generator script layout) ---
        self.declare_parameter('map', paths['map'])
        self.declare_parameter("start", paths['start'])
        self.declare_parameter("goal", paths['goal'])
        self.declare_parameter("path_file", "final_path.npy")
        self.declare_parameter("results_csv", "benchmark_results.csv")

        # --- Obstacles: circles in XY plane ---
        self.declare_parameter("obstacle_radius", 1.0)        # physical radius of each circle
        self.declare_parameter("obstacle_inflate", 0.0)       # extra safety margin
        self.declare_parameter("obstacle_z", 0.0)             # z placement for spheres

        # --- Read params ---
        self.group_name = self.get_parameter("group_name").value
        self.joint_names = [self.get_parameter("joint_x_name").value,
                            self.get_parameter("joint_y_name").value]
        self.base_frame = self.get_parameter("base_frame").value

        planners_raw = self.get_parameter("planners").value
        self.planner_ids = [p.strip() for p in str(planners_raw).split(",") if p.strip()]
        self.planning_time = float(self.get_parameter("planning_time").value)
        self.planning_attempts = int(self.get_parameter("planning_attempts").value)
        self.runs_per_planner = int(self.get_parameter("runs_per_planner").value)
        self.metric_key = str(self.get_parameter("metric_key").value).strip().lower()
        self.save_per_planner_paths = bool(self.get_parameter("save_per_planner_paths").value)

        self.obstacles_path = self.get_parameter("map").value
        self.start_path = self.get_parameter("start").value
        self.goal_path = self.get_parameter("goal").value
        self.out_path = self.get_parameter("path_file").value
        self.results_csv = self.get_parameter("results_csv").value

        self.obs_radius = float(self.get_parameter("obstacle_radius").value)
        self.obs_inflate = float(self.get_parameter("obstacle_inflate").value)
        self.obs_z = float(self.get_parameter("obstacle_z").value)

        # --- Load inputs (map: centers (N,2), start/goal: (2,)) ---
        obstacles = self._np_load_or_empty(self.obstacles_path, shape2=True)
        start = self._np_load_required(self.start_path, expected_len=2)
        goal = self._np_load_required(self.goal_path, expected_len=2)

        self.get_logger().info(
            f"Planners={self.planner_ids}\n"
            f"group={self.group_name}, joints={self.joint_names}, frame={self.base_frame}\n"
            f"start={start.tolist()}, goal={goal.tolist()}, obstacles={len(obstacles)} "
            f"(r={self.obs_radius}+{self.obs_inflate})"
        )

        # --- MoveIt setup ---
        self.moveit = MoveItPy(node_name="motion_planner_client")
        self.pc = self.moveit.get_planning_component(self.group_name)
        self.pc.set_planning_time(DurationMsg(sec=int(self.planning_time),
                                              nanosec=int((self.planning_time % 1.0) * 1e9)))
        try:
            self.pc.set_planning_attempts(self.planning_attempts)
        except Exception:
            pass

        # Planning scene publisher for obstacles
        self._co_pub = self.create_publisher(CollisionObject, "collision_object", 10)

        # --- Publish circular obstacles as spheres ---
        co_ids = self._add_spherical_obstacles(obstacles)

        # --- Benchmark loop ---
        best_overall = {"metric": math.inf, "planner_id": None, "path": None, "metrics": None}
        all_rows: List[PlanMetrics] = []

        for planner_id in self.planner_ids:
            best_for_planner = {"metric": math.inf, "path": None}
            for run in range(self.runs_per_planner):
                m, path_xy = self._plan_with(planner_id, start, goal)
                m.run_idx = run
                all_rows.append(m)

                metric_val = m.path_length if self.metric_key == "path_length" else m.planning_time
                if m.success and metric_val < best_for_planner["metric"]:
                    best_for_planner["metric"] = metric_val
                    best_for_planner["path"] = path_xy
                if m.success and metric_val < best_overall["metric"]:
                    best_overall.update(metric=metric_val, planner_id=planner_id, path=path_xy, metrics=m)

            if self.save_per_planner_paths and best_for_planner["path"] is not None:
                per_planner_path = f"{self._prefix_dir(self.out_path)}/final_path_{planner_id}.npy"
                np.save(per_planner_path, np.asarray(best_for_planner["path"], dtype=float))
                self.get_logger().info(f"Saved best path for {planner_id} → {per_planner_path}")

        # Remove obstacles (optional)
        self._remove_collision_objects(co_ids)

        # --- Save best results ---
        if best_overall["path"] is not None:
            np.save(self.out_path, np.asarray(best_overall["path"], dtype=float))
            self.get_logger().info(
                f"✅ Best overall: {best_overall['planner_id']} "
                f"({self.metric_key}={best_overall['metric']:.4f}) → {self.out_path}"
            )
        else:
            self.get_logger().warn("❌ No successful plan across all planners/runs.")

        self._write_csv(self.results_csv, all_rows)
        self.get_logger().info(f"📄 Wrote benchmark CSV → {self.results_csv}")

        # one-shot
        rclpy.shutdown()

    # ---------------- helpers ----------------

    def _np_load_or_empty(self, path: str, shape2: bool = False) -> np.ndarray:
        try:
            arr = np.load(path)
            arr = np.asarray(arr, dtype=float)
            if arr.size == 0:
                return np.empty((0, 2), dtype=float) if shape2 else np.array([])
            if shape2 and (arr.ndim != 2 or arr.shape[1] != 2):
                raise ValueError(f"{path} must have shape (N,2), got {arr.shape}")
            return arr
        except FileNotFoundError:
            self.get_logger().warn(f"{path} not found; assuming no obstacles.")
            return np.empty((0, 2), dtype=float) if shape2 else np.array([])

    def _np_load_required(self, path: str, expected_len: int) -> np.ndarray:
        arr = np.asarray(np.load(path), dtype=float).reshape(-1)
        if arr.size != expected_len:
            raise ValueError(f"{path} must be length {expected_len}, got {arr.size}")
        return arr

    def _prefix_dir(self, path: str) -> str:
        import os
        d = os.path.dirname(path)
        return d if d else "."

    def _add_spherical_obstacles(self, centers_xy: np.ndarray) -> List[str]:
        ids: List[str] = []
        radius = float(self.obs_radius + self.obs_inflate)
        for i, (ox, oy) in enumerate(centers_xy.tolist()):
            co = CollisionObject()
            co.header = Header(frame_id=self.base_frame)
            co.id = f"obs_{i}"

            prim = SolidPrimitive()
            prim.type = SolidPrimitive.SPHERE
            prim.dimensions = [radius]

            pose = Pose()
            pose.position.x = float(ox)
            pose.position.y = float(oy)
            pose.position.z = float(self.obs_z)
            pose.orientation.w = 1.0

            co.primitives = [prim]
            co.primitive_poses = [pose]
            co.operation = CollisionObject.ADD
            self._co_pub.publish(co)
            ids.append(co.id)
        time.sleep(0.1)  # allow PlanningScene to update
        return ids

    def _remove_collision_objects(self, ids: List[str]) -> None:
        for nm in ids:
            co = CollisionObject()
            co.id = nm
            co.operation = CollisionObject.REMOVE
            self._co_pub.publish(co)
        time.sleep(0.05)

    def _plan_with(self, planner_id: str, start_xy: np.ndarray, goal_xy: np.ndarray) -> Tuple[PlanMetrics, List[Tuple[float, float]]]:
        # Try setting planner id here (some versions only honor at request time)
        try:
            self.pc.set_planner_id(planner_id)
        except Exception:
            pass

        # Start state (best-effort)
        try:
            self.pc.set_start_state(joint_names=self.joint_names,
                                    joint_positions=[float(start_xy[0]), float(start_xy[1])])
        except Exception:
            pass

        # Goal
        self.pc.clear_goal()
        self.pc.set_goal_state(joint_names=self.joint_names,
                               joint_positions=[float(goal_xy[0]), float(goal_xy[1])])

        t0 = time.time()
        result = self.pc.plan()
        plan_time = time.time() - t0

        success = bool(result and result.trajectory and result.trajectory.joint_trajectory.points)
        num_points = 0
        path_xy: List[Tuple[float, float]] = []
        path_len = math.inf

        if success:
            jt = result.trajectory.joint_trajectory
            num_points = len(jt.points)
            name_to_idx = {n: i for i, n in enumerate(jt.joint_names)}
            ix = name_to_idx.get(self.joint_names[0], 0)
            iy = name_to_idx.get(self.joint_names[1], 1)
            for pt in jt.points:
                pos = pt.positions
                path_xy.append((float(pos[ix]), float(pos[iy])))
            path_len = self._polyline_length(path_xy)

        m = PlanMetrics(planner_id=planner_id, run_idx=-1, success=success,
                        planning_time=plan_time, path_length=path_len, num_points=num_points)
        return m, path_xy

    def _polyline_length(self, pts: List[Tuple[float, float]]) -> float:
        if len(pts) < 2:
            return math.inf
        total = 0.0
        px, py = pts[0]
        for (x, y) in pts[1:]:
            total += math.hypot(x - px, y - py)
            px, py = x, y
        return total

    def _write_csv(self, csv_path: str, rows: List[PlanMetrics]) -> None:
        # normalize run_idx per planner
        ctr: Dict[str, int] = {}
        for r in rows:
            ctr[r.planner_id] = ctr.get(r.planner_id, 0) + 1
            r.run_idx = ctr[r.planner_id] - 1
        with open(csv_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["planner_id", "run_idx", "success", "planning_time_s", "path_length", "num_points"])
            for r in rows:
                w.writerow([r.planner_id, r.run_idx, int(r.success),
                            f"{r.planning_time:.6f}",
                            f"{r.path_length:.6f}" if math.isfinite(r.path_length) else "inf",
                            r.num_points])


def main(args=None):
    rclpy.init(args=args)
    MotionPlannerNode()  # one-shot
    rclpy.spin_once(rclpy.create_node("dummy_shutdown"), timeout_sec=0.01)


if __name__ == "__main__":
    main()
