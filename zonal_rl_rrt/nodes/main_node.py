#!/usr/bin/env python3

import os
import numpy as np
import rclpy
from rclpy.node import Node
import subprocess

class ZonalRLRRT(Node):
    def __init__(self):
        super().__init__('main_node')

        self.read_config()

        # Start the pipeline
        self.run_pipeline()

    def run_pipeline(self):
        self.get_logger().info("Starting Zonal RL-RRT pipeline...")

        # 1. Run zone partitioning - Done
        self.get_logger().info("Running Zone Partitioning Node...")
        subprocess.run([
            'ros2', 'run', 'zonal_rl_rrt', 'zone_partitioning_node',
            '--ros-args',
            '-p', f'input_map:={self.map_path}',
            '-p', f'output_zones:={self.zones_path}',
            '-p', f'output_medians:={self.medians_path}',
            '-p', f'output_adjacency:={self.adjacency_path}',
            '-p', f'depth:={self.depth}'
        ])

        # 2. Run value iteration
        self.get_logger().info("Running Value Iteration Node...")
        subprocess.run(['ros2', 'run', 'zonal_rl_rrt', 'value_iteration_node',
                        '--ros-args', '-p', f'zones_file:={self.zones_path}',
                        '-p', f'policy_file:={self.policy_path}'])


        # 3. Generate subgoals and run motion planner (assume motion planner reads subgoals internally)
        self.get_logger().info("Running Motion Planner Node...")
        subprocess.run(['ros2', 'run', 'zonal_rl_rrt', 'motion_planner_node',
                        '--ros-args', '-p', f'subgoals_file:={self.subgoals_path}',
                        '-p', f'path_file:={self.final_path}'])

        self.get_logger().info("Pipeline complete.")

    


    def read_config(self, config_path: str) -> bool:
        """
        Read pipeline config (prefer YAML). Populates self.* path and param attributes.
        Returns True on success, False otherwise.
        """
        import os

        if not os.path.isfile(config_path):
            self.get_logger().error(f"Config file not found: {config_path}")
            return False

        # Helpers
        def _as_bool(v):
            if isinstance(v, bool): return v
            s = str(v).strip().lower()
            return s in ("1", "true", "yes", "on")

        def _require(d, key, where="paths"):
            if key not in d:
                raise KeyError(f"Missing '{key}' in {where} section")
            return d[key]

        try:
            # ---------- Try YAML first ----------
            if config_path.endswith((".yml", ".yaml")):
                try:
                    import yaml  # PyYAML
                except ImportError:
                    self.get_logger().error("PyYAML not installed. `pip install pyyaml` or use INI/KEY=VALUE format.")
                    return False

                with open(config_path, "r") as f:
                    cfg = yaml.safe_load(f) or {}

                paths  = cfg.get("paths", {})
                params = cfg.get("params", {})

            else:
                # ---------- Fallback: simple KEY=VALUE file ----------
                paths, params = {}, {}
                with open(config_path, "r") as f:
                    for raw in f:
                        line = raw.strip()
                        if not line or line.startswith("#"):
                            continue
                        # accept "key=value" or "key: value"
                        if "=" in line:
                            key, value = line.split("=", 1)
                        elif ":" in line:
                            key, value = line.split(":", 1)
                        else:
                            raise ValueError(f"Bad line (expected key=value): {line}")
                        key = key.strip()
                        value = value.strip()
                        # heuristic: path-like keys into paths; others into params
                        if key in {
                            "map","start","goal","zones","medians","adjacency","density","distance",
                            "start_zone","goal_zone","policy","subgoals","final_path"
                        }:
                            paths[key] = value
                        else:
                            params[key] = value

            # ---------- Populate path attributes ----------
            self.map_path         = _require(paths, "map")
            self.start_path       = _require(paths, "start")
            self.goal_path        = _require(paths, "goal")

            self.zones_path       = _require(paths, "zones")
            self.medians_path     = _require(paths, "medians")
            self.adjacency_path   = _require(paths, "adjacency")
            self.density_path     = _require(paths, "density")      # DofZ
            self.distance_path    = _require(paths, "distance")
            self.start_zone_path  = _require(paths, "start_zone")
            self.goal_zone_path   = _require(paths, "goal_zone")

            self.policy_path      = _require(paths, "policy")
            self.subgoals_path    = _require(paths, "subgoals")
            self.final_path       = _require(paths, "final_path")

            # ---------- Populate param attributes (with sane defaults) ----------
            self.depth            = int(params.get("depth", 2))

            # Q-learning
            self.episodes         = int(params.get("episodes", 1000))
            self.alpha            = float(params.get("alpha", 0.1))
            self.gamma            = float(params.get("gamma", 0.9))
            self.epsilon          = float(params.get("epsilon", 0.1))

            # Subgoal generator
            self.candidate_count  = int(params.get("candidate_count", 10))
            self.min_clearance    = float(params.get("min_clearance", 10.0))
            self.greedy           = _as_bool(params.get("greedy", True))
            self.max_hops_factor  = int(params.get("max_hops_factor", 4))

            # Optional: ensure parent dirs exist for outputs
            for out_path in (self.zones_path, self.medians_path, self.adjacency_path,
                            self.density_path, self.distance_path,
                            self.start_zone_path, self.goal_zone_path,
                            self.policy_path, self.subgoals_path, self.final_path):
                try:
                    os.makedirs(os.path.dirname(out_path), exist_ok=True)
                except Exception:
                    # If dirname is empty (e.g., just 'zones.npy'), skip
                    pass

            self.get_logger().info(f"Config loaded from {config_path} (depth={self.depth})")
            return True

        except Exception as e:
            self.get_logger().error(f"Failed to read config: {e}")
            return False






def main(args=None):
    rclpy.init(args=args)
    node = ZonalRLRRT()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
