#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import numpy as np

# Implement these in zonal_rl_rrt/utils/subgoal_generator.py
# (e.g., def generate_subgoals(zones, policy, obstacles, start, goal, start_zone, goal_zone,
#                              m_candidates=10, min_clearance=10.0, greedy=True, max_hops_factor=4) -> np.ndarray)
from zonal_rl_rrt.utils.subgoal_generator import generate_subgoals


class SubgoalGeneratorNode(Node):
    def __init__(self):
        super().__init__('subgoal_generator_node')

        # ----- Parameters (paths) -----
        self.declare_parameter('zones_file')          # npy: zones
        self.declare_parameter('policy_file')         # npy: policy (zone -> next zone)
        self.declare_parameter('obstacles_file')      # npy: (N,2) obstacle points (your map)
        self.declare_parameter('start_file')          # npy: (2,) start
        self.declare_parameter('goal_file')           # npy: (2,) goal
        self.declare_parameter('start_zone_file')     # npy: int zone index
        self.declare_parameter('goal_zone_file')      # npy: int zone index
        self.declare_parameter('subgoals_file')       # npy: output (K,2)

        # ----- Tuning knobs (optional) -----
        self.declare_parameter('candidate_count', 10)     # m
        self.declare_parameter('min_clearance', 10.0)
        self.declare_parameter('greedy', True)
        self.declare_parameter('max_hops_factor', 4)      # safety upper bound on steps

        # Read params
        zones_path        = self.get_parameter('zones_file').get_parameter_value().string_value
        policy_path       = self.get_parameter('policy_file').get_parameter_value().string_value
        obstacles_path    = self.get_parameter('obstacles_file').get_parameter_value().string_value
        start_path        = self.get_parameter('start_file').get_parameter_value().string_value
        goal_path         = self.get_parameter('goal_file').get_parameter_value().string_value
        start_zone_path   = self.get_parameter('start_zone_file').get_parameter_value().string_value
        goal_zone_path    = self.get_parameter('goal_zone_file').get_parameter_value().string_value
        subgoals_path     = self.get_parameter('subgoals_file').get_parameter_value().string_value

        m_candidates    = int(self.get_parameter('candidate_count').get_parameter_value().integer_value)
        min_clearance   = float(self.get_parameter('min_clearance').get_parameter_value().double_value)
        greedy          = bool(self.get_parameter('greedy').get_parameter_value().bool_value)
        max_hops_factor = int(self.get_parameter('max_hops_factor').get_parameter_value().integer_value)

        # Load inputs
        self.get_logger().info("Loading inputs for subgoal generation...")
        zones      = np.load(zones_path, allow_pickle=True)
        policy     = np.load(policy_path)
        obstacles  = np.load(obstacles_path, allow_pickle=True)
        start      = np.load(start_path).astype(float)
        goal       = np.load(goal_path).astype(float)
        start_zone = int(np.load(start_zone_path))
        goal_zone  = int(np.load(goal_zone_path))

        # Compute subgoals
        self.get_logger().info(f"Generating subgoals from zone {start_zone} to {goal_zone}...")
        subgoals = generate_subgoals(
            zones=zones,
            policy=policy,
            obstacles=obstacles,
            start=start,
            goal=goal,
            start_zone=start_zone,
            goal_zone=goal_zone,
            m_candidates=m_candidates,
            min_clearance=min_clearance,
            greedy=greedy,
            max_hops_factor=max_hops_factor,
        )

        # Save
        np.save(subgoals_path, np.asarray(subgoals, dtype=float).reshape(-1, 2))
        self.get_logger().info(f"Saved {len(subgoals)} subgoals to: {subgoals_path}")


def main(args=None):
    rclpy.init(args=args)
    node = SubgoalGeneratorNode()
    rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
