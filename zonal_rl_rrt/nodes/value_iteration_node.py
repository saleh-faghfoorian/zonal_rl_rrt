#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import numpy as np
import time

from zonal_rl_rrt.utils.value_iteration import value_iteration, setReward

from zonal_rl_rrt.utils.paths import load_paths

paths, params = load_paths("../config.yaml")
# inside any node file under z_rrt/nodes/
# from z_rrt.utils.x import some_helper
# from z_rrt.utils.path_helpers import share_file, default_out_file


class ValueIterationNode(Node):

    def __init__(self):
        super().__init__('value_iteration_node')

        # Declare expected parameters
        self.declare_parameter('adjacency', paths['adjacency'])
        self.declare_parameter('density', paths['DofZ'])
        self.declare_parameter('distance', paths['distance'])
        self.declare_parameter('goal_zone', paths['goalZone'])
        self.declare_parameter('policy', paths['policy'])
        self.declare_parameter('depth', params['depth'])
        self.declare_parameter('episodes', params['episodes'])
        self.declare_parameter('alpha', params['alpha'])
        self.declare_parameter('gamma', params['gamma'])
        self.declare_parameter('epsilon', params['epsilon'])

        # Get parameter values
        adjacency_path = self.get_parameter('adjacency').get_parameter_value().string_value
        density_path = self.get_parameter('density').get_parameter_value().string_value
        distance_path = self.get_parameter('distance').get_parameter_value().string_value
        goal_zone_path = self.get_parameter('goal_zone').get_parameter_value().string_value
        policy_path = self.get_parameter('policy').get_parameter_value().string_value
        depth = self.get_parameter('depth').get_parameter_value().integer_value
        episodes = self.get_parameter('episodes').get_parameter_value().integer_value
        alpha = self.get_parameter('alpha').get_parameter_value().double_value
        gamma = self.get_parameter('gamma').get_parameter_value().double_value
        epsilon = self.get_parameter('epsilon').get_parameter_value().double_value


        self.get_logger().info("Loading inputs...")
        adjacency = np.load(adjacency_path)
        densities = np.load(density_path)
        distances = np.load(distance_path)
        goal_zone = int(np.load(goal_zone_path))

        self.get_logger().info(f"Running value iteration with goal zone: {goal_zone}")
        # _, policy = value_iteration(adjacency, densities, distances, goal_zone)
        AllStateActions = setReward(adjacency,densities,distances,depth)
        startRL = time.time()
        Q, policy, Reward = value_iteration(depth,episodes,alpha,gamma,epsilon,AllStateActions,goal_zone)
        endRL = time.time()
        self.get_logger().info(f"Saving policy to: {policy_path}")
        np.save(policy_path, policy)
        self.get_logger().info(f"RL Time: {endRL - startRL}")
        np.save('Time_RL.npy', np.array([endRL - startRL]))
        print("Policy:", policy)

        self.get_logger().info("✅ Value iteration complete.")

def main(args=None):
    rclpy.init(args=args)
    node = ValueIterationNode()
    rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
