#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import numpy as np
import os

from pathlib import Path
import sys

# print(os.getcwd())

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from zonal_rl_rrt.utils.zone_partitioning import collect_medians_of_splits, create_zones, get_adjacency_matrix, ZoneConnectivity, get_DZ, detect_zone, distances
# from zonal_rl_rrt.utils.path_helpers import share_file, default_out_file
from zonal_rl_rrt.utils.paths import load_paths


import numpy as np
from itertools import product

paths, params = load_paths("../config.yaml")

class ZonePartitioningNode(Node):
    def __init__(self):
        super().__init__('zone_partitioning_node')

        # Declare and get parameters
        self.declare_parameter('map', paths['map'])
        self.declare_parameter('zones', paths['zones'])
        self.declare_parameter('medians', paths['medians'])
        self.declare_parameter('adjacency', paths['adjacency'])
        self.declare_parameter('depth', params['depth'])
        self.declare_parameter('DofZ', paths['DofZ'])
        self.declare_parameter('startZone', paths['startZone'])
        self.declare_parameter('goalZone', paths['goalZone'])
        self.declare_parameter('distance', paths['distance'])
        self.declare_parameter('start', paths['start'])
        self.declare_parameter('goal', paths['goal'])


        input_map_path = self.get_parameter('map').get_parameter_value().string_value
        zones_path = self.get_parameter('zones').get_parameter_value().string_value
        medians_path = self.get_parameter('medians').get_parameter_value().string_value
        adjacency_path = self.get_parameter('adjacency').get_parameter_value().string_value
        DofZ_path = self.get_parameter('DofZ').get_parameter_value().string_value
        depth = self.get_parameter('depth').get_parameter_value().integer_value
        start = self.get_parameter('start').get_parameter_value().string_value
        goal = self.get_parameter('goal').get_parameter_value().string_value
        startZone_path = self.get_parameter('startZone').get_parameter_value().string_value
        goalZone_path = self.get_parameter('goalZone').get_parameter_value().string_value
        dist_path = self.get_parameter('distance').get_parameter_value().string_value

        self.get_logger().info(f"Loading map from: {input_map_path}")
        data = np.load(input_map_path)
        start = np.load(start)
        goal = np.load(goal)

        self.get_logger().info("Running zone partitioning...")

        medians = collect_medians_of_splits(data, depth=depth)
        goalZone = detect_zone(goal, medians, depth)
        startZone = detect_zone(start, medians, depth)
        # print("Data:", data)
        print("Medians:", medians)
        _, zones = create_zones(medians, depth)
        adjacency = get_adjacency_matrix(zones, depth=depth)
        adjacency = ZoneConnectivity(zones, data, adjacency, gammaC=1)
        densities = get_DZ(data, medians, zones, depth, normalized=False)
        dists = distances(zones,goal,normalized=True)

        self.get_logger().info(f"Saving zones to: {zones_path}")
        np.save(zones_path, zones)
        self.get_logger().info(f"Saving medians to: {medians_path}")
        np.save(medians_path, medians)
        self.get_logger().info(f"Saving DofZ to: {DofZ_path}")
        np.save(DofZ_path, densities)
        self.get_logger().info(f"Saving start zone to: {startZone_path}")
        np.save(startZone_path, startZone)
        self.get_logger().info(f"Saving goal zone to: {goalZone_path}")
        np.save(goalZone_path, goalZone)
        self.get_logger().info(f"Saving adjacency matrix to: {adjacency_path}")
        np.save(adjacency_path, adjacency)
        self.get_logger().info(f"Saving distance to: {dist_path}")
        np.save(dist_path, dists)

        self.get_logger().info("Zone partitioning completed.")

def main(args=None):
    rclpy.init(args=args)
    node = ZonePartitioningNode()
    rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
