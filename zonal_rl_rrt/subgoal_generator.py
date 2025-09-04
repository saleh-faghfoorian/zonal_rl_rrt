# zonal_rl_rrt/utils/subgoal_generator.py

import numpy as np
import random
from QLearning2D import (
    collect_medians_of_splits, creat_zones, detect_zone,
    get_adjacency_matrix, ZoneConnectivity, get_DZ, distances,
    setReward, train, get_final_policy, simulate2D
)

class SubgoalGenerator:
    def __init__(self, data, start, goal, depth=2, seed=42):
        self.data = np.array(data)
        self.start = start
        self.goal = goal
        self.depth = depth
        self.seed = seed

        np.random.seed(seed)
        random.seed(seed)

        self._initialize_environment()
        self._train_policy()

    def _initialize_environment(self):
        # Zone partitioning
        self.medians = collect_medians_of_splits(self.data, self.depth)
        self.zones, _ = creat_zones(self.medians, self.depth)

        self.start_zone = detect_zone(self.start, self.medians, self.depth)
        self.goal_zone = detect_zone(self.goal, self.medians, self.depth)

        # Zone connectivity and features
        adj_matrix = get_adjacency_matrix(self.zones, self.depth)
        self.adj_matrix = ZoneConnectivity(self.zones, self.data, adj_matrix, gammaC=1)
        self.densities = get_DZ(self.data, self.medians, self.zones, self.depth, normalized=False)
        self.distances = distances(self.zones, self.goal, normalized=True)
        self.all_state_actions = setReward(self.adj_matrix, self.densities, self.distances, self.depth)

    def _train_policy(self):
        gamma = 0.9
        alpha = 0.1
        epsilon = 0.9
        episodes = 1000

        self.Q, self.policy, _ = train(
            self.depth, episodes, alpha, gamma, epsilon,
            self.all_state_actions, self.goal_zone
        )
        self.policy = get_final_policy(self.depth, self.Q, self.policy)

    def generate_subgoals(self):
        _, _, _, _, safe_sub_goals = simulate2D(
            self.zones, self.policy, self.data,
            self.start, self.start_zone,
            self.goal, self.goal_zone
        )
        return safe_sub_goals
