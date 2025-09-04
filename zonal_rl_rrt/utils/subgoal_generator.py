# zonal_rl_rrt/utils/subgoal_generator.py

import numpy as np
import random
# from QLearning2D import (
#     collect_medians_of_splits,
#     detect_zone,
#     creat_zones,
#     get_adjacency_matrix,
#     ZoneConnectivity,
#     get_DZ,
#     distances,
#     setReward,
#     train,
#     get_final_policy,
#     simulate2D
# )

class SubgoalGenerator:
    def __init__(self, data, start, goal, depth=2):
        self.data = data
        self.start = start
        self.goal = goal
        self.depth = depth

        self.T_RRT = []
        self.SR = []

        self.policy = None
        self.zones = None
        self.safe_sub_goals = []

        # Set random seeds
        np.random.seed(20)
        random.seed(20)

        # Prepare map and policy
        self._prepare_policy()

    def _prepare_policy(self):
        medians = collect_medians_of_splits(self.data, self.depth)
        goalZone = detect_zone(self.goal, medians, self.depth)
        startZone = detect_zone(self.start, medians, self.depth)
        _, self.zones = creat_zones(medians, self.depth)
        adjMatrix = get_adjacency_matrix(self.zones, self.depth)
        adjMatrix = ZoneConnectivity(self.zones, self.data, adjMatrix, gammaC=1)
        DofZ = get_DZ(self.data, medians, self.zones, self.depth, normalized=False)
        dist = distances(self.zones, self.goal, normalized=True)
        AllStateActions = setReward(adjMatrix, DofZ, dist, self.depth)

        gamma = 0.9
        episodes = 1000
        epsilon = 0.9
        alpha = 0.1

        Q, policy, _ = train(self.depth, episodes, alpha, gamma, epsilon, AllStateActions, goalZone)
        self.policy = get_final_policy(self.depth, Q, policy)
        self.startZone = startZone
        self.goalZone = goalZone

    def generate_subgoals(self):
        Time, path, done, iteration_count, safe_sub_goals = simulate2D(
            self.zones, self.policy, self.data,
            self.start, self.startZone,
            self.goal, self.goalZone
        )

        self.T_RRT.append(Time)
        self.SR.append(self._check_success(path, self.goal, Time))
        self.safe_sub_goals = safe_sub_goals
        return safe_sub_goals

    def _check_success(self, path, goal, elapsed_time, tolerance=1e-2):
        if not path:
            return 0
        final_state = path[-1]
        success = np.allclose(final_state, goal, atol=tolerance)
        return int(success and elapsed_time <= 5)

    def get_success_rate(self):
        return (self.SR.count(1) / len(self.SR)) * 100 if self.SR else 0.0
