ros2 run zonal_rl_rrt main_node
ros2 run zonal_rl_rrt subgoal_generator_node

# Inputs (map, start, goal)
# Step 1: Zone partitioning - KD-Tree
# Step 2: Subgoal generation
# Step 3: Value iteration for RL policy
# Step 4: RRT path planning

# Node 1: Main node to coordinate the process
# Node 2: Zone partitioning node
# Node 3: Subgoal generator node
# Node 4: RL policy node
# Node 5: RRT planner node

# Terminal 1 – Zone Partitioning
ros2 run zonal_rl_rrt zone_partitioning_node

# Terminal 2 – Subgoal Generation
ros2 run zonal_rl_rrt subgoal_generator_node

# Terminal 3 – Value Iteration
ros2 run zonal_rl_rrt value_iteration_node

# Terminal 4 – Motion Planning
ros2 run zonal_rl_rrt motion_planner_node


# Or ros2 launch zonal_rl_rrt zonal_pipeline.launch.py