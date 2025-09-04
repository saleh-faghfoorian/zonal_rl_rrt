# utils/motion_planning_client.py

import rclpy
from geometry_msgs.msg import PoseStamped
from moveit.planning import MoveItPy
# from moveit.planning_interface import PlanningComponent
import numpy as np
from zonal_rl_rrt.moveit_helpers import MoveItClient





def check_success(path, goal, time, tolerance=1e-2):
    if not path:
        return 0
    
    final_state = path[-1]
    print("final state",final_state)
    check= np.allclose(final_state, goal, atol=tolerance)
    #print("check",check)
    if check:
        if time > 5:
            print("-------> 0")
            return 0
        else:
            print("-------> 1")
            return 1
    return 0



def assign_obstacles_to_zone(data, xmin, ymin, xmax, ymax):

    obstacles_in_zone = []

    for obstacle in data:
        x, y = obstacle
        if xmin <= x <= xmax and ymin <= y <= ymax:
            obstacles_in_zone.append(obstacle)
    
    return obstacles_in_zone



def is_point_too_close_to_obstacles(point, obstacle_list, min_distance=5):
    radius= 1 #radius of obstacles! 
    for obstacle in obstacle_list:
        ox, oy = obstacle
        distance_po = np.sqrt((point[0] - ox)**2 + (point[1] - oy)**2)
        if distance_po < (radius + min_distance):
            return True
    return False



def generate_safe_sub_goals(Z_next, obstacle_list,goal, m, min_distance=10,greedy=True):
    safe_sub_goals = []
    while len(safe_sub_goals) < m:
        candidate_point = (random.uniform(Z_next[0], Z_next[2]), random.uniform(Z_next[1], Z_next[3]))
        if not is_point_too_close_to_obstacles(candidate_point, obstacle_list, min_distance):
            safe_sub_goals.append(candidate_point)
    #choose one of them
    if greedy:
        # Choose the subgoal nearest to the goal
        safe_sub_goals.sort(key=lambda point: np.linalg.norm(np.array(point) - np.array(goal)))
        return safe_sub_goals[0]  
    
    return random.choice(safe_sub_goals)




def simulate2D(zones,policy,data,start,startZone,goal,goalZone):
    startZone = int(startZone)
    goalZone= int(goalZone)
    #nexZone=int(policy[startZone])
    nexZone = startZone
    T=0
    path=[]
    safe_sub_goal=[]
    print("Next Zone is",nexZone)
    moveit_client = MoveItClient(
            node_name="zonal_rl_rrt_moveit_client",
            group_name="point_bot",          # <<< your MoveIt group name
            planning_time_s=3.0,
            planner_id="RRTConnectkConfigDefault",
            base_frame="world",
        )

    while nexZone != goalZone:
        nexZone=int(policy[startZone])
        print("Next Zone is",nexZone)
        
        #obstacles=assign_obstacles_to_zone(data,min(zones[startZone][0],zones[nexZone][0]),min(zones[startZone][1],zones[nexZone][1]),max(zones[startZone][0],zones[nexZone][0]),max(zones[startZone][1],zones[nexZone][1]))       
        obstacles = assign_obstacles_to_zone(
            data,
            float(min(zones[startZone][0], zones[nexZone][0])),
            float(min(zones[startZone][1], zones[nexZone][1])),
            float(max(zones[startZone][2], zones[nexZone][2])),
            float(max(zones[startZone][3], zones[nexZone][3]))
        )
        SubGoal= generate_safe_sub_goals(zones[nexZone],obstacles,goal,m=10,min_distance=10,greedy=True)
        print("next Subgoal",SubGoal)
        safe_sub_goal.append(SubGoal)

        episodetime, newPath, done, iteration_count = moveit_client.plan_segment_xy(
            start_xy=tuple(start),
            goal_xy=tuple(SubGoal),
            obstacles_xy = obstacles,        # list of (x,y)
            obstacle_radius=1.0,           # your obstacle radius
            z_of_world=0.0,
            joint_names_xy=("x", "y"),     # joints in your planar group
        )


        # episodetime,newPath, done,iteration_count= RRT2D(start,SubGoal,zones[startZone],zones[nexZone],obstacles)  
        
        
        
        if not done:
            return T,path, 0, iteration_count,safe_sub_goal
        if newPath is not None:
            path += [newPath]
        
        startZone=nexZone
        #nexZone=int(policy[startZone])
        start= SubGoal
        T += episodetime
        path += [newPath]
    if nexZone == goalZone:
        #obstacles=assign_obstacles_to_zone(data,min(zones[startZone][0],zones[nexZone][0]),min(zones[startZone][1],zones[nexZone][1]),max(zones[startZone][0],zones[nexZone][0]),max(zones[startZone][1],zones[nexZone][1]))
        zones[startZone] = list(map(float, zones[startZone]))
        zones[nexZone] = list(map(float, zones[nexZone]))
        #print("index of start zone",zones[startZone])
        obstacles = assign_obstacles_to_zone(
            data,
            float(min(zones[startZone][0], zones[nexZone][0])),
            float(min(zones[startZone][1], zones[nexZone][1])),
            float(max(zones[startZone][2], zones[nexZone][2])),
            float(max(zones[startZone][3], zones[nexZone][3]))
        )
        episodetime,newPath, done, iteration_count =RRT2D(start,goal,zones[startZone],zones[goalZone],obstacles)
        T += episodetime
        path += [newPath]
        if not done:
            return T,path, 0, iteration_count,safe_sub_goal
    with open('path.txt', 'w') as file:
        json.dump(path, file) 
    if T > 0.4:
        return T, path, 0 ,iteration_count,safe_sub_goal
    return T, path, 1 ,iteration_count,safe_sub_goal
        



def run_planner(zones,policy,data,start,startZone,goal,goalZone, timeRL):
    T_RRT=[]
    T_RL=[]
    SR=[]
    number_of_points=1000
    iter=[]
    desired_width_px = 343
    desired_height_px = 365
    dpi = 100  # Dots per inch
    # Convert pixels to inches
    width_in = desired_width_px / dpi
    height_in = desired_height_px / dpi
    # Create a figure with the specified size
    fig, ax = plt.subplots(figsize=(10, 10))#, dpi=dpi)
    for i in range(1):
        print(f"----------------This is the {i}th iteration-----------------------")
        Time, path,done,iteration_count, safe_sub_goal = simulate2D(
            zones,
            policy,
            data,
            start,
            startZone,
            goal,
            goalZone
        )
        T_RRT +=[Time]
        path = [point for sublist in path for point in sublist]
        SR +=[check_success(path,[190,190],Time,tolerance=1e-2)]
        print("safe sub goal",safe_sub_goal)
        for target_tuple in safe_sub_goal:
            try:
                # Find the first and second occurrence of the target tuple
                first_index = path.index(target_tuple)
                second_index = path.index(target_tuple, first_index + 1)
                third_index = path.index(target_tuple, second_index + 1)
                fourth_index = path.index(target_tuple, third_index + 1)
                # Remove the elements between the two occurrences (including the first and excluding the last)
                if first_index < second_index:
                    path = path[:first_index] + path[fourth_index:]
                
            except ValueError:
                # In case the tuple is not found twice in the path
                print(f"{target_tuple} does not occur twice in the path")
        print("--------------------")
        print(path)
        print("--------------------")
        
        # Extract path coordinates
        x_coords = [point[0] for point in path]
        y_coords = [point[1] for point in path]
        #iter=calculate_path_length(path)
        #print("dist",iter)
        # Plot path
        ax.plot(x_coords, y_coords)#, label=f'Path {i+1}')

    # Plot obstacles
    for obstacle in data:
        circle = patches.Circle((obstacle[0], obstacle[1]), radius=1, edgecolor='black', facecolor='gray')
        ax.add_patch(circle)

    
    print(safe_sub_goal)
    # Plot start and goal
    ax.scatter(start[0], start[1], c='red', marker='o')#, label='Start')
    ax.scatter(goal[0], goal[1], c='green', marker='x')#, label='Goal')
    # Unpack the list of tuples using zip
    x_subgoals, y_subgoals = zip(*safe_sub_goal)

    # Plot the subgoals with a "*" marker
    #plt.scatter(x_subgoals, y_subgoals, label='Subgoals', color='red', marker='*', s=100)


    # Set labels
    ax.set_xlabel('X')
    ax.set_ylabel('Y')

    # Set title and legend
    ax.set_title('2D Path Planning')
    ax.legend()

    print("HIII")
    # Show plot
    plt.xlim(0, 200)
    plt.ylim(0, 200)
    plt.gca().set_aspect('equal', adjustable='box')
    plt.show()
    print(SR)
    print(np.mean(iter))
    print(f"succes rate is {SR.count(1)/len(SR)*100}%")
    print(f" RL Time", timeRL)
    print(f" mean RRT Time",np.mean(T_RRT))
    print(f"number of iteration is {iteration_count}")

    return path
