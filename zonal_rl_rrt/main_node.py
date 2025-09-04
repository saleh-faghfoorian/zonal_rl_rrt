import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped

from planners.moveit_interface import plan_path_between_poses

# Optional: import your RL logic
# from zonal_rl_rrt.map_partitioning import value_iteration, simulate2D

class ZonalRLNode(Node):
    def __init__(self):
        super().__init__('zonal_rl_node')

        # === Step 1: Run value iteration (replace with actual code) ===
        self.get_logger().info("Running value iteration and generating subgoals...")
        subgoals = self.generate_subgoals_2d()

        # === Step 2: Loop over subgoal pairs and plan with MoveIt ===
        self.get_logger().info("Planning between subgoals...")
        for i in range(len(subgoals) - 1):
            start = subgoals[i]
            goal = subgoals[i + 1]

            start_pose = self.create_pose_stamped(*start)
            goal_pose = self.create_pose_stamped(*goal)

            self.get_logger().info(f"Planning from {start} → {goal}")
            trajectory = plan_path_between_poses(self, start_pose, goal_pose)

            if trajectory:
                self.get_logger().info(f"Trajectory with {len(trajectory.joint_trajectory.points)} points.")
                # TODO: Save or visualize path here
            else:
                self.get_logger().warn("Planning failed!")

    def generate_subgoals_2d(self):
        # TODO: Call your simulate2D() or value_iteration()
        # For now, return dummy 2D subgoals
        return [
            (0.4, 0.1, 0.4),
            (0.3, -0.2, 0.4),
            (0.2, 0.0, 0.5)
        ]

    def create_pose_stamped(self, x, y, z):
        pose = PoseStamped()
        pose.header.frame_id = 'panda_link0'  # change if using another robot
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z
        pose.pose.orientation.w = 1.0  # facing forward
        return pose

def main(args=None):
    rclpy.init(args=args)
    node = ZonalRLNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
