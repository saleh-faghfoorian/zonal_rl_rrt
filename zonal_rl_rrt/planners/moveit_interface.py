import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MotionPlanRequest, Constraints, PositionConstraint, BoundingVolume
from shape_msgs.msg import SolidPrimitive

class MoveItPlannerClient(Node):
    def __init__(self):
        super().__init__('moveit_planner_client')
        self._client = ActionClient(self, MoveGroup, '/plan_kinematic_path')

    def plan_path_between_poses(self, group_name: str, link_name: str, goal_pose: PoseStamped):
        self._client.wait_for_server()

        request = MotionPlanRequest()
        request.group_name = group_name
        request.allowed_planning_time = 5.0

        constraints = Constraints()
        pos_constraint = PositionConstraint()
        pos_constraint.header = goal_pose.header
        pos_constraint.link_name = link_name
        pos_constraint.target_point_offset.x = 0.0
        pos_constraint.target_point_offset.y = 0.0
        pos_constraint.target_point_offset.z = 0.0

        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [0.01, 0.01, 0.01]

        bv = BoundingVolume()
        bv.primitives.append(box)
        bv.primitive_poses.append(goal_pose.pose)
        pos_constraint.constraint_region = bv

        constraints.position_constraints.append(pos_constraint)
        request.goal_constraints.append(constraints)

        goal = MoveGroup.Goal()
        goal.request = request
        goal.planning_options.plan_only = True
        goal.planning_options.planning_scene_diff.is_diff = True

        future = self._client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)

        if not future.result():
            self.get_logger().error('Planning failed')
            return None

        result_future = future.result().get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        return result_future.result().planned_trajectory if result_future.result() else None


def convert_to_pose_stamped(xyz, frame='panda_link0'):
    pose = PoseStamped()
    pose.header.frame_id = frame
    pose.pose.position.x = xyz[0]
    pose.pose.position.y = xyz[1]
    pose.pose.position.z = xyz[2]
    pose.pose.orientation.w = 1.0  # no rotation
    return pose


def main():
    rclpy.init()
    node = MoveItPlannerClient()

    subgoals = [(0.3, 0.0, 0.3), (0.4, 0.0, 0.4), (0.5, 0.0, 0.5)]
    group_name = 'panda_arm'
    link_name = 'panda_link8'

    for i in range(len(subgoals) - 1):
        goal_pose = convert_to_pose_stamped(subgoals[i+1])
        trajectory = node.plan_path_between_poses(group_name, link_name, goal_pose)

        if trajectory:
            node.get_logger().info(f"Segment {i}: Planned successfully with {len(trajectory.joint_trajectory.points)} points.")
        else:
            node.get_logger().error(f"Segment {i}: Planning failed.")

    rclpy.shutdown()


if __name__ == '__main__':
    main()

