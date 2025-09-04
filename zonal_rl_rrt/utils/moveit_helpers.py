# zonal_rl_rrt/utils/moveit_client.py
#!/usr/bin/env python3
from __future__ import annotations
import time
from typing import Iterable, List, Sequence, Tuple, Optional

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node

from builtin_interfaces.msg import Duration as DurationMsg
from geometry_msgs.msg import Pose, PoseStamped
from std_msgs.msg import Header
from shape_msgs.msg import SolidPrimitive
from moveit_msgs.msg import CollisionObject

# --- MoveItPy (MoveIt 2 Python API) ---
from moveit.planning import MoveItPy

# -------------------------------------------------------------------
# Utilities
# -------------------------------------------------------------------
def pose_stamped_xy(x: float, y: float, frame: str = "world", z: float = 0.0) -> PoseStamped:
    ps = PoseStamped()
    ps.header.frame_id = frame
    ps.pose.position.x = float(x)
    ps.pose.position.y = float(y)
    ps.pose.position.z = float(z)
    ps.pose.orientation.w = 1.0
    return ps

def make_sphere_co(frame_id: str, name: str, x: float, y: float, z: float, radius: float) -> CollisionObject:
    co = CollisionObject()
    co.header = Header(frame_id=frame_id)
    co.id = name
    prim = SolidPrimitive()
    prim.type = SolidPrimitive.SPHERE
    prim.dimensions = [float(radius)]
    pose = Pose()
    pose.position.x = float(x)
    pose.position.y = float(y)
    pose.position.z = float(z)
    pose.orientation.w = 1.0
    co.primitives = [prim]
    co.primitive_poses = [pose]
    co.operation = CollisionObject.ADD
    return co

# -------------------------------------------------------------------
# Client
# -------------------------------------------------------------------
class MoveItClient:
    """
    Thin wrapper over MoveItPy that:
      - connects to move_group
      - manages a PlanningComponent for a given 'group'
      - optionally adds simple spherical obstacles
      - plans either joint-target (2D planar) or EE pose
    """

    def __init__(
        self,
        node_name: str = "zonal_rl_rrt_moveit_client",
        group_name: str = "panda_arm",
        planning_time_s: float = 3.0,
        planner_id: Optional[str] = "RRTConnectkConfigDefault",
        base_frame: str = "world",
        ee_link: Optional[str] = None,   # set for EE pose plans
    ):
        # MoveItPy spins up a rclcpp context internally; we still create a Node for publishing obstacles
        self._node = rclpy.create_node(node_name)
        self._logger = self._node.get_logger()

        self.moveit = MoveItPy(node_name=node_name)          # attaches to existing ROS graph
        self.pc = self.moveit.get_planning_component(group_name)
        self.scene_monitor = self.moveit.get_planning_scene_monitor()

        # Optional tuning
        if planner_id:
            self.pc.set_planner_id(planner_id)
        self.pc.set_planning_time(DurationMsg(sec=int(planning_time_s), nanosec=int((planning_time_s % 1.0) * 1e9)))

        self.base_frame = base_frame
        self.ee_link = ee_link

        # For obstacle publishing
        self._co_pub = self._node.create_publisher(CollisionObject, "collision_object", 10)

    # ---- Obstacles ----
    def add_spherical_obstacles(
        self,
        obstacles_xy: Iterable[Tuple[float, float]],
        radius: float = 1.0,
        z: float = 0.0,
    ) -> List[str]:
        ids = []
        for i, (ox, oy) in enumerate(obstacles_xy):
            co = make_sphere_co(self.base_frame, f"obs_{i}", ox, oy, z, radius)
            self._co_pub.publish(co)
            ids.append(co.id)
        # small sleep to allow the scene to receive updates
        time.sleep(0.1)
        return ids

    def clear_obstacles(self, ids: Sequence[str]) -> None:
        for nm in ids:
            co = CollisionObject()
            co.id = nm
            co.operation = CollisionObject.REMOVE
            self._co_pub.publish(co)
        time.sleep(0.05)

    # ---- Planning variants ----
    def plan_joint_target(
        self,
        joint_names: Sequence[str],
        joint_values: Sequence[float],
    ):
        """
        Plan to a joint target vector for this group's joints.
        For a planar "point" robot with joints ['x','y'] you would pass those names and (x,y) values.
        """
        if len(joint_names) != len(joint_values):
            raise ValueError("joint_names and joint_values must have same length")

        self.pc.clear_goal()
        self.pc.set_goal_state(joint_names=joint_names, joint_positions=[float(v) for v in joint_values])
        result = self.pc.plan()
        return result  # PlanningResult (has .trajectory if success)

    def plan_ee_pose(
        self,
        goal_pose: PoseStamped,
        ee_link: Optional[str] = None,
    ):
        """
        Plan to an EE pose (requires IK). ee_link must be valid for the group.
        """
        self.pc.clear_goal()
        self.pc.set_goal(goal_pose, pose_link=ee_link or self.ee_link)
        result = self.pc.plan()
        return result

    # ---- Convenience: 2D segment with optional obstacles -> polyline ----
    def plan_segment_xy(
        self,
        start_xy: Tuple[float, float],
        goal_xy: Tuple[float, float],
        obstacles_xy: Iterable[Tuple[float, float]] = (),
        obstacle_radius: float = 1.0,
        z_of_world: float = 0.0,
        joint_names_xy: Sequence[str] = ("x", "y"),
    ) -> Tuple[float, List[Tuple[float, float]], bool, int]:
        """
        High-level: add obstacles, plan to joint target (x,y), return (time_s, path_xy, success, num_points)
        Assumes your group exposes joints named exactly joint_names_xy.
        """
        t0 = time.time()
        ids = self.add_spherical_obstacles(obstacles_xy, radius=obstacle_radius, z=z_of_world)

        # Start state is current in MoveIt; if you need to force start=(x,y),
        # set a robot_state target first (advanced). For many 2D demos current is fine.

        result = self.plan_joint_target(joint_names_xy, [float(goal_xy[0]), float(goal_xy[1])])

        success = bool(result and result.trajectory and result.trajectory.joint_trajectory.points)
        path_xy: List[Tuple[float, float]] = []
        npts = 0
        if success:
            jt = result.trajectory.joint_trajectory
            npts = len(jt.points)
            # map indices for x,y
            name_to_idx = {n: i for i, n in enumerate(jt.joint_names)}
            ix = name_to_idx.get(joint_names_xy[0], 0)
            iy = name_to_idx.get(joint_names_xy[1], 1)
            for pt in jt.points:
                pos = pt.positions
                path_xy.append((float(pos[ix]), float(pos[iy])))

        self.clear_obstacles(ids)
        return time.time() - t0, path_xy, success, npts
