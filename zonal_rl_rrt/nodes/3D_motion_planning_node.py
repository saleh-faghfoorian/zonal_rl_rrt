#!/usr/bin/env python3
# Self-contained 6-DOF “simple_arm” MoveItPy demo.
# - Embeds URDF + SRDF + kinematics in this file (no external robot packages)
# - Builds a tiny 3D scene (table + random boxes)
# - Samples a plausible EE pose and plans with OMPL / RRTConnect

import math, random
import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration as DurationMsg

from geometry_msgs.msg import PoseStamped, Pose
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive

from moveit.planning import MoveItPy

# ----------------------------- Embedded robot model -----------------------------
# A very simple 6-DOF serial arm:
# base_link -(rev z)-> l1 -(rev y)-> l2 -(rev y)-> l3 -(rev y)-> l4 -(rev z)-> l5 -(rev y)-> ee
# Link lengths along +X so the workspace sits “in front” of the base.
SIMPLE_ARM_URDF = r"""
<robot name="simple_arm">
  <link name="base_link"/>
  <link name="link1">
    <visual><geometry><box size="0.25 0.06 0.06"/></geometry></visual>
    <collision><geometry><box size="0.25 0.06 0.06"/></geometry></collision>
  </link>
  <link name="link2">
    <visual><geometry><box size="0.25 0.05 0.05"/></geometry></visual>
    <collision><geometry><box size="0.25 0.05 0.05"/></geometry></collision>
  </link>
  <link name="link3">
    <visual><geometry><box size="0.20 0.05 0.05"/></geometry></visual>
    <collision><geometry><box size="0.20 0.05 0.05"/></geometry></collision>
  </link>
  <link name="link4">
    <visual><geometry><box size="0.15 0.04 0.04"/></geometry></visual>
    <collision><geometry><box size="0.15 0.04 0.04"/></geometry></collision>
  </link>
  <link name="link5">
    <visual><geometry><box size="0.12 0.04 0.04"/></geometry></visual>
    <collision><geometry><box size="0.12 0.04 0.04"/></geometry></collision>
  </link>
  <link name="ee_link"/>

  <!-- All joints place their child link so its box extends along +X from the joint origin -->
  <joint name="joint1" type="revolute">
    <parent link="base_link"/><child link="link1"/>
    <origin xyz="0 0 0.10" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="50" velocity="2.0"/>
  </joint>

  <joint name="joint2" type="revolute">
    <parent link="link1"/><child link="link2"/>
    <origin xyz="0.25 0 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.5" upper="2.5" effort="50" velocity="2.0"/>
  </joint>

  <joint name="joint3" type="revolute">
    <parent link="link2"/><child link="link3"/>
    <origin xyz="0.25 0 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.5" upper="2.5" effort="50" velocity="2.0"/>
  </joint>

  <joint name="joint4" type="revolute">
    <parent link="link3"/><child link="link4"/>
    <origin xyz="0.20 0 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.5" upper="2.5" effort="50" velocity="2.0"/>
  </joint>

  <joint name="joint5" type="revolute">
    <parent link="link4"/><child link="link5"/>
    <origin xyz="0.15 0 0" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="50" velocity="2.5"/>
  </joint>

  <joint name="joint6" type="revolute">
    <parent link="link5"/><child link="ee_link"/>
    <origin xyz="0.12 0 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-3.14" upper="3.14" effort="30" velocity="3.0"/>
  </joint>
</robot>
"""

SIMPLE_ARM_SRDF = r"""
<robot name="simple_arm">
  <group name="arm">
    <chain base_link="base_link" tip_link="ee_link"/>
  </group>
  <disable_collisions link1="link1" link2="link2" reason="Adjacent"/>
  <disable_collisions link1="link2" link2="link3" reason="Adjacent"/>
  <disable_collisions link1="link3" link2="link4" reason="Adjacent"/>
  <disable_collisions link1="link4" link2="link5" reason="Adjacent"/>
  <disable_collisions link1="link5" link2="ee_link" reason="Adjacent"/>
</robot>
"""

# Kinematics for the "arm" group via KDL
KINEMATICS = {
    "arm": {
        "kinematics_solver": "kdl_kinematics_plugin/KDLKinematicsPlugin",
        "kinematics_solver_search_resolution": 0.005,
        "kinematics_solver_timeout": 0.2,
    }
}

# Minimal OMPL setup
PLANNING_CFG = {
    "planning_pipelines": ["ompl"],
    "ompl": {
        "planning_plugin": "ompl_interface/OMPLPlanner",
        "request_adapters": "default_planner_request_adapters/AddTimeParameterization "
                            "default_planner_request_adapters/FixWorkspaceBounds "
                            "default_planner_request_adapters/FixStartStateBounds "
                            "default_planner_request_adapters/FixStartStateCollision "
                            "default_planner_request_adapters/FixStartStatePathConstraints",
        "start_state_max_bounds_error": 0.1,
    },
}

EE_LINK = "ee_link"
GROUP   = "arm"
PLANNER = "RRTConnectkConfigDefault"

CONFIG_DICT = {
    "robot_description": SIMPLE_ARM_URDF,
    "robot_description_semantic": SIMPLE_ARM_SRDF,
    "robot_description_kinematics": KINEMATICS,
    **PLANNING_CFG,
}

# ---------------------------------- Node ----------------------------------
class SimpleArmQuickDemo(Node):
    def __init__(self):
        super().__init__("simple_arm_quick_demo")
        self.get_logger().info("Initializing MoveItPy with embedded simple_arm model…")

        # Bootstrap MoveIt with the embedded model/config
        self.moveit = MoveItPy(node_name=self.get_name(), config_dict=CONFIG_DICT)
        self.pc     = self.moveit.get_planning_component(GROUP)
        self.scene  = self.moveit.get_planning_scene_interface()

        # Planner & time
        self.pc.set_planner_id(PLANNER)
        self.pc.set_planning_time(DurationMsg(sec=5, nanosec=0))

        # A reasonable home configuration (radians)
        home = {
            "joint1": 0.0,
            "joint2": -0.6,
            "joint3":  1.2,
            "joint4": -0.8,
            "joint5":  0.0,
            "joint6":  0.0,
        }
        self.pc.set_start_state(home)

        # Build a tiny 3D scene
        self._make_scene()

        # Sample a goal pose and plan
        goal = self._random_goal_pose()
        self._plan_to_pose(goal)

        rclpy.shutdown()

    # --- Scene: table + 3-5 random boxes ---
    def _make_scene(self):
        objs = []

        # Table
        table = CollisionObject()
        table.id = "table"
        table.header.frame_id = "base_link"
        prim = SolidPrimitive(); prim.type = SolidPrimitive.BOX
        prim.dimensions = [1.2, 0.8, 0.04]  # x y z
        pose = Pose(); pose.position.x, pose.position.y, pose.position.z = 0.6, 0.0, 0.02
        pose.orientation.w = 1.0
        table.primitives = [prim]; table.primitive_poses = [pose]; table.operation = CollisionObject.ADD
        objs.append(table)

        # Random boxes over the table
        n = random.randint(3, 5)
        for i in range(n):
            bx = CollisionObject()
            bx.id = f"box_{i}"
            bx.header.frame_id = "base_link"
            bprim = SolidPrimitive(); bprim.type = SolidPrimitive.BOX
            sx = random.uniform(0.05, 0.15)
            sy = random.uniform(0.05, 0.15)
            sz = random.uniform(0.05, 0.20)
            bprim.dimensions = [sx, sy, sz]
            bpose = Pose()
            bpose.position.x = random.uniform(0.35, 0.85)
            bpose.position.y = random.uniform(-0.35, 0.35)
            bpose.position.z = 0.02 + sz*0.5 + random.uniform(0.00, 0.25)
            bpose.orientation.w = 1.0
            bx.primitives = [bprim]; bx.primitive_poses = [bpose]; bx.operation = CollisionObject.ADD
            objs.append(bx)

        self.scene.apply_collision_objects(objs)
        self.get_logger().info(f"Added {len(objs)} collision objects.")

    # --- Sample a plausible EE pose in front of the robot ---
    def _random_goal_pose(self) -> PoseStamped:
        p = PoseStamped()
        p.header.frame_id = "base_link"

        # Position: reachable front workspace
        p.pose.position.x = random.uniform(0.35, 0.75)
        p.pose.position.y = random.uniform(-0.30, 0.30)
        p.pose.position.z = random.uniform(0.10, 0.45)

        # Orientation: slight pitch down, small random yaw
        yaw = random.uniform(-0.6, 0.6)
        pitch = -math.radians(25.0)
        cy, sy = math.cos(yaw*0.5), math.sin(yaw*0.5)
        cp, sp = math.cos(pitch*0.5), math.sin(pitch*0.5)
        cr, sr = 1.0, 0.0  # roll=0
        p.pose.orientation.w = cr*cp*cy + sr*sp*sy
        p.pose.orientation.x = sr*cp*cy - cr*sp*sy
        p.pose.orientation.y = cr*sp*cy + sr*cp*sy
        p.pose.orientation.z = cr*cp*sy - sr*sp*cy
        return p

    # --- Plan to the EE pose ---
    def _plan_to_pose(self, target: PoseStamped):
        self.pc.clear_goal()
        self.pc.set_goal_state(
            pose_stamped_msg=target,
            tolerance_pos=0.005,
            tolerance_rot=0.05,
            end_effector_link="ee_link",
        )
        self.get_logger().info(
            f"Planning to ({target.pose.position.x:.2f}, "
            f"{target.pose.position.y:.2f}, {target.pose.position.z:.2f})"
        )
        result = self.pc.plan()
        if result and result.trajectory and result.trajectory.joint_trajectory.points:
            n = len(result.trajectory.joint_trajectory.points)
            self.get_logger().info(f"✅ Planning success with {n} waypoints (OMPL/RRTConnect).")
            # To execute on a real/sim controller, uncomment:
            # self.pc.execute(result.trajectory)
        else:
            self.get_logger().warn("❌ Planning failed. Re-run to sample a different target.")


def main():
    rclpy.init()
    SimpleArmQuickDemo()

if __name__ == "__main__":
    main()
