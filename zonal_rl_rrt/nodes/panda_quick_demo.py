#!/usr/bin/env python3
# Minimal Panda MoveItPy demo: builds config from MoveIt resources, random 3D scene, one plan.

import math, random
import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration as DurationMsg
from geometry_msgs.msg import PoseStamped, Pose
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive

from moveit.planning import MoveItPy
from moveit_configs_utils import MoveItConfigsBuilder

GROUP    = "panda_arm"       # 7-DOF arm group
EE_LINK  = "panda_link8"     # tip link commonly used for pose goals
PLANNER  = "RRTConnectkConfigDefault"

def build_panda_cfg():
    # URDF is in moveit_resources_panda_description; SRDF/IK in moveit_resources_panda_moveit_config.
    srdf_candidates = ["config/panda.srdf", "config/panda.srdf.xacro"]
    last_err = None
    for srdf in srdf_candidates:
        try:
            return (
                MoveItConfigsBuilder(robot_name="panda", package_name="moveit_resources_panda_moveit_config")
                .robot_description(file_path="urdf/panda.urdf.xacro",
                                   package="moveit_resources_panda_description")
                .robot_description_semantic(file_path=srdf)
                .robot_description_kinematics(file_path="config/kinematics.yaml")
                .planning_pipelines(pipelines=["ompl"])
                .to_moveit_configs()
                .to_dict()
            )
        except Exception as e:
            last_err = e
            continue
    raise RuntimeError(f"Could not load Panda SRDF: {last_err}")

CFG = build_panda_cfg()

class PandaQuickDemo(Node):
    def __init__(self):
        super().__init__("panda_quick_demo")
        self.moveit = MoveItPy(node_name=self.get_name(), config_dict=CFG)
        self.pc     = self.moveit.get_planning_component(GROUP)
        self.scene  = self.moveit.get_planning_scene_interface()

        self.pc.set_planner_id(PLANNER)
        self.pc.set_planning_time(DurationMsg(sec=5, nanosec=0))

        # A comfortable "home" for Panda (radians)
        home = {
            "panda_joint1": 0.0, "panda_joint2": -0.6, "panda_joint3": 0.0,
            "panda_joint4": -2.0, "panda_joint5": 0.0, "panda_joint6": 1.7,
            "panda_joint7": 0.8
        }
        self.pc.set_start_state(home)

        self._build_random_scene()
        target = self._random_goal_pose()
        self._plan_to_pose(target)
        rclpy.shutdown()

    def _build_random_scene(self):
        objs = []

        # Table
        table = CollisionObject()
        table.id = "table"; table.header.frame_id = "panda_link0"  # Panda base
        prim = SolidPrimitive(); prim.type = SolidPrimitive.BOX
        prim.dimensions = [1.2, 0.8, 0.04]
        pose = Pose(); pose.position.x, pose.position.y, pose.position.z = 0.6, 0.0, 0.02
        pose.orientation.w = 1.0
        table.primitives = [prim]; table.primitive_poses = [pose]
        table.operation = CollisionObject.ADD
        objs.append(table)

        # Random boxes above the table
        n = random.randint(3, 5)
        for i in range(n):
            bx = CollisionObject()
            bx.id = f"box_{i}"; bx.header.frame_id = "panda_link0"
            bprim = SolidPrimitive(); bprim.type = SolidPrimitive.BOX
            sx, sy, sz = random.uniform(0.05,0.15), random.uniform(0.05,0.15), random.uniform(0.05,0.20)
            bprim.dimensions = [sx, sy, sz]
            bpose = Pose()
            bpose.position.x = random.uniform(0.35, 0.85)
            bpose.position.y = random.uniform(-0.30, 0.30)
            bpose.position.z = 0.02 + sz*0.5 + random.uniform(0.00, 0.25)
            bpose.orientation.w = 1.0
            bx.primitives = [bprim]; bx.primitive_poses = [bpose]
            bx.operation = CollisionObject.ADD
            objs.append(bx)

        self.scene.apply_collision_objects(objs)
        self.get_logger().info(f"Added {len(objs)} collision objects.")

    def _random_goal_pose(self) -> PoseStamped:
        p = PoseStamped()
        p.header.frame_id = "panda_link0"
        p.pose.position.x = random.uniform(0.35, 0.70)
        p.pose.position.y = random.uniform(-0.25, 0.25)
        p.pose.position.z = random.uniform(0.15, 0.55)

        # Slight pitch-down, small random yaw (roll=0)
        yaw = random.uniform(-0.6, 0.6)
        pitch = -math.radians(25.0)
        cy, sy = math.cos(yaw*0.5), math.sin(yaw*0.5)
        cp, sp = math.cos(pitch*0.5), math.sin(pitch*0.5)
        cr, sr = 1.0, 0.0
        p.pose.orientation.w = cr*cp*cy + sr*sp*sy
        p.pose.orientation.x = sr*cp*cy - cr*sp*sy
        p.pose.orientation.y = cr*sp*cy + sr*cp*sy
        p.pose.orientation.z = cr*cp*sy - sr*sp*cy
        return p

    def _plan_to_pose(self, target: PoseStamped):
        self.pc.clear_goal()
        self.pc.set_goal_state(
            pose_stamped_msg=target,
            tolerance_pos=0.005,
            tolerance_rot=0.05,
            end_effector_link=EE_LINK,
        )
        self.get_logger().info(
            f"Planning to ({target.pose.position.x:.2f}, "
            f"{target.pose.position.y:.2f}, {target.pose.position.z:.2f}) with OMPL/{PLANNER}"
        )
        result = self.pc.plan()
        if result and result.trajectory and result.trajectory.joint_trajectory.points:
            n = len(result.trajectory.joint_trajectory.points)
            self.get_logger().info(f"✅ Success: {n} waypoints.")
            # self.pc.execute(result.trajectory)  # enable if you have controllers
        else:
            self.get_logger().warn("❌ Planning failed. Run again to sample a new goal.")

def main():
    rclpy.init()
    PandaQuickDemo()

if __name__ == "__main__":
    main()
