#!/usr/bin/env python3


import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from control_msgs.action import GripperCommand
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import Constraints, PositionConstraint
from shape_msgs.msg import SolidPrimitive


class PickAndPlace(Node):
    def __init__(self):
        super().__init__("pick_and_place")

        # Measured wrist_2_link positions in the "world" frame (x, y, z only).
        self.goal_tolerance = 0.015
        self.home_position = (0.058, -0.035, 0.237)
        self.pick_position = (0.075, 0.061, 0.080)
        self.place_position = (0.195, -0.015, 0.082)

        self.move_group_client = ActionClient(self, MoveGroup, "/move_action")
        self.execute_client = ActionClient(
            self, ExecuteTrajectory, "/execute_trajectory"
        )
        self.gripper_client = ActionClient(
            self,
            GripperCommand,
            "/moveit_gripper_controller/gripper_cmd",
        )

    def _wait_for_server(self, client, label):
        self.get_logger().info(f"Waiting for {label}...")
        if not client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError(f"{label} action server is unavailable")

    def _await(self, future):
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def set_gripper(self, value):
        self._wait_for_server(self.gripper_client, "MoveIt gripper")

        goal = GripperCommand.Goal()
        goal.command.position = float(value)  # 0=open, 1=closed
        goal.command.max_effort = 0.0

        goal_handle = self._await(self.gripper_client.send_goal_async(goal))
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError("Gripper command was rejected")

        wrapped_result = self._await(goal_handle.get_result_async())
        result = wrapped_result.result
        if not result.reached_goal:
            raise RuntimeError(f"Gripper did not reach command {value}")

        self.get_logger().info("Gripper opened" if value == 0.0 else "Gripper closed")

    def _position_constraint(self, position):
        constraint = PositionConstraint()
        constraint.header.frame_id = "world"
        constraint.link_name = "wrist_2_link"
        constraint.weight = 1.0

        region = SolidPrimitive()
        region.type = SolidPrimitive.SPHERE
        region.dimensions = [self.goal_tolerance]

        target = Pose()
        target.position.x = float(position[0])
        target.position.y = float(position[1])
        target.position.z = float(position[2])
        target.orientation.w = 1.0

        constraint.constraint_region.primitives.append(region)
        constraint.constraint_region.primitive_poses.append(target)
        return constraint

    def move_to(self, pose, label):
        self._wait_for_server(self.move_group_client, "MoveIt planning")
        self._wait_for_server(self.execute_client, "MoveIt trajectory execution")

        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = "arm"
        request.num_planning_attempts = 5
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = 0.2
        request.max_acceleration_scaling_factor = 0.2

        constraints = Constraints()
        constraints.position_constraints.append(
            self._position_constraint(pose)
        )
        request.goal_constraints.append(constraints)
        goal.planning_options.plan_only = True

        self.get_logger().info(
            f"Planning {label}: x={pose[0]:.3f}, y={pose[1]:.3f}, "
            f"z={pose[2]:.3f} (position goal only)"
        )
        goal_handle = self._await(self.move_group_client.send_goal_async(goal))
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError(f"Planning request for {label} was rejected")

        wrapped_result = self._await(goal_handle.get_result_async())
        plan_result = wrapped_result.result
        if plan_result.error_code.val != plan_result.error_code.SUCCESS:
            raise RuntimeError(
                f"Planning failed for {label}; MoveIt error code: "
                f"{plan_result.error_code.val}"
            )

        execute_goal = ExecuteTrajectory.Goal()
        execute_goal.trajectory = plan_result.planned_trajectory
        execute_handle = self._await(
            self.execute_client.send_goal_async(execute_goal)
        )
        if execute_handle is None or not execute_handle.accepted:
            raise RuntimeError(f"Execution request for {label} was rejected")

        execute_result = self._await(execute_handle.get_result_async())
        error_code = execute_result.result.error_code.val
        if error_code != execute_result.result.error_code.SUCCESS:
            raise RuntimeError(
                f"Execution failed for {label}; MoveIt error code: {error_code}"
            )

        self.get_logger().info(f"Finished {label}")

    def run_sequence(self):
        self.set_gripper(0.0)
        self.move_to(self.home_position, "home")
        self.move_to(self.pick_position, "pick point")
        self.set_gripper(1.0)
        self.move_to(self.home_position, "home after pick")
        self.move_to(self.place_position, "place point")
        self.set_gripper(0.0)


def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlace()
    try:
        node.run_sequence()
    except (RuntimeError, KeyboardInterrupt) as error:
        if isinstance(error, RuntimeError):
            node.get_logger().error(str(error))
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main(sys.argv)
