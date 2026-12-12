#!/usr/bin/env python3

import math
import time

import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import JointState
from std_msgs.msg import Int16MultiArray
from std_msgs.msg import String


class ESP32Bridge(Node):

    def __init__(self):

        super().__init__('esp32_bridge')

        # =====================================
        # 1. Parameters
        # =====================================

        self.declare_parameter(
            'joint_names',
            [
                'shoulder_joint',
                'arm_1_joint',
                'arm_2_joint',
                'wrist_1_joint',
                'wrist_2_joint',
                'gripper_position_joint'
            ]
        )

        self.declare_parameter(
            'joint_offsets_deg',
            [0.0, 0.0, 0.0, 0.0, 0.0]
        )

        self.declare_parameter(
            'joint_directions',
            [1, 1, 1, 1, 1]
        )

        self.declare_parameter('gripper_open_deg', 30.0)
        self.declare_parameter('gripper_close_deg', 120.0)
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('connection_timeout', 5.0)
        self.declare_parameter('joint_state_timeout', 1.0)

        self.joint_names = self.get_parameter(
            'joint_names'
        ).value

        self.offsets = self.get_parameter(
            'joint_offsets_deg'
        ).value

        self.directions = self.get_parameter(
            'joint_directions'
        ).value

        self.gripper_open = self.get_parameter(
            'gripper_open_deg'
        ).value

        self.gripper_close = self.get_parameter(
            'gripper_close_deg'
        ).value

        self.publish_rate = self.get_parameter(
            'publish_rate'
        ).value

        self.connection_timeout = self.get_parameter(
            'connection_timeout'
        ).value

        self.joint_state_timeout = self.get_parameter(
            'joint_state_timeout'
        ).value

        if (
            len(self.joint_names) != 6
            or len(self.offsets) != 5
            or len(self.directions) != 5
            or self.publish_rate <= 0
        ):
            raise ValueError('Invalid bridge configuration')

        # =====================================
        # 2. Variables
        # =====================================

        self.esp_connected = False

        self.last_status_time = 0.0

        self.last_joint_state_time = 0.0

        self.servo_angles = None

        # =====================================
        # 3. Publishers
        # =====================================

        self.servo_pub = self.create_publisher(
            Int16MultiArray,
            '/arm/servo_cmd',
            10
        )

        # =====================================
        # 4. Subscribers
        # =====================================

        self.joint_sub = self.create_subscription(
            JointState,
            '/moveit_joint_states',
            self.joint_state_callback,
            qos_profile_sensor_data
        )

        self.status_sub = self.create_subscription(
            String,
            '/arm/esp_status',
            self.status_callback,
            10
        )

        # =====================================
        # 5. Timer
        # =====================================

        self.timer = self.create_timer(
            1.0 / self.publish_rate,
            self.timer_callback
        )

        self.get_logger().info(
            'ESP32 Bridge Started'
        )

        self.get_logger().info(
            'Waiting for ESP32 connection...'
        )

    # =========================================
    # 6. ESP32 Connection Status
    # =========================================

    def status_callback(self, msg):

        if msg.data.strip() == 'ESP32 CONNECTED':

            if not self.esp_connected:

                self.get_logger().info(
                    'ESP32 CONNECTED SUCCESSFULLY'
                )

            self.esp_connected = True

            self.last_status_time = time.monotonic()

    # =========================================
    # 7. Receive Joint States
    # =========================================

    def joint_state_callback(self, msg):

        positions = dict(
            zip(msg.name, msg.position)
        )

        # Check all required joints

        for name in self.joint_names:

            if name not in positions:
                return

            if not math.isfinite(positions[name]):
                return

        angles = []

        # Convert the five arm joints

        for i in range(5):

            joint_name = self.joint_names[i]

            angle_rad = positions[joint_name]

            angle_deg = math.degrees(angle_rad)

            servo_angle = (
                self.offsets[i]
                + self.directions[i] * angle_deg
            )

            angles.append(
                int(round(servo_angle))
            )

        # Convert the normalized gripper value

        gripper_value = positions[
            self.joint_names[5]
        ]

        gripper_value = max(
            0.0,
            min(1.0, gripper_value)
        )

        gripper_angle = (
            self.gripper_open
            + gripper_value
            * (self.gripper_close - self.gripper_open)
        )

        angles.append(
            int(round(gripper_angle))
        )

        # Save the latest six angles

        self.servo_angles = angles

        self.last_joint_state_time = time.monotonic()

    # =========================================
    # 8. Publish Servo Commands
    # =========================================

    def timer_callback(self):

        now = time.monotonic()

        # Check ESP32 heartbeat

        if self.esp_connected:

            if (
                now - self.last_status_time
                > self.connection_timeout
            ):

                self.esp_connected = False

                self.get_logger().warning(
                    'ESP32 CONNECTION LOST'
                )

        # Do not publish if ESP32 is disconnected

        if not self.esp_connected:
            return

        # Wait until joint states are received

        if self.servo_angles is None:
            return

        # Do not publish stale joint states

        if (
            now - self.last_joint_state_time
            > self.joint_state_timeout
        ):
            return

        # Check that all values fit Int16

        if any(
            value < -32768 or value > 32767
            for value in self.servo_angles
        ):
            return

        msg = Int16MultiArray()

        msg.data = self.servo_angles

        self.servo_pub.publish(msg)


# =============================================
# Main
# =============================================

def main(args=None):

    rclpy.init(args=args)

    node = ESP32Bridge()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()