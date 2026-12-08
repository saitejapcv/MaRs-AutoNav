#!/usr/bin/env python3
"""
Camera Pan Mechanism Manager for Caterpillar Lunar Rover
Shaastra 2027 Caterpillar Autonomy Challenge

Controls the rotating plate on top of the sensor mast:
- Re-points the ZED 2i camera to any azimuth angle (-180° to +180°)
- Enables rearward visual tracking of Starting Zone ArUco markers while driving South
- Eliminates chassis turnarounds on regolith sand, reducing wheel slip and trenching
- Implements smooth acceleration and velocity profile to prevent visual motion blur

Topics Subscribed:
  /camera/pan_cmd      (std_msgs/Float64) : Desired pan angle in radians [-pi, +pi]
  /camera/pan_preset   (std_msgs/String)  : Named presets ('forward', 'backward', 'left', 'right', 'sweep')
  /joint_states        (sensor_msgs/JointState) : Reads actual joint angle

Topics Published:
  /camera_pan_controller/commands (std_msgs/Float64MultiArray) : Commands to ros2_control
  /camera/pan_state               (std_msgs/Float64)           : Current pan angle (rad)
"""

import math
import sys
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray, String


class CameraPanManager(Node):
    PRESETS = {
        'forward': 0.0,
        'front': 0.0,
        'backward': math.pi,
        'back': math.pi,
        'rear': math.pi,
        'reverse': math.pi,
        'left': math.pi / 2.0,
        'port': math.pi / 2.0,
        'right': -math.pi / 2.0,
        'starboard': -math.pi / 2.0
    }

    def __init__(self):
        super().__init__('camera_pan_manager')

        # Parameters
        self.declare_parameter('max_pan_speed', 1.57)      # rad/s (~90 deg/s for smooth tracking)
        self.declare_parameter('control_rate', 50.0)       # 50 Hz control loop
        self.declare_parameter('min_limit', -math.pi)      # -180 deg
        self.declare_parameter('max_limit', math.pi)       # +180 deg
        self.declare_parameter('default_preset', 'forward')

        self.max_pan_speed = float(self.get_parameter('max_pan_speed').value)
        self.control_rate = float(self.get_parameter('control_rate').value)
        self.min_limit = float(self.get_parameter('min_limit').value)
        self.max_limit = float(self.get_parameter('max_limit').value)

        # State
        self.current_pan = 0.0
        self.target_pan = 0.0
        self.commanded_pan = 0.0
        self.is_sweeping = False
        self.sweep_direction = 1.0

        # Subscriptions
        self.sub_cmd = self.create_subscription(
            Float64, '/camera/pan_cmd', self.cmd_callback, 10
        )
        self.sub_preset = self.create_subscription(
            String, '/camera/pan_preset', self.preset_callback, 10
        )
        self.sub_joints = self.create_subscription(
            JointState, '/joint_states', self.joint_states_callback, 10
        )

        # Publishers
        self.pub_controller = self.create_publisher(
            Float64MultiArray, '/camera_pan_controller/commands', 10
        )
        self.pub_state = self.create_publisher(
            Float64, '/camera/pan_state', 10
        )

        # Control Loop Timer
        self.timer = self.create_timer(1.0 / self.control_rate, self.control_loop)

        # Initialize to default preset
        def_preset = self.get_parameter('default_preset').value.lower()
        if def_preset in self.PRESETS:
            self.target_pan = self.PRESETS[def_preset]

        self.get_logger().info(
            f'Camera Pan Manager initialized. Target={math.degrees(self.target_pan):.1f}°. '
            f'Speed={math.degrees(self.max_pan_speed):.1f}°/s.'
        )

    def joint_states_callback(self, msg: JointState):
        if 'camera_pan_joint' in msg.name:
            idx = msg.name.index('camera_pan_joint')
            self.current_pan = msg.position[idx]

    def cmd_callback(self, msg: Float64):
        self.is_sweeping = False
        # Clamp to joint limits
        target = max(self.min_limit, min(self.max_limit, msg.data))
        self.target_pan = target
        self.get_logger().info(f'Pan target set to: {math.degrees(target):.1f}° ({target:.3f} rad)')

    def preset_callback(self, msg: String):
        name = msg.data.strip().lower()
        if name == 'sweep':
            self.is_sweeping = True
            self.get_logger().info('Pan sweep mode activated (-90° to +90°).')
        elif name in self.PRESETS:
            self.is_sweeping = False
            self.target_pan = self.PRESETS[name]
            self.get_logger().info(f"Pan preset applied: '{name}' -> {math.degrees(self.target_pan):.1f}°")
        else:
            self.get_logger().warn(
                f"Unknown preset '{name}'. Valid: {list(self.PRESETS.keys())} or 'sweep'"
            )

    def control_loop(self):
        dt = 1.0 / self.control_rate

        # Handle panoramic sweep mode
        if self.is_sweeping:
            sweep_limit = math.pi / 2.0  # +/- 90 degrees
            self.target_pan += self.sweep_direction * (self.max_pan_speed * 0.5) * dt
            if self.target_pan >= sweep_limit:
                self.target_pan = sweep_limit
                self.sweep_direction = -1.0
            elif self.target_pan <= -sweep_limit:
                self.target_pan = -sweep_limit
                self.sweep_direction = 1.0

        # Rate-limited ramp toward target to avoid visual blur and servo shock
        diff = self.target_pan - self.commanded_pan
        max_step = self.max_pan_speed * dt
        if abs(diff) <= max_step:
            self.commanded_pan = self.target_pan
        else:
            self.commanded_pan += math.copysign(max_step, diff)

        # Publish hardware command
        cmd_msg = Float64MultiArray()
        cmd_msg.data = [self.commanded_pan]
        self.pub_controller.publish(cmd_msg)

        # Publish current state
        state_msg = Float64()
        state_msg.data = self.current_pan
        self.pub_state.publish(state_msg)


def main(args=None):
    rclpy.init(args=args)

    # Allow one-shot CLI execution:
    # e.g., ros2 run caterpillar_challenge camera_pan_manager.py --ros-args -p default_preset:=backward
    node = CameraPanManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
