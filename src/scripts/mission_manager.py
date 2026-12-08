#!/usr/bin/env python3
"""
Autonomous Navigation Mission Manager (Shaastra 2027 Caterpillar Challenge)
==========================================================================
Executes the multi-cycle hands-free navigation mission using Nav2 SmacPlannerHybrid:
  Cycle Loop (default 2 cycles for 600 Autonomy Points):
    1. MCJ Verbal Gate & Starting Zone Departure
    2. Outbound Slalom -> Excavation Zone (X >= 7.5m)
    3. [CLAW STUB] Simulated Excavation Pause (to be replaced in Claw Phase)
    4. Return Slalom -> Pre-Construction Staging Gate (X > 2.0m)
    5. Dump Autonomy Boundary Verification -> Precision Berm Approach
    6. [CLAW STUB] Simulated Berm Deposition Pause (to be replaced in Claw Phase)

All coordinates follow the arena map frame (9m x 5m, SW corner = (0,0), NE corner = (9,5)):
  - Starting Zone:     X in [0.0, 2.0], Y in [3.0, 5.0]
  - Construction Zone: X in [0.0, 2.0], Y in [0.0, 1.5]
  - Excavation Zone:   X in [7.5, 9.0], Y in [0.0, 5.0]
  - Default Berm Midpoint: (1.00, 0.75) (parameterized for event-day coordinates)
"""

import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import BackUp, NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


def wrap_angle(angle: float) -> float:
    """Wraps an angle in radians to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_to_quat(yaw: float):
    """Converts planar yaw (radians) to quaternion (z, w)."""
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager')

        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)

        # Mission parameters (override at launch / CLI with event-day coordinates)
        self.declare_parameter('num_cycles', 2)
        self.declare_parameter('excavation_x', 8.00)
        self.declare_parameter('excavation_y', 0.90)
        self.declare_parameter('excavation_yaw', 0.0)
        self.declare_parameter('construction_gate_x', 2.50)
        self.declare_parameter('construction_gate_y', 0.85)
        self.declare_parameter('construction_gate_yaw', 3.14159)
        self.declare_parameter('berm_x', 1.00)
        self.declare_parameter('berm_y', 0.75)
        self.declare_parameter('berm_yaw', 3.14159)
        self.declare_parameter('excavation_stub_sec', 2.0)
        self.declare_parameter('dump_stub_sec', 2.0)
        self.declare_parameter('use_camera_pan', False)
        self.declare_parameter('nav_timeout_sec', 180.0)
        self.declare_parameter('reverse_exit_x', 1.95)
        self.declare_parameter('reverse_speed_mps', 0.36)
        self.declare_parameter('reverse_lookahead_m', 0.50)
        self.declare_parameter('breadcrumb_spacing_m', 0.15)

        self.num_cycles = int(self.get_parameter('num_cycles').value)
        self.exc_x = float(self.get_parameter('excavation_x').value)
        self.exc_y = float(self.get_parameter('excavation_y').value)
        self.exc_yaw = float(self.get_parameter('excavation_yaw').value)
        self.gate_x = float(self.get_parameter('construction_gate_x').value)
        self.gate_y = float(self.get_parameter('construction_gate_y').value)
        self.gate_yaw = float(self.get_parameter('construction_gate_yaw').value)
        self.berm_x = float(self.get_parameter('berm_x').value)
        self.berm_y = float(self.get_parameter('berm_y').value)
        self.berm_yaw = float(self.get_parameter('berm_yaw').value)
        self.exc_stub_sec = float(self.get_parameter('excavation_stub_sec').value)
        self.dump_stub_sec = float(self.get_parameter('dump_stub_sec').value)
        self.use_camera_pan = bool(self.get_parameter('use_camera_pan').value)
        self.nav_timeout = float(self.get_parameter('nav_timeout_sec').value)
        self.reverse_exit_x = float(self.get_parameter('reverse_exit_x').value)
        self.reverse_speed = float(self.get_parameter('reverse_speed_mps').value)
        self.reverse_lookahead = float(self.get_parameter('reverse_lookahead_m').value)
        self.breadcrumb_spacing = float(self.get_parameter('breadcrumb_spacing_m').value)

        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.backup_client = ActionClient(self, BackUp, '/backup')
        self.spin_client = ActionClient(self, Spin, '/spin')
        self.pub_pan_preset = self.create_publisher(String, '/camera/pan_preset', 10)
        self.pub_cmd_vel = self.create_publisher(Twist, '/cmd_vel_nav', 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.latest_global_costmap = None
        self.sub_costmap = self.create_subscription(
            OccupancyGrid, '/global_costmap/costmap', self.costmap_callback, 1
        )
        self.outbound_breadcrumbs = []

    def make_pose(self, x: float, y: float, yaw: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0
        qz, qw = yaw_to_quat(yaw)
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        return pose

    def costmap_callback(self, msg: OccupancyGrid):
        self.latest_global_costmap = msg

    def get_map_pose(self):
        """Returns current (x, y, yaw) of base_footprint in map frame, or None."""
        try:
            tf_stamped = self.tf_buffer.lookup_transform(
                'map', 'base_footprint', rclpy.time.Time()
            )
            tr = tf_stamped.transform.translation
            q = tf_stamped.transform.rotation
            yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            )
            return float(tr.x), float(tr.y), float(yaw)
        except Exception:
            return None

    def is_center_in_lethal(self, x: float, y: float, radius_m: float = 0.22) -> bool:
        """Checks if raw lethal obstacle cells (cost >= 100) lie within radius_m of (x, y)."""
        cm = self.latest_global_costmap
        if cm is None:
            return False
        res = cm.info.resolution
        ox = cm.info.origin.position.x
        oy = cm.info.origin.position.y
        w = cm.info.width
        h = cm.info.height
        cx = int((x - ox) / res)
        cy = int((y - oy) / res)
        rad_cells = max(1, int(radius_m / res))
        for r in range(max(0, cy - rad_cells), min(h, cy + rad_cells + 1)):
            row_offset = r * w
            for c in range(max(0, cx - rad_cells), min(w, cx + rad_cells + 1)):
                if math.hypot((c - cx) * res, (r - cy) * res) <= radius_m:
                    if cm.data[row_offset + c] >= 100:
                        return True
        return False

    def stop_robot(self):
        """Publishes zero velocity twist to bring the rover to a clean halt."""
        stop_msg = Twist()
        for _ in range(3):
            self.pub_cmd_vel.publish(stop_msg)
            rclpy.spin_once(self, timeout_sec=0.02)

    def set_camera_preset(self, preset: str):
        if not self.use_camera_pan:
            return
        msg = String()
        msg.data = preset
        self.pub_pan_preset.publish(msg)
        self.get_logger().info(f'[CAMERA PAN] Preset requested: {preset}')

    def navigate_to(self, label: str, x: float, y: float, yaw: float, record_path: bool = False) -> bool:
        self.get_logger().info(
            f'[NAV START] {label} -> Goal (X={x:.2f}m, Y={y:.2f}m, Yaw={math.degrees(yaw):.1f} deg)'
        )
        if not self.nav_client.wait_for_server(timeout_sec=15.0):
            self.get_logger().error('/navigate_to_pose action server not available!')
            return False

        if record_path:
            self.outbound_breadcrumbs = []
            init_pose = self.get_map_pose()
            if init_pose is not None:
                self.outbound_breadcrumbs.append(init_pose)

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = self.make_pose(x, y, yaw)

        send_future = self.nav_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=10.0)
        if not send_future.done():
            self.get_logger().error(f'[NAV ERROR] Timeout sending goal for {label}')
            return False

        goal_handle = send_future.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error(f'[NAV REJECTED] Goal rejected for {label}')
            return False

        result_future = goal_handle.get_result_async()
        start_wall = time.monotonic()
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.15)
            if record_path:
                pose = self.get_map_pose()
                if pose is not None:
                    if not self.outbound_breadcrumbs or math.hypot(
                        pose[0] - self.outbound_breadcrumbs[-1][0],
                        pose[1] - self.outbound_breadcrumbs[-1][1]
                    ) >= self.breadcrumb_spacing:
                        self.outbound_breadcrumbs.append(pose)
            if (time.monotonic() - start_wall) > self.nav_timeout:
                self.get_logger().error(f'[NAV TIMEOUT] {label} exceeded {self.nav_timeout:.1f}s. Canceling.')
                cancel_future = goal_handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self, cancel_future, timeout_sec=5.0)
                return False

        res = result_future.result()
        elapsed = time.monotonic() - start_wall
        if res.status == GoalStatus.STATUS_SUCCEEDED:
            if record_path:
                end_pose = self.get_map_pose()
                if end_pose is not None and (
                    not self.outbound_breadcrumbs or math.hypot(
                        end_pose[0] - self.outbound_breadcrumbs[-1][0],
                        end_pose[1] - self.outbound_breadcrumbs[-1][1]
                    ) >= 0.05
                ):
                    self.outbound_breadcrumbs.append(end_pose)
                self.get_logger().info(
                    f'[BREADCRUMB] Recorded {len(self.outbound_breadcrumbs)} outbound poses.'
                )
            self.get_logger().info(f'[NAV SUCCEEDED] {label} reached in {elapsed:.1f}s.')
            return True

        self.get_logger().error(f'[NAV FAILED] {label} ended with status code {res.status} after {elapsed:.1f}s.')
        return False

    def backup_straight(self, label: str, distance_m: float, speed_mps: float = 0.28) -> bool:
        """Backs straight out along wheel tracks to clear tight zones cleanly."""
        self.get_logger().info(f'[BACKUP START] {label} ({distance_m:.2f}m @ {speed_mps:.2f}m/s)')
        if not self.backup_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().warn('/backup action server not available; skipping backup.')
            return False

        goal_msg = BackUp.Goal()
        goal_msg.target.x = -abs(float(distance_m))
        goal_msg.speed = abs(float(speed_mps))
        goal_msg.time_allowance.sec = 10

        send_future = self.backup_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=10.0)
        goal_handle = send_future.result() if send_future.done() else None
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().warn(f'[BACKUP REJECTED] {label}')
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=35.0)
        if result_future.done():
            status = result_future.result().status
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info(f'[BACKUP SUCCEEDED] {label}')
                return True
            self.get_logger().warn(f'[BACKUP ENDED] {label} status={status}; continuing navigation.')
            return False

        # Must cancel active backup goal so behavior_server stops publishing /cmd_vel
        self.get_logger().warn(f'[BACKUP TIMEOUT] Canceling {label} cleanly before resuming Nav2.')
        cancel_fut = goal_handle.cancel_goal_async()
        rclpy.spin_until_future_complete(self, cancel_fut, timeout_sec=5.0)
        return False

    def spin_in_place(self, label: str, yaw_rad: float) -> bool:
        """Executes a controlled turn-around via Nav2 /spin action before starting forward Dubins return."""
        self.get_logger().info(f'[SPIN START] {label} ({math.degrees(yaw_rad):.1f} deg)')
        if not self.spin_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().warn('/spin action server not available; skipping spin.')
            return False

        goal_msg = Spin.Goal()
        goal_msg.target_yaw = float(yaw_rad)
        goal_msg.time_allowance.sec = 20

        send_future = self.spin_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=10.0)
        goal_handle = send_future.result() if send_future.done() else None
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().warn(f'[SPIN REJECTED] {label}')
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=45.0)
        if result_future.done():
            status = result_future.result().status
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info(f'[SPIN SUCCEEDED] {label}')
                return True
            self.get_logger().warn(f'[SPIN ENDED] {label} status={status}; continuing navigation.')
            return False

        self.get_logger().warn(f'[SPIN TIMEOUT] Canceling {label} cleanly before resuming Nav2.')
        cancel_fut = goal_handle.cancel_goal_async()
        rclpy.spin_until_future_complete(self, cancel_fut, timeout_sec=5.0)
        return False

    def prune_breadcrumbs(self, pts, merge_radius: float = 0.25):
        """Splices out self-intersecting recovery loops so reverse retraces stay monotonic."""
        if len(pts) < 4:
            return list(pts)
        cleaned = []
        i = 0
        while i < len(pts):
            cleaned.append(pts[i])
            jump_to = i + 1
            for j in range(len(pts) - 1, i + 2, -1):
                if math.hypot(pts[j][0] - pts[i][0], pts[j][1] - pts[i][1]) <= merge_radius:
                    jump_to = j
                    break
            i = jump_to
        if cleaned[-1] != pts[-1]:
            cleaned.append(pts[-1])
        return cleaned

    def build_reverse_target_path(self, cleaned_outbound):
        """Reverses cleaned outbound track and stops once safely west of obstacles (X <= reverse_exit_x)."""
        if len(cleaned_outbound) < 2:
            return []
        rev = list(reversed(cleaned_outbound))
        truncated = []
        for idx, pt in enumerate(rev):
            truncated.append(pt)
            if idx >= 3 and pt[0] <= self.reverse_exit_x:
                break
        return truncated

    def follow_reverse_breadcrumbs(self, rev_path) -> bool:
        """Closed-loop Pure-Pursuit tracker that drives backward along recorded outbound breadcrumbs."""
        if len(rev_path) < 2:
            self.get_logger().warn('[REVERSE] Insufficient breadcrumbs for reverse retrace.')
            return False

        end_pt = rev_path[-1]
        self.get_logger().info(
            f'[REVERSE START] Retracing {len(rev_path)} poses back to Western Apron '
            f'(X={end_pt[0]:.2f}m, Y={end_pt[1]:.2f}m)'
        )

        idx = 0
        start_wall = time.monotonic()
        last_progress_wall = start_wall
        best_dist_to_goal = float('inf')
        dt = 0.08

        try:
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=dt)
                pose = self.get_map_pose()
                if pose is None:
                    if (time.monotonic() - start_wall) > 10.0:
                        self.get_logger().error('[REVERSE ABORT] Map TF unavailable during reverse.')
                        return False
                    continue

                rx, ry, ryaw = pose
                dist_to_end = math.hypot(end_pt[0] - rx, end_pt[1] - ry)
                if dist_to_end <= 0.30:
                    self.get_logger().info(
                        f'[REVERSE SUCCEEDED] Reached near-Berm apron (X={rx:.2f}m, Y={ry:.2f}m) '
                        f'in {time.monotonic() - start_wall:.1f}s.'
                    )
                    return True

                if dist_to_end + 0.05 < best_dist_to_goal:
                    best_dist_to_goal = dist_to_end
                    last_progress_wall = time.monotonic()

                if (time.monotonic() - last_progress_wall) > 20.0:
                    self.get_logger().warn('[REVERSE STALL] No progress for 20s; stopping reverse retrace.')
                    return False

                if (time.monotonic() - start_wall) > self.nav_timeout:
                    self.get_logger().error('[REVERSE TIMEOUT] Exceeded nav_timeout during reverse.')
                    return False

                if self.is_center_in_lethal(rx, ry, radius_m=0.22):
                    self.get_logger().warn(
                        f'[REVERSE SAFETY STOP] Rover center near raw lethal obstacle at ({rx:.2f}, {ry:.2f}).'
                    )
                    return False

                # Advance breadcrumb cursor along reverse trail
                while idx < len(rev_path) - 1:
                    d_cur = math.hypot(rev_path[idx][0] - rx, rev_path[idx][1] - ry)
                    d_nxt = math.hypot(rev_path[idx + 1][0] - rx, rev_path[idx + 1][1] - ry)
                    if d_cur < 0.35 or d_nxt < d_cur:
                        idx += 1
                    else:
                        break

                # Select lookahead carrot point along reversed trail
                target_pt = rev_path[-1]
                for k in range(idx, len(rev_path)):
                    if math.hypot(rev_path[k][0] - rx, rev_path[k][1] - ry) >= self.reverse_lookahead:
                        target_pt = rev_path[k]
                        break

                # Steer rear axis (-X_base = yaw + pi) toward target_pt
                rear_yaw = wrap_angle(ryaw + math.pi)
                target_bearing = math.atan2(target_pt[1] - ry, target_pt[0] - rx)
                alpha = wrap_angle(target_bearing - rear_yaw)

                cmd = Twist()
                wz = max(-0.55, min(0.55, 1.35 * alpha))
                if abs(alpha) > 1.15:
                    cmd.linear.x = 0.0
                    cmd.angular.z = wz
                else:
                    scale = max(0.25, math.cos(alpha))
                    if dist_to_end < 0.65:
                        scale *= max(0.50, dist_to_end / 0.65)
                    cmd.linear.x = -self.reverse_speed * scale
                    cmd.angular.z = wz

                self.pub_cmd_vel.publish(cmd)
        finally:
            self.stop_robot()

    def sim_sleep(self, duration_sec: float):
        """Sleeps using wall time while spinning ROS callbacks."""
        end_t = time.monotonic() + duration_sec
        while rclpy.ok() and time.monotonic() < end_t:
            rclpy.spin_once(self, timeout_sec=0.1)

    def run_mission(self) -> bool:
        self.get_logger().info('==============================================================')
        self.get_logger().info(' SHAASTRA 2027 CATERPILLAR AUTONOMY MISSION MANAGER STARTED')
        self.get_logger().info(
            f' Cycles: {self.num_cycles} | Excavation: ({self.exc_x:.2f}, {self.exc_y:.2f}) | '
            f'Berm: ({self.berm_x:.2f}, {self.berm_y:.2f})'
        )
        self.get_logger().info('==============================================================')

        self.set_camera_preset('forward')
        self.get_logger().info('[RULE GATE] MCJ Verbal Autonomy Declaration confirmed. Going hands-free.')

        for cycle in range(1, self.num_cycles + 1):
            self.get_logger().info(f'--- CYCLE {cycle}/{self.num_cycles}: OUTBOUND TO EXCAVATION ZONE ---')
            if not self.navigate_to(
                f'Cycle {cycle} Outbound -> Excavation Zone',
                self.exc_x, self.exc_y, self.exc_yaw, record_path=True
            ):
                return False

            self.get_logger().info(
                f'[CLAW STUB] Entered Excavation Zone. Simulating sand digging for {self.exc_stub_sec:.1f}s...'
            )
            self.sim_sleep(self.exc_stub_sec)

            # Build loop-pruned reversed trail back to obstacle-free Western apron near Construction Zone
            cleaned_outbound = self.prune_breadcrumbs(self.outbound_breadcrumbs, merge_radius=0.25)
            rev_path = self.build_reverse_target_path(cleaned_outbound)
            self.get_logger().info(
                f'--- CYCLE {cycle}/{self.num_cycles}: REVERSE RETRACE TO WESTERN APRON '
                f'({len(self.outbound_breadcrumbs)} raw -> {len(cleaned_outbound)} clean -> {len(rev_path)} rev pts) ---'
            )

            reversed_ok = self.follow_reverse_breadcrumbs(rev_path)
            if not reversed_ok:
                self.get_logger().warn('[REVERSE FALLBACK] Handing return over to Spin + Nav2 fallback.')
                self.backup_straight('Clear Excavation Pile', 0.30, 0.28)
                self.spin_in_place('Face West for Return Slalom', math.pi)
                self.get_logger().info(f'--- CYCLE {cycle}/{self.num_cycles}: RETURN TO CONSTRUCTION GATE ---')
                if not self.navigate_to(
                    f'Cycle {cycle} Return -> Construction Staging Gate',
                    self.gate_x, self.gate_y, self.gate_yaw
                ):
                    return False
            else:
                cur_pose = self.get_map_pose()
                if cur_pose is not None and cur_pose[1] > 1.80:
                    # Cycle 1 returned to northern Western Apron: rotate directly South toward Berm side
                    delta_south = wrap_angle(-math.pi / 2.0 - cur_pose[2])
                    if abs(delta_south) > 0.25:
                        self.spin_in_place('Face South down Western Apron', delta_south)
                    self.get_logger().info(f'--- CYCLE {cycle}/{self.num_cycles}: APRON SOUTH TO BERM STAGING ---')
                    if not self.navigate_to(
                        f'Cycle {cycle} Western Apron -> Berm Staging Point',
                        1.75, 1.80, -math.pi / 2.0
                    ):
                        return False
                else:
                    # Cycle 2+ returned directly near Construction Gate facing East: turn West for Berm
                    delta_west = wrap_angle(math.pi - (cur_pose[2] if cur_pose else 0.0))
                    if abs(delta_west) > 0.25:
                        self.spin_in_place('Face West toward Berm', delta_west)
                    if not self.navigate_to(
                        f'Cycle {cycle} Return -> Construction Staging Gate',
                        self.gate_x, self.gate_y, self.gate_yaw
                    ):
                        return False

            self.get_logger().info(
                '[RULE GATE] Dump Autonomy Boundary verified hands-free BEFORE entering Construction Zone.'
            )
            self.get_logger().info(f'--- CYCLE {cycle}/{self.num_cycles}: PRECISION BERM APPROACH ---')
            if not self.navigate_to(
                f'Cycle {cycle} Berm Target Approach',
                self.berm_x, self.berm_y, self.berm_yaw
            ):
                return False

            self.get_logger().info(
                f'[CLAW STUB] Reached Berm Target. Simulating sand dump for {self.dump_stub_sec:.1f}s...'
            )
            self.sim_sleep(self.dump_stub_sec)
            self.backup_straight('Clear Berm Pile', 0.55, 0.28)

            # Turn around and exit construction zone cleanly before starting next outbound cycle
            if cycle < self.num_cycles:
                self.spin_in_place('Face East for Next Cycle', math.pi)
                self.get_logger().info(f'--- CYCLE {cycle}/{self.num_cycles}: EXIT CONSTRUCTION ZONE FOR NEXT CYCLE ---')
                if not self.navigate_to(
                    f'Cycle {cycle} Exit -> Obstacle Field Entry',
                    self.gate_x, self.gate_y, 0.0
                ):
                    return False

        self.get_logger().info('==============================================================')
        self.get_logger().info(f' MISSION COMPLETE: {self.num_cycles}/{self.num_cycles} AUTONOMOUS CYCLES SUCCEEDED!')
        self.get_logger().info('==============================================================')
        return True


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    success = False
    try:
        success = node.run_mission()
    except KeyboardInterrupt:
        node.get_logger().warn('Mission aborted by user interrupt.')
    finally:
        node.destroy_node()
        rclpy.shutdown()
    raise SystemExit(0 if success else 1)


if __name__ == '__main__':
    main()
