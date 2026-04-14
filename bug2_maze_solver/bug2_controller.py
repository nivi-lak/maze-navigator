#!/usr/bin/env python3
"""
Bug2 Maze-Solving Algorithm - ROS2 Python Implementation
=========================================================
Robot navigates from start to a fixed goal using the Bug2 algorithm.

State Machine:
  GO_TO_GOAL  -> Move straight toward goal; switch to WALL_FOLLOW on obstacle
  WALL_FOLLOW -> Follow left wall until back on the start-goal line
  RECOVERY    -> Rotate in place if stuck; return to GO_TO_GOAL

Subscriptions : /scan  (sensor_msgs/LaserScan)
                /odom  (nav_msgs/Odometry)
Publications  : /cmd_vel (geometry_msgs/Twist)
"""

import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf_transformations import euler_from_quaternion


# ---------------------------------------------------------------------------
# Tuneable parameters  (edit here or expose as ROS parameters)
# ---------------------------------------------------------------------------
GOAL_X = 5.0          # [m]  target x-coordinate
GOAL_Y = 0.0          # [m]  target y-coordinate

OBSTACLE_DIST   = 0.50  # [m]  front-clear threshold → trigger wall follow
WALL_DIST       = 0.40  # [m]  desired wall-following distance (left side)
GOAL_TOLERANCE  = 0.25  # [m]  distance to goal at which we stop
LINE_TOLERANCE  = 0.30  # [m]  how close to start-goal line triggers GTG switch
STUCK_TIMEOUT   = 6.0   # [s]  no progress within this window → RECOVERY
STUCK_MIN_DIST  = 0.05  # [m]  minimum travel to NOT be considered stuck

LINEAR_SPEED    = 0.18  # [m/s]
ROTATE_SPEED    = 0.45  # [rad/s]
WALL_FWD_SPEED  = 0.14  # [m/s]  slower while wall-following

ANGLE_TOL       = 0.08  # [rad] heading tolerance before moving forward
CONTROL_HZ      = 10.0  # [Hz]  main loop rate


class State:
    GO_TO_GOAL  = "GO_TO_GOAL"
    WALL_FOLLOW = "WALL_FOLLOW"
    RECOVERY    = "RECOVERY"


class Bug2Controller(Node):
    """ROS2 node implementing the Bug2 obstacle-avoidance algorithm."""

    def __init__(self):
        super().__init__("bug2_controller")

        # ── Publishers / Subscribers ─────────────────────────────────────
        self.cmd_pub = self.create_publisher(TwistStamped, "/cmd_vel", 10)
        self.create_subscription(LaserScan,  "/scan",  self._scan_cb,  10)
        self.create_subscription(Odometry,   "/odom",  self._odom_cb,  10)

        # ── Robot state ──────────────────────────────────────────────────
        self.x   = 0.0
        self.y   = 0.0
        self.yaw = 0.0          # [rad]

        # ── Laser regions (populated in _scan_cb) ───────────────────────
        self.regions = {
            "front": float("inf"),
            "left":  float("inf"),
            "right": float("inf"),
        }

        # ── Bug2 bookkeeping ─────────────────────────────────────────────
        self.state = State.GO_TO_GOAL
        self.start_x = 0.0
        self.start_y = 0.0
        self.goal_x  = GOAL_X
        self.goal_y  = GOAL_Y

        # Start-to-goal line coefficients  ax + by + c = 0
        self._update_m_line()

        # Progress tracking (for stuck detection)
        self.last_progress_time = self._get_time()
        self.last_progress_pos  = (0.0, 0.0)

        # Analytics counters
        self.obstacle_encounters = 0
        self.total_distance      = 0.0
        self._prev_pos           = (0.0, 0.0)

        # Flag: only switch GTG→WF once per obstacle encounter
        self._wall_follow_entry_pos = None
        self._left_m_line = False
        self.hit_point_distance = float('inf')

        # ── Main control timer ───────────────────────────────────────────
        self.create_timer(1.0 / CONTROL_HZ, self._control_loop)

        self.get_logger().info(
            f"Bug2 controller started. Goal: ({self.goal_x}, {self.goal_y})"
        )

    # ====================================================================
    # Callbacks
    # ====================================================================

    def _odom_cb(self, msg: Odometry):
        """Extract x, y, yaw from odometry."""
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        _, _, yaw = euler_from_quaternion([ori.x, ori.y, ori.z, ori.w])

        # Accumulate total distance traveled
        dx = pos.x - self._prev_pos[0]
        dy = pos.y - self._prev_pos[1]
        self.total_distance += math.hypot(dx, dy)
        self._prev_pos = (pos.x, pos.y)

        self.x   = pos.x
        self.y   = pos.y
        self.yaw = yaw

    def _scan_cb(self, msg: LaserScan):
        """Collapse 360° LaserScan into front / left / right regions."""
        ranges = msg.ranges
        n = len(ranges)

        def safe_min(indices):
            vals = [ranges[i] for i in indices
                    if 0 < ranges[i] < msg.range_max]
            return min(vals) if vals else float("inf")

        # Indices for a 360-beam scan (adjust if your lidar has fewer rays)
        # front : ±30°  → last 30 + first 30 beams
        # left  : 60°–120° (left side)
        # right : 240°–300° (right side)
        front_idx  = list(range(0, n * 30 // 360)) + \
                     list(range(n - n * 30 // 360, n))
        left_idx   = list(range(n * 60 // 360,  n * 120 // 360))
        right_idx  = list(range(n * 240 // 360, n * 300 // 360))

        self.regions = {
            "front": safe_min(front_idx),
            "left":  safe_min(left_idx),
            "right": safe_min(right_idx),
        }

    # ====================================================================
    # Main control loop
    # ====================================================================

    def _control_loop(self):
        dist_to_goal = math.hypot(self.goal_x - self.x,
                                   self.goal_y - self.y)

        # ── Goal reached? ────────────────────────────────────────────────
        if dist_to_goal < GOAL_TOLERANCE:
            self._publish_vel(0.0, 0.0)
            self.get_logger().info(
                f"🏁 GOAL REACHED! "
                f"Distance traveled: {self.total_distance:.2f} m | "
                f"Obstacle encounters: {self.obstacle_encounters}"
            )
            self.destroy_timer(self._timers[0])   # stop the loop
            return

        # ── Stuck detection (runs regardless of state) ──────────────────
        if self._is_stuck():
            self._transition(State.RECOVERY)

        # ── Dispatch to active state ─────────────────────────────────────
        if   self.state == State.GO_TO_GOAL:  self._go_to_goal()
        elif self.state == State.WALL_FOLLOW:  self._wall_follow()
        elif self.state == State.RECOVERY:     self._recovery()

    # ====================================================================
    # State: GO_TO_GOAL
    # ====================================================================

    def _go_to_goal(self):
        """
        Align heading toward goal, then drive forward.
        If obstacle detected in front → switch to WALL_FOLLOW.
        """
        angle_to_goal = self._angle_to_goal()
        angle_err     = self._normalize_angle(angle_to_goal - self.yaw)

        if self.regions["front"] < OBSTACLE_DIST and abs(angle_err) < 0.3:
            self.obstacle_encounters += 1
            self._wall_follow_entry_pos = (self.x, self.y)
            self._transition(State.WALL_FOLLOW)
            return

        if abs(angle_err) > ANGLE_TOL:
            # Rotate in place toward goal
            spin = ROTATE_SPEED if angle_err > 0 else -ROTATE_SPEED
            self._publish_vel(0.0, spin)
        else:
            # Aligned → drive forward
            self._publish_vel(LINEAR_SPEED, 0.0)

    # ====================================================================
    # State: WALL_FOLLOW  (left-hand rule)
    # ====================================================================

    def _wall_follow(self):
        """
        Keep a wall on the left side (P-controller).
        Switch back to GO_TO_GOAL when the robot crosses the M-line
        at a point closer to the goal than the wall-hit point.
        """
        dist_to_m_line = self._distance_to_m_line()
        dist_to_goal   = math.hypot(self.goal_x - self.x, self.goal_y - self.y)

        # ── Bug2 leave condition ─────────────────────────────────────────
        on_m_line = dist_to_m_line < 0.05
        closer    = dist_to_goal < self.hit_point_distance
        
        # Don't switch immediately on entry (add a short travel guard)
        entry_pos = self._wall_follow_entry_pos or (self.start_x, self.start_y)
        traveled_enough = math.hypot(self.x - entry_pos[0],
                                     self.y - entry_pos[1]) > 0.10

        # ── Left-hand wall following logic (Proportional Control) ───────
        front = self.regions["front"]
        left  = self.regions["left"]

        # Hysteresis: only leave wall if front is clear (>0.7)
        if on_m_line and closer and traveled_enough and front > 0.7:
            self._publish_vel(0.0, 0.0)
            time.sleep(0.2)
            self._transition(State.GO_TO_GOAL)
            return

        if front < OBSTACLE_DIST:
            # turn right to keep wall on left, never go to zero linear
            self._publish_vel(0.12, -ROTATE_SPEED)
        else:
            # P-controller for smoother logic
            error = left - WALL_DIST  # Positive = too far, Negative = too close
            
            # If too far (error > 0), turn left (positive angular velocity)
            angular = 0.8 * error
            
            # Clamp angular velocity to prevent wobble
            angular = max(min(angular, 0.5), -0.5)
            
            self._publish_vel(WALL_FWD_SPEED, angular)

    # ====================================================================
    # State: RECOVERY
    # ====================================================================

    def _recovery(self):
        """Rotate in place for ~2 s, then return to GO_TO_GOAL."""
        if not hasattr(self, "_recovery_start"):
            self._recovery_start = self._get_time()
            self.get_logger().warn("🔄 RECOVERY: rotating in place...")

        self._publish_vel(0.0, ROTATE_SPEED)

        if self._get_time() - self._recovery_start > 2.0:
            del self._recovery_start
            # Reset stuck timer so we don't immediately re-enter RECOVERY
            self.last_progress_time = self._get_time()
            self.last_progress_pos  = (self.x, self.y)
            self._transition(State.GO_TO_GOAL)

    # ====================================================================
    # Helper utilities
    # ====================================================================

    def _get_time(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _transition(self, new_state: str):
        if new_state != self.state:
            self.get_logger().info(
                f"[STATE] {self.state} → {new_state}  "
                f"| pos=({self.x:.2f},{self.y:.2f})"
            )
            self.state = new_state
            if new_state == State.WALL_FOLLOW:
                self._left_m_line = False
                self.hit_point_distance = math.hypot(self.goal_x - self.x, self.goal_y - self.y)

    def _publish_vel(self, linear: float, angular: float):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x  = linear
        msg.twist.angular.z = angular
        self.cmd_pub.publish(msg)

    def _angle_to_goal(self) -> float:
        return math.atan2(self.goal_y - self.y, self.goal_x - self.x)

    @staticmethod
    def _normalize_angle(angle: float) -> float:
        """Wrap angle to [-π, π]."""
        while angle >  math.pi: angle -= 2 * math.pi
        while angle < -math.pi: angle += 2 * math.pi
        return angle

    def _update_m_line(self):
        """
        Compute coefficients of the M-line (start → goal).
        Line equation: a*x + b*y + c = 0
        """
        dx = self.goal_x - self.start_x
        dy = self.goal_y - self.start_y
        # Normal form: dy*x - dx*y + (dx*start_y - dy*start_x) = 0
        self._ml_a = dy
        self._ml_b = -dx
        self._ml_c = dx * self.start_y - dy * self.start_x
        denom = math.hypot(self._ml_a, self._ml_b)
        self._ml_denom = denom if denom > 1e-6 else 1e-6

    def _distance_to_m_line(self) -> float:
        """Perpendicular distance from current position to the M-line."""
        return abs(self._ml_a * self.x +
                   self._ml_b * self.y +
                   self._ml_c) / self._ml_denom

    def _is_stuck(self) -> bool:
        """Return True if robot hasn't moved STUCK_MIN_DIST in STUCK_TIMEOUT s."""
        if self.state == State.RECOVERY:
            return False    # don't re-trigger during recovery
        moved = math.hypot(self.x - self.last_progress_pos[0],
                           self.y - self.last_progress_pos[1])
        if moved > STUCK_MIN_DIST:
            self.last_progress_time = self._get_time()
            self.last_progress_pos  = (self.x, self.y)
            return False
        return (self._get_time() - self.last_progress_time) > STUCK_TIMEOUT


# ============================================================================
# Entry point
# ============================================================================

def main(args=None):
    rclpy.init(args=args)
    node = Bug2Controller()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node._publish_vel(0.0, 0.0)   # stop robot on exit
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
