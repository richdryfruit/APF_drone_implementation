import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
import math
import random


class APFController(Node):
    def __init__(self):
        super().__init__('apf_controller')

        # Gains — ka must dominate kr so the robot is always pulled
        # toward goal and the resultant vector stays stable
        self.ka      = 2.5   # was 1.0 — stronger attraction
        self.kr      = 1.0   # was 2.0 — weaker repulsion
        self.k_theta = 1.5   # Angular gain
        self.g_star  = 1.5   # Obstacle influence radius (m)
        self.epsilon = 0.05  # Small angle offset (disabled near goal)

        # Goal position from ROS2 parameters
        self.declare_parameter('goal_x', 6.0)
        self.declare_parameter('goal_y', 6.0)
        self.goal_x = self.get_parameter('goal_x').value
        self.goal_y = self.get_parameter('goal_y').value

        # State
        self.curr_x        = 0.0
        self.curr_y        = 0.0
        self.curr_theta    = 0.0
        self.lidar_data    = []
        self.odom_received = False
        self.goal_reached  = False

        # ── Local minimum escape ──────────────────────────────────────
        self.prev_x          = 0.0
        self.prev_y          = 0.0
        self.stuck_counter   = 0
        self.escape_counter  = 0
        self.escape_angular  = 0.0

        self.STUCK_THRESHOLD = 60
        self.ESCAPE_DURATION = 40
        self.STUCK_DIST      = 0.10
        # ─────────────────────────────────────────────────────────────

        # ROS2 pub/sub
        self.odom_sub = self.create_subscription(Odometry,  '/odom', self.odom_callback, 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.vel_pub  = self.create_publisher(Twist, '/cmd_vel', 10)

        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info(f'APF Node started. Goal: ({self.goal_x}, {self.goal_y})')

    # ------------------------------------------------------------------ #
    def odom_callback(self, msg):
        self.curr_x = msg.pose.pose.position.x
        self.curr_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.curr_theta = math.atan2(siny_cosp, cosy_cosp)
        self.odom_received = True

    def scan_callback(self, msg):
        self.lidar_data = []
        for i, r in enumerate(msg.ranges):
            if msg.range_min < r < msg.range_max and \
               not math.isinf(r) and not math.isnan(r):
                alpha = msg.angle_min + i * msg.angle_increment
                self.lidar_data.append((r, alpha))

    # ------------------------------------------------------------------ #
    def control_loop(self):
        if not self.odom_received:
            return

        if self.goal_reached:
            self.vel_pub.publish(Twist())
            return

        dx = self.goal_x - self.curr_x
        dy = self.goal_y - self.curr_y
        dist_to_goal = math.sqrt(dx**2 + dy**2)

        # ---- Goal reached ----
        if dist_to_goal < 0.3:
            self.goal_reached = True
            self.vel_pub.publish(Twist())
            self.get_logger().info('Target reached! Stopping.')
            return

        # ── Escape manoeuvre ──────────────────────────────────────────
        if self.escape_counter > 0:
            self.escape_counter -= 1
            cmd = Twist()
            cmd.linear.x  = 0.3
            cmd.angular.z = self.escape_angular
            self.vel_pub.publish(cmd)
            self.prev_x = self.curr_x
            self.prev_y = self.curr_y
            self.stuck_counter = 0
            return

        # ── Stuck detection ───────────────────────────────────────────
        self.stuck_counter += 1
        if self.stuck_counter >= self.STUCK_THRESHOLD:
            dist_moved = math.sqrt(
                (self.curr_x - self.prev_x)**2 +
                (self.curr_y - self.prev_y)**2
            )
            self.stuck_counter = 0
            self.prev_x = self.curr_x
            self.prev_y = self.curr_y
            if dist_moved < self.STUCK_DIST:
                self.escape_angular = random.choice([-1.5, 1.5])
                self.escape_counter = self.ESCAPE_DURATION
                self.get_logger().warn(
                    f'Stuck detected! Escaping with angular={self.escape_angular:.1f}'
                )
                return

        # ---- Attractive force ----
        fx_att = self.ka * dx
        fy_att = self.ka * dy

        # ---- Repulsive force ----
        fx_rep = 0.0
        fy_rep = 0.0
        for g, alpha in self.lidar_data:
            if g <= self.g_star:
                rep_mag = self.kr * (1.0/g - 1.0/self.g_star) / (g**2)
                gamma   = self.curr_theta + alpha
                fx_rep -= rep_mag * math.cos(gamma)
                fy_rep -= rep_mag * math.sin(gamma)

        # ---- Resultant ----
        fx_total = fx_att + fx_rep
        fy_total = fy_att + fy_rep

        theta_d     = math.atan2(fy_total, fx_total)
        f_intensity = math.sqrt(fx_total**2 + fy_total**2)

        # ---- Angular velocity with quadrant-wrap handling ----
        diff = theta_d - self.curr_theta
        if   theta_d < -math.pi/2 and self.curr_theta >  math.pi/2:
            theta_dot_s = self.k_theta * (diff + 2 * math.pi)
        elif theta_d >  math.pi/2 and self.curr_theta < -math.pi/2:
            theta_dot_s = self.k_theta * (diff - 2 * math.pi)
        else:
            theta_dot_s = self.k_theta * diff

        # ---- Command ----
        cmd = Twist()

        # Proportional braking near goal, full speed elsewhere
        cmd.linear.x = min(f_intensity, dist_to_goal * 2.0, 2.5)

        # Disable epsilon near goal to stop spinning
        epsilon = 0.0 if dist_to_goal < 1.5 else self.epsilon
        cmd.angular.z = theta_dot_s + epsilon

        # Only stop forward motion for very large heading errors (> 120 deg)
        # Widened from 60 deg — prevents constant braking from repulsion noise
        if abs(diff) > 2 * math.pi / 3:
            cmd.linear.x = 0.0

        self.vel_pub.publish(cmd)


# ---------------------------------------------------------------------- #
def main(args=None):
    rclpy.init(args=args)
    node = APFController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
