import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32
from firefighter_sim.fire_vision import yaw_from_quat, quat_from_yaw, wrap


class FakeDroneNode(Node):
    def __init__(self):
        super().__init__("fake_drone")
        self.declare_parameter("speed", 2.0)
        self.declare_parameter("yaw_rate", 1.2)
        # Acima deste erro de orientacao (rad) o drone roda no sitio
        # e so sobe/desce, sem avancar na horizontal
        self.declare_parameter("yaw_tolerance", 0.35)
        self.declare_parameter("frame_id", "uav1/fixed_origin")
        self.speed = float(self.get_parameter("speed").value)
        self.yaw_rate = float(self.get_parameter("yaw_rate").value)
        self.yaw_tol = float(self.get_parameter("yaw_tolerance").value)
        self.frame_id = str(self.get_parameter("frame_id").value)

        self.pos = [0.0, 0.0, 1.5]
        self.yaw = 0.0
        self.target = None
        self.target_yaw = 0.0
        self.dt = 0.05

        self.create_subscription(
            PoseStamped, "/uav1/mission/target_pose", self.goal_cb, 10)
        # A missao pode pedir outra velocidade (ex.: mais rapido para o fogo)
        self.create_subscription(
            Float32, "/uav1/mission/speed", self.speed_cb, 10)
        self.pub = self.create_publisher(
            Odometry, "/uav1/estimation_manager/odom_main", 10)
        self.create_timer(self.dt, self.step)
        self.get_logger().info(f"FakeDrone ativo ({self.speed} m/s).")

    def speed_cb(self, msg):
        speed = max(0.1, float(msg.data))
        if abs(speed - self.speed) > 1e-3:
            self.get_logger().info(f"Velocidade: {speed:.1f} m/s")
        self.speed = speed

    def goal_cb(self, msg):
        p = msg.pose.position
        self.target = [p.x, p.y, p.z]
        self.target_yaw = yaw_from_quat(msg.pose.orientation)

    def step(self):
        if self.target is not None:
            diff = wrap(self.target_yaw - self.yaw)

            d = [t - p for t, p in zip(self.target, self.pos)]
            if abs(diff) > self.yaw_tol:
                d[0] = 0.0
                d[1] = 0.0
            dist = math.sqrt(sum(c * c for c in d))
            if dist > 1e-6:
                k = min(1.0, self.speed * self.dt / dist)
                self.pos = [p + c * k for p, c in zip(self.pos, d)]

            lim = self.yaw_rate * self.dt
            self.yaw = wrap(self.yaw + max(-lim, min(lim, diff)))

        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = self.frame_id
        odom.child_frame_id = "uav1/base_link"
        odom.pose.pose.position.x = self.pos[0]
        odom.pose.pose.position.y = self.pos[1]
        odom.pose.pose.position.z = self.pos[2]
        qx, qy, qz, qw = quat_from_yaw(self.yaw)
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        self.pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = FakeDroneNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()