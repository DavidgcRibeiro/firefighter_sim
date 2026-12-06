import math
import random
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32


class FireSimulatorNode(Node):
    def __init__(self):
        super().__init__("fire_simulator")

        # Parâmetros configuráveis do foco de incêndio e do raio de extinção
        self.declare_parameter("random_spawn", True)
        self.declare_parameter("fire_x", 5.0)
        self.declare_parameter("fire_y", 2.0)
        self.declare_parameter("fire_z", 0.0)
        self.declare_parameter("spawn_min_x", -10.0)
        self.declare_parameter("spawn_max_x", 10.0)
        self.declare_parameter("spawn_min_y", -10.0)
        self.declare_parameter("spawn_max_y", 10.0)
        self.declare_parameter("min_dist_from_base", 3.0)
        self.declare_parameter("initial_intensity", 100.0)
        self.declare_parameter("extinguish_radius", 2.5)
        self.declare_parameter("extinguish_rate", 15.0)  # % por segundo dentro do raio
        self.declare_parameter(
            "drone_pose_topic", "/uav1/estimation_manager/odom_main"
        )

        random_spawn = bool(self.get_parameter("random_spawn").value)
        base_x = float(self.get_parameter("fire_x").value)
        base_y = float(self.get_parameter("fire_y").value)
        self.fire_z = float(self.get_parameter("fire_z").value)
        min_x = float(self.get_parameter("spawn_min_x").value)
        max_x = float(self.get_parameter("spawn_max_x").value)
        min_y = float(self.get_parameter("spawn_min_y").value)
        max_y = float(self.get_parameter("spawn_max_y").value)
        min_dist = float(self.get_parameter("min_dist_from_base").value)

        if random_spawn:
            self.fire_x, self.fire_y = self._sample_fire_xy(
                min_x, max_x, min_y, max_y, min_dist
            )
        else:
            self.fire_x, self.fire_y = base_x, base_y

        self.intensity = float(self.get_parameter("initial_intensity").value)
        self.extinguish_radius = float(self.get_parameter("extinguish_radius").value)
        self.extinguish_rate = float(self.get_parameter("extinguish_rate").value)
        drone_pose_topic = str(self.get_parameter("drone_pose_topic").value)

        self.drone_pos = None
        self.dt = 0.2  # 5 Hz

        # Publicadores do foco de incêndio e da intensidade restante
        self.fire_pos_pub = self.create_publisher(Point, "/fire/position", 10)
        self.fire_intensity_pub = self.create_publisher(Float32, "/fire/intensity", 10)

        # Subscrição da odometria do drone para simular extinção por proximidade
        self.create_subscription(Odometry, drone_pose_topic, self.drone_pose_cb, 10)

        self.timer = self.create_timer(self.dt, self.step)
        self.get_logger().info(
            f"FireSimulator ativo em ({self.fire_x:.2f}, {self.fire_y:.2f}, {self.fire_z:.2f}) "
            f"com intensidade inicial {self.intensity:.1f}% (random_spawn={random_spawn})"
        )

    def _sample_fire_xy(self, min_x, max_x, min_y, max_y, min_dist_from_base):
        # Tenta várias amostras válidas fora do raio de exclusão à volta de (0, 0)
        for _ in range(200):
            x = random.uniform(min_x, max_x)
            y = random.uniform(min_y, max_y)
            if math.hypot(x, y) >= min_dist_from_base:
                return x, y

        # Fallback caso a caixa seja toda mais pequena que min_dist_from_base
        return random.uniform(min_x, max_x), random.uniform(min_y, max_y)

    def drone_pose_cb(self, msg: Odometry):
        self.drone_pos = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            msg.pose.pose.position.z,
        )

    def step(self):
        # Se houver posição do drone, calcula distância horizontal até ao foco de incêndio
        if self.drone_pos is not None and self.intensity > 0.0:
            dx = self.drone_pos[0] - self.fire_x
            dy = self.drone_pos[1] - self.fire_y
            dist_xy = math.hypot(dx, dy)

            if dist_xy <= self.extinguish_radius:
                self.intensity = max(
                    0.0, self.intensity - self.extinguish_rate * self.dt
                )

        pos_msg = Point()
        pos_msg.x = float(self.fire_x)
        pos_msg.y = float(self.fire_y)
        pos_msg.z = float(self.fire_z)
        self.fire_pos_pub.publish(pos_msg)

        intensity_msg = Float32()
        intensity_msg.data = float(self.intensity)
        self.fire_intensity_pub.publish(intensity_msg)

        status = "EXTINTO" if self.intensity <= 0.0 else f"{self.intensity:.1f}%"
        self.get_logger().info(
            f"Foco ({self.fire_x:.2f}, {self.fire_y:.2f}) -> {status}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = FireSimulatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()