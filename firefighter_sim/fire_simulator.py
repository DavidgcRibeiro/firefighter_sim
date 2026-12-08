import math
import random
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32


class FireSimulatorNode(Node):
    def __init__(self):
        super().__init__("fire_simulator")

        # Parametros configuraveis do foco de incendio e do raio de extincao
        self.declare_parameter("random_spawn", True)
        self.declare_parameter("fire_x", 5.0)
        self.declare_parameter("fire_y", 2.0)
        self.declare_parameter("fire_z", 0.0)
        self.declare_parameter("spawn_min_x", -8.0)
        self.declare_parameter("spawn_max_x", 8.0)
        self.declare_parameter("spawn_min_y", -8.0)
        self.declare_parameter("spawn_max_y", 8.0)
        self.declare_parameter("min_dist_from_base", 3.0)
        self.declare_parameter("initial_intensity", 100.0)
        # Raio horizontal em que o agente extintor atinge o fogo (m)
        self.declare_parameter("extinguish_radius", 2.5)
        # Altura maxima acima do fogo a partir da qual ainda consegue apagar (m)
        self.declare_parameter("extinguish_height", 40.0)
        self.declare_parameter("extinguish_rate", 15.0)  # % por segundo dentro do raio
        # Crescimento do fogo: nasce pequeno e vai aumentando ate max_size
        self.declare_parameter("spawn_delay", 7.0)    # s ate o fogo aparecer
        self.declare_parameter("initial_size", 0.5)   # raio inicial (m)
        self.declare_parameter("growth_rate", 0.1)    # m/s
        self.declare_parameter("max_size", 10.0)      # raio maximo (m)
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
        self.extinguish_height = float(self.get_parameter("extinguish_height").value)
        self.extinguish_rate = float(self.get_parameter("extinguish_rate").value)
        self.spawn_delay = float(self.get_parameter("spawn_delay").value)
        self.start_time = self.get_clock().now()
        self.spawned = False
        self.size = float(self.get_parameter("initial_size").value)
        self.growth_rate = float(self.get_parameter("growth_rate").value)
        self.max_size = float(self.get_parameter("max_size").value)
        drone_pose_topic = str(self.get_parameter("drone_pose_topic").value)

        self.drone_pos = None
        self.extinguishing = False
        self.dt = 0.2  # 5 Hz

        self.fire_pos_pub = self.create_publisher(Point, "/fire/position", 10)
        self.fire_intensity_pub = self.create_publisher(Float32, "/fire/intensity", 10)
        self.fire_size_pub = self.create_publisher(Float32, "/fire/size", 10)
        self.extinguishing_pub = self.create_publisher(Bool, "/fire/extinguishing", 10)

        self.create_subscription(Odometry, drone_pose_topic, self.drone_pose_cb, 10)

        self.timer = self.create_timer(self.dt, self.step)
        self.get_logger().info(
            f"FireSimulator ativo em ({self.fire_x:.2f}, {self.fire_y:.2f}, {self.fire_z:.2f}) "
            f"com intensidade inicial {self.intensity:.1f}%, raio inicial {self.size:.2f} m, "
            f"crescimento {self.growth_rate:.2f} m/s (random_spawn={random_spawn})"
        )

    def _sample_fire_xy(self, min_x, max_x, min_y, max_y, min_dist_from_base):
        for _ in range(200):
            x = random.uniform(min_x, max_x)
            y = random.uniform(min_y, max_y)
            if math.hypot(x, y) >= min_dist_from_base:
                return x, y
        return random.uniform(min_x, max_x), random.uniform(min_y, max_y)

    def drone_pose_cb(self, msg: Odometry):
        self.drone_pos = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            msg.pose.pose.position.z,
        )

    def step(self):
        # Antes de spawn_delay segundos o fogo ainda nao existe: nao publica
        # nada, por isso sensor, markers e missao nao o veem, e nao cresce
        if not self.spawned:
            elapsed = (self.get_clock().now() - self.start_time).nanoseconds * 1e-9
            if elapsed < self.spawn_delay:
                return
            self.spawned = True
            self.get_logger().info(
                f"Fogo a nascer em ({self.fire_x:.2f}, {self.fire_y:.2f}).")

        # O drone apaga por cima do fogo: dentro do raio horizontal e abaixo
        # da altura maxima do agente extintor
        in_range = False
        if self.drone_pos is not None and self.intensity > 0.0:
            dx = self.drone_pos[0] - self.fire_x
            dy = self.drone_pos[1] - self.fire_y
            dz = self.drone_pos[2] - self.fire_z
            dxy = math.hypot(dx, dy)
            in_range = (dxy <= self.extinguish_radius
                        and dz <= self.extinguish_height)

        if in_range:
            self.intensity = max(
                0.0, self.intensity - self.extinguish_rate * self.dt
            )
        elif self.intensity > 0.0:
            # O fogo so cresce enquanto nao estiver a ser combatido
            self.size = min(self.max_size, self.size + self.growth_rate * self.dt)

        self.extinguishing = in_range

        pos_msg = Point()
        pos_msg.x = float(self.fire_x)
        pos_msg.y = float(self.fire_y)
        pos_msg.z = float(self.fire_z)
        self.fire_pos_pub.publish(pos_msg)

        intensity_msg = Float32()
        intensity_msg.data = float(self.intensity)
        self.fire_intensity_pub.publish(intensity_msg)

        size_msg = Float32()
        size_msg.data = float(self.size)
        self.fire_size_pub.publish(size_msg)

        self.extinguishing_pub.publish(Bool(data=bool(self.extinguishing)))

        status = "EXTINTO" if self.intensity <= 0.0 else f"{self.intensity:.1f}%"
        self.get_logger().info(
            f"Foco ({self.fire_x:.2f}, {self.fire_y:.2f}) -> {status}, "
            f"raio={self.size:.2f} m",
            throttle_duration_sec=1.0,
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
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()