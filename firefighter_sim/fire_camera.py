import math
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point
from sensor_msgs.msg import Image
from std_msgs.msg import Float32
from firefighter_sim.forest_markers import TREES


class FireCameraNode(Node):
    """Camara virtual a apontar para baixo (imagem sintetica)."""

    def __init__(self):
        super().__init__("fire_camera")
        self.declare_parameter("fov_half_deg", 35.0)
        self.declare_parameter("size", 256)
        self.fov = math.radians(float(self.get_parameter("fov_half_deg").value))
        self.n = int(self.get_parameter("size").value)

        lin = np.linspace(-1.0, 1.0, self.n)
        self.U, self.V = np.meshgrid(lin, lin)
        self.ring = np.abs(np.hypot(self.U, self.V) - 1.0) < 0.012
        c = self.n // 2
        self.cross = np.zeros((self.n, self.n), dtype=bool)
        self.cross[c - 1:c + 2, c - 8:c + 9] = True
        self.cross[c - 8:c + 9, c - 1:c + 2] = True

        self.drone_pos = None
        self.fire_pos = None
        self.fire_intensity = 0.0
        self.t = 0.0

        self.create_subscription(
            Odometry, "/uav1/estimation_manager/odom_main", self.odom_cb, 10)
        self.create_subscription(Point, "/fire/position", self.fire_pos_cb, 10)
        self.create_subscription(Float32, "/fire/intensity", self.fire_int_cb, 10)
        self.pub = self.create_publisher(Image, "/uav1/camera/image_raw", 10)
        self.create_timer(0.1, self.step)
        self.get_logger().info("FireCamera ativa em /uav1/camera/image_raw")

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        self.drone_pos = (p.x, p.y, p.z)

    def fire_pos_cb(self, msg):
        self.fire_pos = (msg.x, msg.y, msg.z)

    def fire_int_cb(self, msg):
        self.fire_intensity = float(msg.data)

    def step(self):
        if self.drone_pos is None:
            return
        self.t += 0.1
        dx, dy, dz = self.drone_pos
        half = max(dz * math.tan(self.fov), 0.3)
        wx = dx + self.U * half
        wy = dy - self.V * half

        # Chao com textura
        tex = 0.5 + 0.5 * np.sin(wx * 7.0) * np.sin(wy * 6.0)
        img = np.zeros((self.n, self.n, 3), dtype=np.float32)
        img[..., 0] = 45 + 10 * tex
        img[..., 1] = 105 + 18 * tex
        img[..., 2] = 38 + 8 * tex

        # Copas das arvores vistas de cima
        for _name, x, y, r, _h in TREES:
            d = np.hypot(wx - x, wy - y)
            inside = d <= r
            shade = 1.0 - np.clip(d / r, 0.0, 1.0)
            img[..., 0] = np.where(inside, 15 + 20 * shade, img[..., 0])
            img[..., 1] = np.where(inside, 70 + 70 * shade, img[..., 1])
            img[..., 2] = np.where(inside, 25 + 20 * shade, img[..., 2])

        # Fogo
        detected = False
        if self.fire_pos is not None and self.fire_intensity > 0.0:
            fx, fy, _ = self.fire_pos
            s = max(0.15, min(1.0, self.fire_intensity / 100.0))
            d = np.hypot(wx - fx, wy - fy)
            flick = 1.0 + 0.12 * math.sin(self.t * 9.0)
            R = (0.35 + 0.9 * s) * flick
            glow = np.clip(1.0 - d / (R * 1.8), 0.0, 1.0) ** 1.5
            core = np.clip(1.0 - d / (R * 0.6), 0.0, 1.0)
            img[..., 0] += glow * 255
            img[..., 1] += glow * 110 + core * 150
            img[..., 2] += core * 60
            detected = math.hypot(fx - dx, fy - dy) <= half

        # Anel (zona de deteccao) e mira
        ring_col = (255, 40, 40) if detected else (60, 230, 90)
        for k in range(3):
            img[..., k] = np.where(self.ring, ring_col[k], img[..., k])
            img[..., k] = np.where(self.cross, 255, img[..., k])

        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "uav1/fixed_origin"
        msg.height = msg.width = self.n
        msg.encoding = "rgb8"
        msg.is_bigendian = 0
        msg.step = self.n * 3
        msg.data = np.clip(img, 0, 255).astype(np.uint8).tobytes()
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FireCameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
