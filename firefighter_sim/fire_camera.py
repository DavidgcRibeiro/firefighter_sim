import math
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point
from sensor_msgs.msg import Image
from std_msgs.msg import Float32
from firefighter_sim.forest_markers import (
    TREES, OUTER_TREES, BUSHES, BOULDERS)

# Caminho de terra (igual ao forest_markers): (x, y, diametro)
TRAIL = [
    (-1.8, -1.8, 1.3), (-1.1, -1.1, 1.2), (-0.5, -0.5, 1.3),
    (0.0, 1.3, 1.2), (0.3, 2.3, 1.1), (0.9, 3.2, 1.15),
    (1.7, 4.0, 1.1), (2.6, 4.7, 1.0), (3.5, 5.5, 0.95),
    (4.3, 6.4, 0.9), (5.0, 7.4, 0.85),
]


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

    @staticmethod
    def _disc(img, wx, wy, view, cx, cy, rx, ry, dark, light):
        """Pinta uma elipse vista de cima, com sombreado do bordo (dark)
        para o centro (light). Ignora objetos fora do campo de visao."""
        dx, dy, half = view
        if abs(cx - dx) > half + rx or abs(cy - dy) > half + ry:
            return
        d = np.hypot((wx - cx) / rx, (wy - cy) / ry)
        inside = d <= 1.0
        if not inside.any():
            return
        shade = 1.0 - np.clip(d[inside], 0.0, 1.0)
        for k in range(3):
            img[..., k][inside] = dark[k] + (light[k] - dark[k]) * shade

    def step(self):
        if self.drone_pos is None:
            return
        self.t += 0.1
        dx, dy, dz = self.drone_pos
        half = max(dz * math.tan(self.fov), 0.3)
        wx = dx + self.U * half
        wy = dy - self.V * half

        img = np.zeros((self.n, self.n, 3), dtype=np.float32)

        # 1. Chao com textura (mais escuro nas encostas)
        tex = 0.5 + 0.5 * np.sin(wx * 7.0) * np.sin(wy * 6.0)
        hill = np.clip((np.hypot(wx, wy) - 9.5) / 8.0, 0.0, 1.0)
        img[..., 0] = 45 + 10 * tex - 12 * hill
        img[..., 1] = 105 + 18 * tex - 25 * hill
        img[..., 2] = 38 + 8 * tex - 8 * hill

        view = (dx, dy, half)

        # 2. Caminho de terra
        for x, y, diam in TRAIL:
            self._disc(img, wx, wy, view, x, y, diam / 2, diam * 0.425,
                       (107, 84, 54), (107, 84, 54))

        # 3. Heliporto e tanque de agua
        for r, col in ((1.45, (97, 82, 56)), (1.10, (56, 61, 69)),
                       (0.875, (242, 191, 20)), (0.74, (56, 61, 69))):
            self._disc(img, wx, wy, view, 0.0, 0.0, r, r, col, col)
        self._disc(img, wx, wy, view, -2.5, -2.5, 1.05, 1.05,
                   (102, 102, 107), (102, 102, 107))
        self._disc(img, wx, wy, view, -2.5, -2.5, 0.75, 0.75,
                   (115, 122, 133), (130, 137, 148))
        self._disc(img, wx, wy, view, -2.5, -2.5, 0.68, 0.68,
                   (20, 130, 230), (60, 175, 255))

        # 4. Pedregulhos (cinzento, com sombra/realce)
        for bx, by, sc in BOULDERS:
            self._disc(img, wx, wy, view, bx, by, 0.8 * sc, 0.65 * sc,
                       (82, 71, 46), (82, 71, 46))
            for ox, oy, rx, ry, dark, light in (
                    (0.0, 0.0, 0.575, 0.425, (95, 97, 103), (150, 152, 158)),
                    (0.38, 0.22, 0.375, 0.325, (85, 88, 95), (135, 138, 145)),
                    (-0.35, -0.18, 0.325, 0.275, (105, 107, 112), (160, 162, 166))):
                self._disc(img, wx, wy, view, bx + ox * sc, by + oy * sc,
                           rx * sc, ry * sc, dark, light)

        # 5. Arbustos (verde mais claro que as copas)
        for _name, x, y, diam, _h in BUSHES:
            self._disc(img, wx, wy, view, x, y, diam / 2, diam / 2,
                       (25, 110, 32), (45, 160, 50))
            self._disc(img, wx, wy, view, x + diam * 0.25, y - diam * 0.15,
                       diam * 0.375, diam * 0.375, (30, 125, 36), (55, 180, 60))

        # 6. Arvores (centrais + exteriores) - por cima de tudo
        for _name, x, y, r, _h in TREES + OUTER_TREES:
            self._disc(img, wx, wy, view, x, y, r, r,
                       (15, 70, 25), (35, 140, 45))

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