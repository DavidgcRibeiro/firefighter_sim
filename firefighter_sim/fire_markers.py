import math
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import Point
from std_msgs.msg import Float32
from visualization_msgs.msg import Marker, MarkerArray
from firefighter_sim.viz_utils import (
    make_marker, set_color, set_pos, set_scale, add_cone, triangle_marker, _pt)

# (n_linguas, raio_do_anel, raio_base, altura, cor_base, cor_ponta)
LAYERS = [
    (7, 0.45, 0.30, 1.9, (0.90, 0.12, 0.00, 0.90), (1.00, 0.45, 0.00, 0.25)),
    (5, 0.28, 0.22, 1.5, (1.00, 0.45, 0.00, 0.95), (1.00, 0.80, 0.10, 0.40)),
    (3, 0.12, 0.14, 1.0, (1.00, 0.85, 0.20, 1.00), (1.00, 1.00, 0.70, 0.50)),
]

# Raio (m) a que o desenho original (s = 1) corresponde
REF_RADIUS = 0.85

# As chamas crescem mais em altura do que em largura
# (flame_height_per_m = 4.0 na missao corresponde a 1.6)
HEIGHT_GAIN = 1.6


class FireMarkersNode(Node):
    def __init__(self):
        super().__init__("fire_markers")
        self.declare_parameter("frame_id", "uav1/fixed_origin")
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.fire_pos = None
        self.fire_intensity = 0.0
        self.fire_size = REF_RADIUS   # sem /fire/size, desenha como antes
        self.phase = 0.0

        self.create_subscription(Point, "/fire/position", self.fire_pos_cb, 10)
        self.create_subscription(Float32, "/fire/intensity", self.fire_int_cb, 10)
        self.create_subscription(Float32, "/fire/size", self.fire_size_cb, 10)
        self.pub = self.create_publisher(MarkerArray, "/fire/markers", 10)
        self.create_timer(0.1, self.publish_fire)
        self.get_logger().info(f"FireMarkers ativo no frame '{self.frame_id}'.")

    def fire_pos_cb(self, msg):
        self.fire_pos = (float(msg.x), float(msg.y), float(msg.z))

    def fire_int_cb(self, msg):
        self.fire_intensity = max(0.0, float(msg.data))

    def fire_size_cb(self, msg):
        self.fire_size = max(0.05, float(msg.data))

    def publish_fire(self):
        array, stamp = MarkerArray(), self.get_clock().now().to_msg()

        if self.fire_pos is None or self.fire_intensity <= 0.0:
            m = Marker()
            m.header.frame_id = self.frame_id
            m.action = Marker.DELETEALL
            array.markers.append(m)
            self.pub.publish(array)
            return

        x, y, z = self.fire_pos
        # Tamanho: cresce com o raio do fogo. Intensidade: encolhe-o ao apagar.
        size_scale = self.fire_size / REF_RADIUS
        inten = max(0.15, min(1.0, self.fire_intensity / 100.0))
        s = max(0.1, size_scale * inten)
        self.phase += 0.35
        ph = self.phase
        life = Duration(seconds=0.4).to_msg()
        mid = 0

        def add(m):
            nonlocal mid
            m.id = mid
            mid += 1
            m.lifetime = life
            array.markers.append(m)

        # Brasas no chao: carvao escuro + brilho
        coal = make_marker(self.frame_id, stamp, "fire_base", 0, Marker.SPHERE)
        set_pos(coal, x, y, z + 0.04)
        set_scale(coal, 1.7 * s, 1.7 * s, 0.14)
        set_color(coal, 0.12, 0.05, 0.03, 1.0)
        add(coal)
        glow = make_marker(self.frame_id, stamp, "fire_base", 0, Marker.SPHERE)
        set_pos(glow, x, y, z + 0.08)
        set_scale(glow, 1.3 * s, 1.3 * s, 0.10)
        set_color(glow, 1.0, 0.25, 0.0, 0.85)
        add(glow)

        # Linguas de fogo, 3 camadas
        for li, (n, ring, rad, h, base, tip) in enumerate(LAYERS):
            pts, cols = [], []
            for i in range(n):
                a = 2 * math.pi * i / n + li * 0.6
                flick = (0.75 + 0.25 * math.sin(ph * 1.7 + i * 2.1 + li)
                         + 0.10 * math.sin(ph * 3.3 + i))
                hi = h * s * HEIGHT_GAIN * flick
                lean = (0.15 * hi * math.sin(ph * 0.9 + i),
                        0.15 * hi * math.cos(ph * 1.1 + i))
                add_cone(pts, cols, x + ring * s * math.cos(a), y + ring * s * math.sin(a),
                         z + 0.05, rad * s, hi, base, tip, segs=10, lean=lean)
            m = triangle_marker(self.frame_id, stamp, f"flame_{li}", 0, pts, cols)
            add(m)

        # Faiscas a subir
        sparks = make_marker(self.frame_id, stamp, "sparks", 0, Marker.POINTS)
        set_scale(sparks, 0.06, 0.06, 0.0)
        set_color(sparks, 1.0, 0.75, 0.15, 0.95)
        for k in range(14):
            t = (ph * 0.15 + k / 14.0 + 0.13 * math.sin(k * 12.9)) % 1.0
            a = k * 2.4 + ph * 0.1
            r = (0.2 + 0.5 * t) * s
            sparks.points.append(
                _pt(x + r * math.cos(a), y + r * math.sin(a), z + 0.3 + t * 2.6 * s))
        add(sparks)

        # Fumo: esferas cinzentas que sobem, crescem e desvanecem
        for k in range(6):
            t = (ph * 0.03 + k / 6.0) % 1.0
            d = (0.5 + 1.6 * t) * (0.5 + 0.5 * s)
            sm = make_marker(self.frame_id, stamp, "smoke", 0, Marker.SPHERE)
            set_pos(sm, x + 0.15 * math.sin(ph * 0.2 + k * 1.7) + t * 0.4, y,
                    z + 1.4 * s * HEIGHT_GAIN + t * 3.2)
            set_scale(sm, d, d, d)
            set_color(sm, 0.25, 0.25, 0.25, 0.35 * (1.0 - t))
            add(sm)

        self.pub.publish(array)


def main(args=None):
    rclpy.init(args=args)
    node = FireMarkersNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()