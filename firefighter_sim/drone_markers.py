import math
import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Float32
from visualization_msgs.msg import Marker, MarkerArray


def _quat_to_rot(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-9:
        return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    x, y, z, w = x / n, y / n, z / n, w / n
    return (
        (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)),
        (2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)),
        (2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)),
    )


def _quat_mul(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def _euler_to_quat(roll, pitch, yaw):
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def _rot_vec(r, vx, vy, vz):
    return (
        r[0][0] * vx + r[0][1] * vy + r[0][2] * vz,
        r[1][0] * vx + r[1][1] * vy + r[1][2] * vz,
        r[2][0] * vx + r[2][1] * vy + r[2][2] * vz,
    )


def _point(x, y, z):
    pt = Point()
    pt.x, pt.y, pt.z = float(x), float(y), float(z)
    return pt


class DroneMarkersNode(Node):
    def __init__(self):
        super().__init__("drone_markers")
        self.declare_parameter("frame_id", "uav1/fixed_origin")
        self.declare_parameter("odom_topic", "/uav1/estimation_manager/odom_main")
        self.declare_parameter("scale", 1.8)
        self.declare_parameter("extinguish_radius", 2.5)

        self.frame_id = str(self.get_parameter("frame_id").value)
        odom_topic = str(self.get_parameter("odom_topic").value)
        self.scale = float(self.get_parameter("scale").value)
        self.extinguish_radius = float(self.get_parameter("extinguish_radius").value)

        self.latest_odom = None
        self.fire_pos = None
        self.fire_intensity = 0.0
        self.anim_phase = 0.0
        self.extinguishing = False

        self.create_subscription(Odometry, odom_topic, self.odom_cb, 10)
        self.create_subscription(Point, "/fire/position", self.fire_pos_cb, 10)
        self.create_subscription(Float32, "/fire/intensity", self.fire_intensity_cb, 10)
        self.create_subscription(Bool, "/fire/extinguishing", self.extinguishing_cb, 10)

        self.pub = self.create_publisher(MarkerArray, "/uav1/drone_markers", 10)
        self.timer = self.create_timer(0.05, self.publish_drone)

    def odom_cb(self, msg: Odometry):
        self.latest_odom = msg

    def fire_pos_cb(self, msg: Point):
        self.fire_pos = (msg.x, msg.y, msg.z)

    def fire_intensity_cb(self, msg: Float32):
        self.fire_intensity = float(msg.data)
        
    def extinguishing_cb(self, msg: Bool):
        self.extinguishing = bool(msg.data)

    def _make_marker(
        self, stamp, ns, m_id, m_type, pos, scale, rgba,
        quat=(0.0, 0.0, 0.0, 1.0), delete=False
    ):
        m = Marker()
        m.header.frame_id = self.frame_id
        m.header.stamp = stamp
        m.ns = ns
        m.id = m_id
        m.type = m_type
        m.action = Marker.DELETE if delete else Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = pos
        m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = quat
        m.scale.x, m.scale.y, m.scale.z = scale
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        return m

    def publish_drone(self):
        if self.latest_odom is None:
            return

        s = self.scale
        p = self.latest_odom.pose.pose.position
        q = self.latest_odom.pose.pose.orientation
        base_quat = (q.x, q.y, q.z, q.w)
        rot = _quat_to_rot(q.x, q.y, q.z, q.w)
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()
        self.anim_phase += 0.45

        def to_world(ox, oy, oz):
            dx, dy, dz = _rot_vec(rot, ox * s, oy * s, oz * s)
            return (p.x + dx, p.y + dy, p.z + dz)

        def local_quat(roll=0.0, pitch=0.0, yaw=0.0):
            return _quat_mul(base_quat, _euler_to_quat(roll, pitch, yaw))

        # 1. Fuselagem aerodinâmica (vermelho bombeiro) + cúpula superior escura
        arr.markers.append(
            self._make_marker(
                stamp, "drone_body", 0, Marker.SPHERE,
                to_world(0.0, 0.0, 0.02),
                (0.46 * s, 0.28 * s, 0.14 * s),
                (0.86, 0.14, 0.10, 1.0),
                quat=base_quat,
            )
        )
        arr.markers.append(
            self._make_marker(
                stamp, "drone_body", 1, Marker.SPHERE,
                to_world(0.03, 0.0, 0.06),
                (0.30 * s, 0.20 * s, 0.09 * s),
                (0.14, 0.15, 0.18, 1.0),
                quat=base_quat,
            )
        )

        # 2. Tanque de água azul acoplado por baixo do chassi
        arr.markers.append(
            self._make_marker(
                stamp, "drone_body", 2, Marker.CYLINDER,
                to_world(-0.02, 0.0, -0.055),
                (0.16 * s, 0.16 * s, 0.26 * s),
                (0.12, 0.58, 0.96, 0.92),
                quat=local_quat(pitch=math.pi / 2.0),
            )
        )

        # 3. Trem de aterragem (patins inferiores)
        skid_id = 3
        for side in (-1.0, 1.0):
            arr.markers.append(
                self._make_marker(
                    stamp, "drone_body", skid_id, Marker.CYLINDER,
                    to_world(0.0, side * 0.17, -0.14),
                    (0.022 * s, 0.022 * s, 0.38 * s),
                    (0.20, 0.21, 0.24, 1.0),
                    quat=local_quat(pitch=math.pi / 2.0),
                )
            )
            skid_id += 1
            for fx in (-0.10, 0.10):
                arr.markers.append(
                    self._make_marker(
                        stamp, "drone_body", skid_id, Marker.CYLINDER,
                        to_world(fx, side * 0.14, -0.07),
                        (0.018 * s, 0.018 * s, 0.14 * s),
                        (0.20, 0.21, 0.24, 1.0),
                        quat=local_quat(roll=side * 0.35),
                    )
                )
                skid_id += 1

        # 4. Câmara / Gimbal discreto na frente inferior
        # Suporte do gimbal
        arr.markers.append(
            self._make_marker(
                stamp, "drone_camera", 20, Marker.CUBE,
                to_world(0.20, 0.0, -0.03),
                (0.05 * s, 0.055 * s, 0.045 * s),
                (0.12, 0.12, 0.14, 1.0),
                quat=base_quat,
            )
        )
        # Corpo da lente inclinado ~25 graus para baixo
        arr.markers.append(
            self._make_marker(
                stamp, "drone_camera", 21, Marker.CYLINDER,
                to_world(0.23, 0.0, -0.042),
                (0.042 * s, 0.042 * s, 0.055 * s),
                (0.08, 0.08, 0.10, 1.0),
                quat=local_quat(pitch=math.pi / 2.0 + 0.45),
            )
        )
        # Lente ótica azulada
        arr.markers.append(
            self._make_marker(
                stamp, "drone_camera", 22, Marker.SPHERE,
                to_world(0.255, 0.0, -0.054),
                (0.030 * s, 0.030 * s, 0.030 * s),
                (0.15, 0.50, 0.90, 0.95),
                quat=base_quat,
            )
        )

        # 5. Braços em X, motores e hélices animadas
        arm = 0.38
        offsets = [
            (arm, arm, 0.03),     # Frente-Esquerda (Laranja)
            (-arm, arm, 0.03),    # Trás-Esquerda (Azul)
            (-arm, -arm, 0.03),   # Trás-Direita (Azul)
            (arm, -arm, 0.03),    # Frente-Direita (Laranja)
        ]
        rotor_positions = []
        is_flying = p.z > 0.18

        for idx, (ox, oy, oz) in enumerate(offsets, start=1):
            rx, ry, rz = to_world(ox, oy, oz)
            rotor_positions.append((rx, ry, rz))

            # Motor
            arr.markers.append(
                self._make_marker(
                    stamp, "drone_body", 30 + idx, Marker.CYLINDER,
                    (rx, ry, rz),
                    (0.065 * s, 0.065 * s, 0.055 * s),
                    (0.14, 0.14, 0.16, 1.0),
                    quat=base_quat,
                )
            )

            # Disco translúcido do rotor (mantém laranja à frente e azul atrás)
            rgba = (0.95, 0.25, 0.05, 0.45) if idx in (1, 4) else (0.20, 0.65, 0.95, 0.45)
            arr.markers.append(
                self._make_marker(
                    stamp, "drone_body", 40 + idx, Marker.CYLINDER,
                    to_world(ox, oy, oz + 0.03),
                    (0.30 * s, 0.30 * s, 0.012 * s),
                    rgba,
                    quat=base_quat,
                )
            )

            # Pá da hélice a girar
            spin = self.anim_phase * (2.2 if idx % 2 == 0 else -2.2) if is_flying else (idx * 0.7)
            arr.markers.append(
                self._make_marker(
                    stamp, "drone_body", 50 + idx, Marker.CUBE,
                    to_world(ox, oy, oz + 0.032),
                    (0.28 * s, 0.028 * s, 0.006 * s),
                    (0.12, 0.12, 0.14, 0.92),
                    quat=local_quat(yaw=spin),
                )
            )

        # Braços tubulares em fibra de carbono a ligar o centro aos motores
        arms_marker = Marker()
        arms_marker.header.frame_id = self.frame_id
        arms_marker.header.stamp = stamp
        arms_marker.ns = "drone_body"
        arms_marker.id = 60
        arms_marker.type = Marker.LINE_LIST
        arms_marker.action = Marker.ADD
        arms_marker.pose.orientation.w = 1.0
        arms_marker.scale.x = 0.038 * s
        arms_marker.color.r, arms_marker.color.g, arms_marker.color.b, arms_marker.color.a = (0.20, 0.20, 0.23, 1.0)

        center_world = to_world(0.0, 0.0, 0.01)
        for rx, ry, rz in rotor_positions:
            arms_marker.points.append(_point(*center_world))
            arms_marker.points.append(_point(rx, ry, rz))
        arr.markers.append(arms_marker)

        # 6. Animação de descarga de água: ligada quando o simulador diz que o drone está a apagar
        spraying = self.extinguishing and self.fire_intensity > 0.0

        fire_z = self.fire_pos[2] if self.fire_pos is not None else 0.0
        jet_h = max(0.35, p.z - fire_z - 0.06)

        # Jato central translúcido a sair do tanque debaixo do drone
        arr.markers.append(
            self._make_marker(
                stamp, "water_spray", 70, Marker.CYLINDER,
                (p.x, p.y, p.z - 0.08 * s - jet_h * 0.5),
                (
                    (0.22 + 0.04 * math.sin(self.anim_phase * 2.0)) * s,
                    (0.22 + 0.04 * math.cos(self.anim_phase * 2.0)) * s,
                    jet_h,
                ),
                (0.20, 0.70, 1.0, 0.35),
                delete=not spraying,
            )
        )

        # Gotículas de água animadas a cair em espiral até ao solo
        num_drops = 15
        for i in range(num_drops):
            t = ((self.anim_phase * 0.32) + (i / float(num_drops))) % 1.0
            drop_z = p.z - 0.08 * s - t * jet_h
            spread = (0.04 + t * 0.32) * s
            theta = i * 2.39996 + self.anim_phase * 0.6
            drop_x = p.x + spread * math.cos(theta)
            drop_y = p.y + spread * math.sin(theta)
            drop_sz = (0.04 + 0.025 * t) * s
            rgba = (0.60, 0.88, 1.0, 0.85 * (1.0 - 0.35 * t)) if i % 2 == 0 else (0.15, 0.62, 0.98, 0.90)

            arr.markers.append(
                self._make_marker(
                    stamp, "water_spray", 71 + i, Marker.SPHERE,
                    (drop_x, drop_y, drop_z),
                    (drop_sz, drop_sz, drop_sz * 1.4),
                    rgba,
                    delete=not spraying,
                )
            )

        self.pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = DroneMarkersNode()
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