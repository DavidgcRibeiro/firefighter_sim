import math
import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.node import Node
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
        self.frame_id = str(self.get_parameter("frame_id").value)
        odom_topic = str(self.get_parameter("odom_topic").value)
        self.scale = float(self.get_parameter("scale").value)

        self.latest_odom = None
        self.create_subscription(Odometry, odom_topic, self.odom_cb, 10)
        self.pub = self.create_publisher(MarkerArray, "/uav1/drone_markers", 10)
        self.timer = self.create_timer(0.05, self.publish_drone)

    def odom_cb(self, msg: Odometry):
        self.latest_odom = msg

    def _make_marker(self, stamp, m_id, m_type, pos, scale, rgba, quat=(0.0, 0.0, 0.0, 1.0)):
        m = Marker()
        m.header.frame_id = self.frame_id
        m.header.stamp = stamp
        m.ns = "drone_body"
        m.id = m_id
        m.type = m_type
        m.action = Marker.ADD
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
        quat = (q.x, q.y, q.z, q.w)
        rot = _quat_to_rot(q.x, q.y, q.z, q.w)
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()

        # Corpo central alinhado com a orientação do drone
        arr.markers.append(
            self._make_marker(
                stamp,
                0,
                Marker.CUBE,
                (p.x, p.y, p.z),
                (0.38 * s, 0.24 * s, 0.11 * s),
                (0.15, 0.15, 0.18, 1.0),
                quat=quat,
            )
        )

        # 4 rotores/motores nas diagonais
        arm = 0.38 * s
        offsets = [(arm, arm, 0.03 * s), (-arm, arm, 0.03 * s), (-arm, -arm, 0.03 * s), (arm, -arm, 0.03 * s)]
        rotor_positions = []
        for idx, (ox, oy, oz) in enumerate(offsets, start=1):
            dx, dy, dz = _rot_vec(rot, ox, oy, oz)
            rx, ry, rz = p.x + dx, p.y + dy, p.z + dz
            rotor_positions.append((rx, ry, rz))
            rgba = (0.95, 0.25, 0.05, 0.92) if idx in (1, 4) else (0.2, 0.65, 0.95, 0.88)
            arr.markers.append(
                self._make_marker(
                    stamp,
                    idx,
                    Marker.CYLINDER,
                    (rx, ry, rz),
                    (0.28 * s, 0.28 * s, 0.025 * s),
                    rgba,
                )
            )

        # Braços a ligar o corpo central a cada rotor
        arms_marker = Marker()
        arms_marker.header.frame_id = self.frame_id
        arms_marker.header.stamp = stamp
        arms_marker.ns = "drone_body"
        arms_marker.id = 10
        arms_marker.type = Marker.LINE_LIST
        arms_marker.action = Marker.ADD
        arms_marker.pose.orientation.w = 1.0
        arms_marker.scale.x = 0.04 * s
        arms_marker.color.r, arms_marker.color.g, arms_marker.color.b, arms_marker.color.a = (0.25, 0.25, 0.28, 1.0)

        for rx, ry, rz in rotor_positions:
            arms_marker.points.append(_point(p.x, p.y, p.z))
            arms_marker.points.append(_point(rx, ry, rz))

        arr.markers.append(arms_marker)
        self.pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = DroneMarkersNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()