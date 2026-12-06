import random
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point, PointStamped
from std_msgs.msg import Float32
from visualization_msgs.msg import Marker
from firefighter_sim.viz_utils import make_marker, set_color, _pt
from firefighter_sim.fire_vision import (
    CameraModel, yaw_from_quat, FIRE_RANGE, SMOKE_RANGE)


class FireSensorNode(Node):
    """Camara virtual (45 graus para baixo) que deteta chamas e fumo."""

    def __init__(self):
        super().__init__("fire_sensor")
        self.declare_parameter("frame_id", "uav1/fixed_origin")
        self.declare_parameter("pitch_deg", 45.0)
        self.declare_parameter("hfov_deg", 80.0)
        self.declare_parameter("vfov_deg", 60.0)
        self.declare_parameter("smoke_error", 1.5)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.cam = CameraModel(
            float(self.get_parameter("pitch_deg").value),
            float(self.get_parameter("hfov_deg").value),
            float(self.get_parameter("vfov_deg").value))
        e = float(self.get_parameter("smoke_error").value)
        self.smoke_off = (random.uniform(-e, e), random.uniform(-e, e))

        self.fire_pos = None
        self.fire_intensity = 0.0
        self.fire_size = None
        self.drone_pos = None
        self.drone_yaw = 0.0

        self.create_subscription(Point, "/fire/position", self.fire_pos_cb, 10)
        self.create_subscription(Float32, "/fire/intensity", self.fire_int_cb, 10)
        self.create_subscription(Float32, "/fire/size", self.fire_size_cb, 10)
        self.create_subscription(
            Odometry, "/uav1/estimation_manager/odom_main", self.odom_cb, 10)
        self.det_pub = self.create_publisher(
            PointStamped, "/uav1/fire_sensor/detection", 10)
        self.smoke_pub = self.create_publisher(
            PointStamped, "/uav1/fire_sensor/smoke", 10)
        self.int_pub = self.create_publisher(
            Float32, "/uav1/fire_sensor/intensity", 10)
        self.size_pub = self.create_publisher(
            Float32, "/uav1/fire_sensor/size", 10)
        self.fov_pub = self.create_publisher(Marker, "/uav1/fire_sensor/fov", 10)
        self.create_timer(0.1, self.step)
        self.get_logger().info("FireSensor ativo: camara a 45 graus, fogo + fumo.")

    def fire_pos_cb(self, msg):
        self.fire_pos = (msg.x, msg.y, msg.z)

    def fire_int_cb(self, msg):
        self.fire_intensity = float(msg.data)

    def fire_size_cb(self, msg):
        self.fire_size = float(msg.data)

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        self.drone_pos = (p.x, p.y, p.z)
        self.drone_yaw = yaw_from_quat(msg.pose.pose.orientation)

    def point_msg(self, x, y, z):
        m = PointStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.frame_id
        m.point.x, m.point.y, m.point.z = float(x), float(y), float(z)
        return m

    def step(self):
        if self.drone_pos is None:
            return
        cam, yaw = self.drone_pos, self.drone_yaw
        fire_seen = smoke_seen = False

        if self.fire_pos is not None:
            fx, fy, fz = self.fire_pos
            if self.cam.visible(cam, yaw, (fx, fy, fz + 0.3), FIRE_RANGE):
                reading = Float32()
                reading.data = float(self.fire_intensity)
                self.int_pub.publish(reading)
                if self.fire_intensity > 0.0:
                    fire_seen = True
                    self.det_pub.publish(self.point_msg(fx, fy, fz))
                    # A camara tambem estima o tamanho (raio) do fogo
                    if self.fire_size is not None:
                        size = Float32()
                        size.data = float(self.fire_size)
                        self.size_pub.publish(size)
            if self.fire_intensity > 0.0:
                for k in (0.5, 1.5, 3.0, 4.5):
                    if self.cam.visible(cam, yaw, (fx, fy, fz + k), SMOKE_RANGE):
                        smoke_seen = True
                        break
                if smoke_seen:
                    self.smoke_pub.publish(self.point_msg(
                        fx + self.smoke_off[0], fy + self.smoke_off[1], fz))

        colour = ((1.0, 0.1, 0.1, 0.95) if fire_seen else
                  (1.0, 0.6, 0.1, 0.95) if smoke_seen else (0.2, 0.9, 0.3, 0.9))
        m = make_marker(self.frame_id, self.get_clock().now().to_msg(),
                        "frustum", 0, Marker.LINE_LIST)
        m.scale.x = 0.05
        set_color(m, *colour)
        c = _pt(*cam)
        cs = [_pt(*p) for p in self.cam.frustum_corners(cam, yaw)]
        for i in range(4):
            m.points.extend([c, cs[i], cs[i], cs[(i + 1) % 4]])
        self.fov_pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = FireSensorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()