import math
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from std_msgs.msg import Float32
from visualization_msgs.msg import Marker, MarkerArray


class FireMarkersNode(Node):
    def __init__(self):
        super().__init__("fire_markers")
        self.declare_parameter("frame_id", "uav1/fixed_origin")
        self.frame_id = str(self.get_parameter("frame_id").value)

        self.fire_pos = None
        self.fire_intensity = 0.0
        self.phase = 0.0

        self.create_subscription(Point, "/fire/position", self.fire_pos_cb, 10)
        self.create_subscription(Float32, "/fire/intensity", self.fire_intensity_cb, 10)

        self.pub = self.create_publisher(MarkerArray, "/fire/markers", 10)
        self.timer = self.create_timer(0.1, self.publish_fire)
        self.get_logger().info(f"FireMarkers ativo no frame '{self.frame_id}'.")

    def fire_pos_cb(self, msg: Point):
        self.fire_pos = (float(msg.x), float(msg.y), float(msg.z))

    def fire_intensity_cb(self, msg: Float32):
        self.fire_intensity = max(0.0, float(msg.data))

    def publish_fire(self):
        array = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        self.phase += 0.35

        # Se não há posição ou o fogo foi apagado (intensidade <= 0), apaga/esconde os marcadores
        if self.fire_pos is None or self.fire_intensity <= 0.0:
            for m_id in range(4):
                m = Marker()
                m.header.frame_id = self.frame_id
                m.header.stamp = stamp
                m.ns = "fire_animation"
                m.id = m_id
                m.action = Marker.DELETE
                array.markers.append(m)
            self.pub.publish(array)
            return

        fx, fy, fz = self.fire_pos
        # Normaliza intensidade (supondo 0..100, mas aceita valores maiores com suavidade)
        factor = min(1.8, max(0.25, self.fire_intensity / 60.0))

        # Base / brasa (esfera laranja-avermelhada)
        ember = Marker()
        ember.header.frame_id = self.frame_id
        ember.header.stamp = stamp
        ember.ns = "fire_animation"
        ember.id = 0
        ember.type = Marker.SPHERE
        ember.action = Marker.ADD
        ember.pose.position.x = fx
        ember.pose.position.y = fy
        ember.pose.position.z = fz + 0.25 * factor
        ember.pose.orientation.w = 1.0
        ember.scale.x = 1.1 * factor
        ember.scale.y = 1.1 * factor
        ember.scale.z = 0.55 * factor
        ember.color.r = 0.95
        ember.color.g = 0.22
        ember.color.b = 0.03
        ember.color.a = 0.85
        array.markers.append(ember)

        # 3 chamas/línguas de fogo a tremeluzir (cones)
        flames = [
            (0.0, 0.0, 0.0, 0.75, 1.35, 1.0, 0.45, 0.05),
            (0.22, 0.15, 1.4, 0.50, 1.05, 1.0, 0.65, 0.08),
            (-0.20, -0.14, 2.8, 0.48, 1.00, 1.0, 0.75, 0.10),
        ]

        for idx, (dx, dy, p_off, base_r, base_h, r_col, g_col, b_col) in enumerate(flames, start=1):
            flicker = 1.0 + 0.22 * math.sin(self.phase + p_off)
            h = base_h * factor * flicker
            rad = base_r * factor * (1.0 + 0.10 * math.cos(self.phase + p_off))

            flame = Marker()
            flame.header.frame_id = self.frame_id
            flame.header.stamp = stamp
            flame.ns = "fire_animation"
            flame.id = idx
            flame.type = Marker.SPHERE
            flame.action = Marker.ADD
            flame.pose.position.x = fx + dx * factor
            flame.pose.position.y = fy + dy * factor
            flame.pose.position.z = fz + 0.35 * factor + h * 0.45
            flame.pose.orientation.w = 1.0
            flame.scale.x = rad*0.7
            flame.scale.y = rad*0.7
            flame.scale.z = h
            flame.color.r = r_col
            flame.color.g = g_col
            flame.color.b = b_col
            flame.color.a = 0.88
            array.markers.append(flame)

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
        rclpy.shutdown()