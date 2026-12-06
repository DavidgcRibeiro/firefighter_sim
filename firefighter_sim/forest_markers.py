import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray


# Cada árvore: (nome, x, y, raio_seguranca, altura_total)
TREES = [
    ("tree_1", 3.0, 1.0, 0.8, 4.0),
    ("tree_2", 7.0, -2.0, 0.9, 5.0),
    ("tree_3", -4.0, 4.0, 0.8, 4.5),
]


class ForestMarkersNode(Node):
    def __init__(self):
        super().__init__("forest_markers")
        self.declare_parameter("frame_id", "uav1/fixed_origin")
        self.declare_parameter("ground_size", 40.0)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.ground_size = float(self.get_parameter("ground_size").value)

        self.pub = self.create_publisher(MarkerArray, "/forest/markers", 10)
        self.timer = self.create_timer(0.5, self.publish_markers)
        self.get_logger().info(
            f"ForestMarkers ativo com {len(TREES)} árvores e chão ({self.ground_size}m) "
            f"no frame '{self.frame_id}'."
        )

    def publish_markers(self):
        array = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        marker_id = 0

        # Chão verde fino logo abaixo de z=0.0 para não interferir com marcadores em z=0
        ground = Marker()
        ground.header.frame_id = self.frame_id
        ground.header.stamp = stamp
        ground.ns = "forest_ground"
        ground.id = marker_id
        marker_id += 1
        ground.type = Marker.CUBE
        ground.action = Marker.ADD
        ground.pose.position.x = 0.0
        ground.pose.position.y = 0.0
        ground.pose.position.z = -0.015
        ground.pose.orientation.w = 1.0
        ground.scale.x = self.ground_size
        ground.scale.y = self.ground_size
        ground.scale.z = 0.02
        ground.color.r = 0.16
        ground.color.g = 0.42
        ground.color.b = 0.14
        ground.color.a = 0.65
        array.markers.append(ground)

        for name, x, y, radius, height in TREES:
            trunk_h = height * 0.5
            crown_h = height * 0.5

            # Tronco
            trunk = Marker()
            trunk.header.frame_id = self.frame_id
            trunk.header.stamp = stamp
            trunk.ns = name
            trunk.id = marker_id
            marker_id += 1
            trunk.type = Marker.CYLINDER
            trunk.action = Marker.ADD
            trunk.pose.position.x = float(x)
            trunk.pose.position.y = float(y)
            trunk.pose.position.z = float(trunk_h / 2.0)
            trunk.pose.orientation.w = 1.0
            trunk.scale.x = float(radius * 0.4)
            trunk.scale.y = float(radius * 0.4)
            trunk.scale.z = float(trunk_h)
            trunk.color.r = 0.45
            trunk.color.g = 0.24
            trunk.color.b = 0.08
            trunk.color.a = 1.0
            array.markers.append(trunk)

            # Copa
            crown = Marker()
            crown.header.frame_id = self.frame_id
            crown.header.stamp = stamp
            crown.ns = name
            crown.id = marker_id
            marker_id += 1
            crown.type = Marker.CYLINDER
            crown.action = Marker.ADD
            crown.pose.position.x = float(x)
            crown.pose.position.y = float(y)
            crown.pose.position.z = float(trunk_h + crown_h / 2.0)
            crown.pose.orientation.w = 1.0
            crown.scale.x = float(radius * 1.8)
            crown.scale.y = float(radius * 1.8)
            crown.scale.z = float(crown_h)
            crown.color.r = 0.10
            crown.color.g = 0.50
            crown.color.b = 0.14
            crown.color.a = 0.90
            array.markers.append(crown)

        self.pub.publish(array)


def main(args=None):
    rclpy.init(args=args)
    node = ForestMarkersNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()