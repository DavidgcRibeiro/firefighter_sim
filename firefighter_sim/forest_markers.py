import math
import random
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


# Árvores principais na zona central (mantém 5 valores para compatibilidade com outros nós)
TREES = [
    ("tree_1", 3.0, 1.0, 0.8, 4.0),
    ("tree_2", 7.0, -2.0, 0.9, 5.0),
    ("tree_3", -4.0, 4.0, 0.8, 4.5),
    ("tree_4", -6.5, -5.0, 0.7, 3.2),
    ("tree_5", 5.5, 5.5, 1.0, 5.5),
    ("tree_6", -2.5, -6.5, 0.65, 2.8),
    ("tree_7", 8.0, 4.0, 0.85, 4.8),
]

# Árvores exteriores nas colinas e encostas para preencher todo o mapa (±19m)
OUTER_TREES = [
    ("outer_tree_1", -11.5, 8.5, 0.95, 5.2),
    ("outer_tree_2", -15.0, 3.0, 1.05, 5.8),
    ("outer_tree_3", -14.0, -7.5, 0.90, 4.8),
    ("outer_tree_4", -9.5, -13.5, 1.00, 5.4),
    ("outer_tree_5", -2.0, -15.5, 0.85, 4.6),
    ("outer_tree_6", 6.5, -14.0, 0.95, 5.1),
    ("outer_tree_7", 13.5, -11.0, 1.10, 6.0),
    ("outer_tree_8", 16.0, -4.0, 0.90, 4.9),
    ("outer_tree_9", 14.5, 3.5, 1.05, 5.6),
    ("outer_tree_10", 12.5, 11.5, 0.95, 5.2),
    ("outer_tree_11", 4.5, 14.5, 1.00, 5.5),
    ("outer_tree_12", -4.5, 13.5, 0.85, 4.5),
    ("outer_tree_13", -12.5, 14.0, 1.10, 5.9),
    ("outer_tree_14", 18.0, 8.5, 0.95, 5.0),
    ("outer_tree_15", -18.0, -2.0, 1.00, 5.3),
    ("outer_tree_16", 11.0, -17.5, 0.90, 4.7),
    ("outer_tree_17", -16.5, -13.0, 1.05, 5.5),
    ("outer_tree_18", 0.5, 18.0, 0.95, 5.1),
]

# Vegetação baixa / arbustos espalhados por todo o vale e encostas
BUSHES = [
    ("bush_1", 1.5, -3.5, 1.2, 0.8),
    ("bush_2", -7.5, 1.5, 1.6, 1.0),
    ("bush_3", 4.2, -5.8, 1.1, 0.7),
    ("bush_4", -1.8, 6.2, 1.5, 0.95),
    ("bush_5", 6.2, 1.2, 1.2, 0.75),
    ("bush_6", -5.2, -1.2, 1.4, 0.85),
    ("bush_7", 0.8, 3.2, 1.3, 0.8),
    ("bush_8", -8.2, -3.5, 1.5, 0.9),
    ("bush_9", 2.2, 7.2, 1.4, 0.85),
    ("bush_10", 8.5, -5.5, 1.3, 0.75),
    ("bush_11", -3.2, 1.8, 1.15, 0.7),
    ("bush_12", 4.8, -1.5, 1.35, 0.8),
    # Arbustos exteriores
    ("bush_13", -11.0, 5.0, 1.7, 1.0),
    ("bush_14", -13.5, -3.5, 1.8, 1.1),
    ("bush_15", -7.0, -10.5, 1.5, 0.9),
    ("bush_16", 2.5, -12.0, 1.6, 0.95),
    ("bush_17", 10.5, -9.5, 1.8, 1.05),
    ("bush_18", 13.0, 0.5, 1.6, 0.95),
    ("bush_19", 10.0, 8.5, 1.7, 1.0),
    ("bush_20", 1.5, 11.5, 1.5, 0.9),
    ("bush_21", -8.5, 10.5, 1.8, 1.05),
    ("bush_22", -15.5, 9.5, 1.9, 1.1),
    ("bush_23", 15.5, 12.0, 1.7, 1.0),
    ("bush_24", 15.0, -13.5, 1.8, 1.05),
]

# Pedregulhos naturais distribuídos pelo mapa
BOULDERS = [
    (4.5, -3.5, 1.0),
    (-6.0, 2.8, 1.2),
    (1.8, 5.8, 0.85),
    (-3.8, -4.2, 1.05),
    (8.8, -0.8, 1.15),
    (-11.5, -1.5, 1.4),
    (12.0, 6.5, 1.35),
    (-5.5, 11.0, 1.25),
    (5.5, -10.5, 1.3),
    (-13.0, -10.0, 1.5),
]


def terrain_height(x: float, y: float) -> float:
    """Calcula a altitude suave do terreno: plano no centro (z=0) e ondulado nas bordas."""
    dist_center = math.hypot(x, y)
    if dist_center < 9.5:
        return -0.01
    blend = min(1.0, (dist_center - 9.5) / 8.0)
    wave = (
        1.1 * math.sin(x * 0.22) * math.cos(y * 0.22)
        + 0.7 * math.sin(x * 0.35 + 1.2)
        + 0.7 * math.cos(y * 0.30 - 0.8)
        + 1.2
    )
    return -0.01 + blend * max(0.0, wave)


class ForestMarkersNode(Node):
    def __init__(self):
        super().__init__("forest_markers")
        self.declare_parameter("frame_id", "uav1/fixed_origin")
        self.declare_parameter("grass_count", 260)
        self.declare_parameter("seed", 42)

        self.frame_id = str(self.get_parameter("frame_id").value)
        self.grass_count = int(self.get_parameter("grass_count").value)
        self.rng = random.Random(int(self.get_parameter("seed").value))

        self.grass_tufts = self._generate_grass_tufts(self.grass_count)
        self.terrain_mesh = self._build_terrain_mesh(half_size=22.0, step=1.5)

        self.pub = self.create_publisher(MarkerArray, "/forest/markers", 10)
        self.timer = self.create_timer(0.5, self.publish_markers)
        self.get_logger().info(
            f"ForestMarkers expandido ativo no frame '{self.frame_id}'."
        )

    def _build_terrain_mesh(self, half_size=22.0, step=1.5):
        pts = []
        cols = []
        xs = [(-half_size + i * step) for i in range(int((2 * half_size) / step) + 1)]
        ys = list(xs)

        def vertex_color(z):
            t = min(1.0, max(0.0, (z + 0.01) / 2.2))
            c = ColorRGBA()
            c.r = float(0.16 * (1.0 - t) + 0.11 * t)
            c.g = float(0.43 * (1.0 - t) + 0.32 * t)
            c.b = float(0.13 * (1.0 - t) + 0.10 * t)
            c.a = 1.0
            return c

        for i in range(len(xs) - 1):
            for j in range(len(ys) - 1):
                x0, x1 = xs[i], xs[i + 1]
                y0, y1 = ys[j], ys[j + 1]

                p00 = Point(x=x0, y=y0, z=terrain_height(x0, y0))
                p10 = Point(x=x1, y=y0, z=terrain_height(x1, y0))
                p01 = Point(x=x0, y=y1, z=terrain_height(x0, y1))
                p11 = Point(x=x1, y=y1, z=terrain_height(x1, y1))

                c00 = vertex_color(p00.z)
                c10 = vertex_color(p10.z)
                c01 = vertex_color(p01.z)
                c11 = vertex_color(p11.z)

                pts.extend([p00, p10, p11])
                cols.extend([c00, c10, c11])
                pts.extend([p00, p11, p01])
                cols.extend([c00, c11, c01])

        return pts, cols

    def _generate_grass_tufts(self, count):
        tufts = []
        attempts = 0
        while len(tufts) < count and attempts < count * 15:
            attempts += 1
            x = self.rng.uniform(-19.5, 19.5)
            y = self.rng.uniform(-19.5, 19.5)
            if math.hypot(x, y) < 2.2 or math.hypot(x + 2.5, y + 2.5) < 1.6:
                continue
            scale_xy = self.rng.uniform(0.40, 0.95)
            scale_z = self.rng.uniform(0.20, 0.48)
            green = self.rng.uniform(0.40, 0.68)
            tufts.append((x, y, scale_xy, scale_z, green))
        return tufts

    def _make_marker(self, stamp, ns, marker_id, m_type, x, y, z, sx, sy, sz, rgba, yaw=0.0):
        m = Marker()
        m.header.frame_id = self.frame_id
        m.header.stamp = stamp
        m.ns = ns
        m.id = marker_id
        m.type = m_type
        m.action = Marker.ADD
        m.pose.position.x = float(x)
        m.pose.position.y = float(y)
        m.pose.position.z = float(z)
        m.pose.orientation.z = math.sin(yaw / 2.0)
        m.pose.orientation.w = math.cos(yaw / 2.0)
        m.scale.x = float(sx)
        m.scale.y = float(sy)
        m.scale.z = float(sz)
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        return m

    def publish_markers(self):
        array = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        mid = 0

        # 1. Terreno contínuo com relevo orgânico (TRIANGLE_LIST)
        terrain = Marker()
        terrain.header.frame_id = self.frame_id
        terrain.header.stamp = stamp
        terrain.ns = "forest_ground"
        terrain.id = mid
        mid += 1
        terrain.type = Marker.TRIANGLE_LIST
        terrain.action = Marker.ADD
        terrain.pose.orientation.w = 1.0
        terrain.scale.x = 1.0
        terrain.scale.y = 1.0
        terrain.scale.z = 1.0
        terrain.points, terrain.colors = self.terrain_mesh
        array.markers.append(terrain)

        # 2. Caminho orgânico mais longo a ligar o tanque, o heliporto e a floresta
        path_nodes = [
            (-1.8, -1.8, 1.3), (-1.1, -1.1, 1.2), (-0.5, -0.5, 1.3),
            (0.0, 1.3, 1.2), (0.3, 2.3, 1.1), (0.9, 3.2, 1.15),
            (1.7, 4.0, 1.1), (2.6, 4.7, 1.0), (3.5, 5.5, 0.95),
            (4.3, 6.4, 0.9), (5.0, 7.4, 0.85),
        ]
        for px, py, p_diam in path_nodes:
            gz = terrain_height(px, py)
            array.markers.append(
                self._make_marker(
                    stamp, "forest_trail", mid, Marker.CYLINDER,
                    px, py, gz + 0.011, p_diam, p_diam * 0.85, 0.008,
                    (0.42, 0.33, 0.21, 1.0)
                )
            )
            mid += 1

        # 3. Heliporto integrado numa plataforma de terra/gravilha
        array.markers.append(
            self._make_marker(
                stamp, "helipad_base", mid, Marker.CYLINDER,
                0.0, 0.0, 0.002, 2.9, 2.9, 0.006, (0.38, 0.32, 0.22, 1.0)
            )
        )
        mid += 1
        array.markers.append(
            self._make_marker(
                stamp, "helipad_base", mid, Marker.CYLINDER,
                0.0, 0.0, 0.005, 2.2, 2.2, 0.010, (0.22, 0.24, 0.27, 1.0)
            )
        )
        mid += 1
        array.markers.append(
            self._make_marker(
                stamp, "helipad_base", mid, Marker.CYLINDER,
                0.0, 0.0, 0.008, 1.75, 1.75, 0.012, (0.95, 0.75, 0.08, 1.0)
            )
        )
        mid += 1
        array.markers.append(
            self._make_marker(
                stamp, "helipad_base", mid, Marker.CYLINDER,
                0.0, 0.0, 0.010, 1.48, 1.48, 0.014, (0.22, 0.24, 0.27, 1.0)
            )
        )
        mid += 1

        # 4. Reservatório de Água assentado em base de pedra
        array.markers.append(
            self._make_marker(
                stamp, "water_tank", mid, Marker.CYLINDER,
                -2.5, -2.5, 0.002, 2.1, 2.1, 0.008, (0.40, 0.40, 0.42, 1.0)
            )
        )
        mid += 1
        array.markers.append(
            self._make_marker(
                stamp, "water_tank", mid, Marker.CYLINDER,
                -2.5, -2.5, 0.42, 1.5, 1.5, 0.84, (0.45, 0.48, 0.52, 1.0)
            )
        )
        mid += 1
        array.markers.append(
            self._make_marker(
                stamp, "water_tank", mid, Marker.CYLINDER,
                -2.5, -2.5, 0.82, 1.36, 1.36, 0.1, (0.10, 0.60, 1.0, 1.0)
            )
        )
        mid += 1

        # 5. Árvores (centrais + exteriores) assentadas na altitude exata do terreno
        all_trees = TREES + OUTER_TREES
        for idx, (name, x, y, radius, height) in enumerate(all_trees):
            gz = max(0.0, terrain_height(x, y))
            tree_type = "pine" if idx % 2 == 1 else "broadleaf"
            trunk_h = height * 0.42
            crown_base_z = gz + trunk_h + height * 0.16

            # Mancha de terra/raízes na base da árvore
            array.markers.append(
                self._make_marker(
                    stamp, name, mid, Marker.CYLINDER,
                    x, y, gz + 0.004, radius * 2.2, radius * 2.0, 0.012,
                    (0.30, 0.24, 0.14, 1.0)
                )
            )
            mid += 1

            # Tronco
            array.markers.append(
                self._make_marker(
                    stamp, name, mid, Marker.CYLINDER,
                    x, y, gz + trunk_h / 2.0, radius * 0.38, radius * 0.38, trunk_h,
                    (0.42, 0.22, 0.08, 1.0)
                )
            )
            mid += 1

            if tree_type == "pine":
                layers = [
                    (gz + trunk_h + height * 0.18, radius * 2.1, height * 0.28, (0.06, 0.42, 0.10, 1.0)),
                    (gz + trunk_h + height * 0.36, radius * 1.55, height * 0.26, (0.09, 0.48, 0.12, 1.0)),
                    (gz + trunk_h + height * 0.52, radius * 0.95, height * 0.24, (0.12, 0.55, 0.15, 1.0)),
                ]
                for pz, sx, sz, rgba in layers:
                    array.markers.append(
                        self._make_marker(stamp, name, mid, Marker.SPHERE, x, y, pz, sx, sx, sz, rgba)
                    )
                    mid += 1
            else:
                foliage_parts = [
                    (0.0, 0.0, crown_base_z, radius * 1.9, height * 0.48, (0.10, 0.54, 0.14, 1.0)),
                    (radius * 0.55, radius * 0.25, crown_base_z - height * 0.06,
                     radius * 1.35, height * 0.36, (0.13, 0.60, 0.16, 1.0)),
                    (-radius * 0.50, -radius * 0.30, crown_base_z - height * 0.05,
                     radius * 1.30, height * 0.35, (0.08, 0.48, 0.12, 1.0)),
                    (0.0, 0.0, crown_base_z + height * 0.22,
                     radius * 1.25, height * 0.34, (0.15, 0.64, 0.18, 1.0)),
                ]
                for dx, dy, pz, sx, sz, rgba in foliage_parts:
                    array.markers.append(
                        self._make_marker(stamp, name, mid, Marker.SPHERE, x + dx, y + dy, pz, sx, sx, sz, rgba)
                    )
                    mid += 1

        # 6. Pedregulhos naturais assentados no relevo
        for bx, by, sc in BOULDERS:
            gz = max(0.0, terrain_height(bx, by))
            array.markers.append(
                self._make_marker(
                    stamp, "forest_rocks", mid, Marker.CYLINDER,
                    bx, by, gz + 0.004, 1.6 * sc, 1.3 * sc, 0.010,
                    (0.32, 0.28, 0.18, 1.0)
                )
            )
            mid += 1
            rock_parts = [
                (0.0, 0.0, gz + 0.25 * sc, 1.15 * sc, 0.85 * sc, 0.58 * sc, (0.48, 0.49, 0.52, 1.0)),
                (0.38 * sc, 0.22 * sc, gz + 0.18 * sc, 0.75 * sc, 0.65 * sc, 0.42 * sc, (0.42, 0.44, 0.47, 1.0)),
                (-0.35 * sc, -0.18 * sc, gz + 0.15 * sc, 0.65 * sc, 0.55 * sc, 0.36 * sc, (0.52, 0.53, 0.55, 1.0)),
            ]
            for dx, dy, pz, sx, sy, sz, rgba in rock_parts:
                array.markers.append(
                    self._make_marker(stamp, "forest_rocks", mid, Marker.SPHERE, bx + dx, by + dy, pz, sx, sy, sz, rgba)
                )
                mid += 1

        # 7. Arbustos compostos espalhados até às encostas
        for name, x, y, diam, bush_h in BUSHES:
            gz = max(0.0, terrain_height(x, y))
            for offset_x, offset_y, scale_factor, g_val in [
                (0.0, 0.0, 1.0, 0.58),
                (diam * 0.25, -diam * 0.15, 0.75, 0.66),
            ]:
                array.markers.append(
                    self._make_marker(
                        stamp, "forest_vegetation", mid, Marker.SPHERE,
                        x + offset_x, y + offset_y, gz + (bush_h * scale_factor) * 0.45,
                        diam * scale_factor, diam * scale_factor, bush_h * scale_factor,
                        (0.12, g_val, 0.16, 1.0)
                    )
                )
                mid += 1

        # 8. Tufos de erva por todo o mapa
        for x, y, scale_xy, scale_z, green in self.grass_tufts:
            gz = max(0.0, terrain_height(x, y))
            array.markers.append(
                self._make_marker(
                    stamp, "forest_grass", mid, Marker.SPHERE,
                    x, y, gz + scale_z * 0.38, scale_xy, scale_xy, scale_z,
                    (0.18, green, 0.14, 1.0)
                )
            )
            mid += 1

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


if __name__ == "__main__":
    main()