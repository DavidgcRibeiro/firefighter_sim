import math
import rclpy
from nav_msgs.msg import Odometry
from mrs_msgs.srv import Vec4
from rclpy.node import Node
from geometry_msgs.msg import Point, PoseStamped
from std_msgs.msg import Float32


# Deve corresponder às árvores definidas em forest_markers.py:
# (nome, x, y, raio_seguranca, altura_total)
TREES = [
    ("tree_1", 3.0, 1.0, 0.8, 4.0),
    ("tree_2", 7.0, -2.0, 0.9, 5.0),
    ("tree_3", -4.0, 4.0, 0.8, 4.5),
]


def _dist_point_to_segment_2d(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    """Distância mínima no plano XY entre o ponto (px, py) e o segmento AB."""
    abx = bx - ax
    aby = by - ay
    ab_len_sq = abx * abx + aby * aby
    if ab_len_sq < 1e-9:
        return math.hypot(px - ax, py - ay)

    t = ((px - ax) * abx + (py - ay) * aby) / ab_len_sq
    t = max(0.0, min(1.0, t))
    proj_x = ax + t * abx
    proj_y = ay + t * aby
    return math.hypot(px - proj_x, py - proj_y)

def _extract_wp_pos(wp, fallback):
    if isinstance(wp, (tuple, list)) and len(wp) >= 2:
        phase = wp[0]
        second = wp[1]
        if isinstance(second, (tuple, list)) and len(second) >= 3:
            return str(phase), (float(second[0]), float(second[1]), float(second[2]))
        if len(wp) >= 4:
            return str(phase), (float(wp[1]), float(wp[2]), float(wp[3]))
    return "DIRECT", (float(fallback[0]), float(fallback[1]), float(fallback[2]))


class FirefighterMissionNode(Node):
    def __init__(self):
        super().__init__("firefighter_mission")
        self.goto_client = self.create_client(Vec4, "/uav1/control_manager/goto")
        self._last_sent_goal = None

        # Parâmetros de missão e segurança do drone
        self.declare_parameter("hover_height", 1.5)
        self.declare_parameter("arrival_threshold", 0.6)
        self.declare_parameter("tree_xy_margin", 0.6)
        self.declare_parameter("tree_z_margin", 2.0)
        self.declare_parameter("home_x", 0.0)
        self.declare_parameter("home_y", 0.0)
        self.declare_parameter("home_z", 1.5)
        self.declare_parameter(
            "goal_pose_topic", "/uav1/mission/target_pose"
        )
        self.declare_parameter(
            "drone_pose_topic", "/uav1/estimation_manager/odom_main"
        )

        self.hover_height = float(self.get_parameter("hover_height").value)
        self.arrival_threshold = float(self.get_parameter("arrival_threshold").value)
        self.tree_xy_margin = float(self.get_parameter("tree_xy_margin").value)
        self.tree_z_margin = float(self.get_parameter("tree_z_margin").value)
        self.home_pos = (
            float(self.get_parameter("home_x").value),
            float(self.get_parameter("home_y").value),
            float(self.get_parameter("home_z").value),
        )
        goal_pose_topic = str(self.get_parameter("goal_pose_topic").value)
        drone_pose_topic = str(self.get_parameter("drone_pose_topic").value)

        self.fire_pos = None
        self.fire_intensity = None
        self.drone_pos = None
        self.dt = 0.2  # 5 Hz

        # Estado da fila de waypoints para passar por cima das árvores
        self._waypoints = []
        self._current_waypoint = None
        self._planned_for_state = None
        self._planned_for_target = None

        # Publicador do alvo de navegação para o drone
        self.goal_pub = self.create_publisher(PoseStamped, goal_pose_topic, 10)

        # Subscrições do foco de incêndio e da posição do drone
        self.create_subscription(Point, "/fire/position", self.fire_pos_cb, 10)
        self.create_subscription(Float32, "/fire/intensity", self.fire_intensity_cb, 10)
        self.create_subscription(Odometry, drone_pose_topic, self.drone_pose_cb, 10)

        self.timer = self.create_timer(self.dt, self.mission_step)
        self.get_logger().info("FirefighterMissionNode iniciado e a aguardar dados do foco.")

    def fire_pos_cb(self, msg: Point):
        self.fire_pos = (msg.x, msg.y, msg.z)

    def fire_intensity_cb(self, msg: Float32):
        self.fire_intensity = float(msg.data)

    def drone_pose_cb(self, msg: Odometry):
        self.drone_pos = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            msg.pose.pose.position.z,
        )

    def _plan_waypoints(self, start_pos, final_target):
        """Gera waypoints (subir -> passar por cima -> descer) se houver árvore no caminho."""
        if start_pos is None:
            return [final_target], []

        ux, uy, uz = start_pos
        tx, ty, tz = final_target

        blocking_trees = []
        for name, x, y, radius, height in TREES:
            dist_2d = _dist_point_to_segment_2d(x, y, ux, uy, tx, ty)
            if dist_2d <= (radius + self.tree_xy_margin):
                blocking_trees.append((name, height))

        if not blocking_trees:
            return [final_target], []

        max_tree_h = max(h for _, h in blocking_trees)
        safe_z = max(max_tree_h + self.tree_z_margin, tz)

        wps = []
        if uz < safe_z - 0.25:
            wps.append(("CLIMB", (ux, uy, safe_z)))
        wps.append(("OVER_TREE", (tx, ty, safe_z)))
        wps.append(("DESCEND", (tx, ty, tz)))

        return wps, [name for name, _ in blocking_trees]

    def _target_changed_significantly(self, new_target) -> bool:
        if self._planned_for_target is None:
            return True
        return math.dist(self._planned_for_target, new_target) > 0.2

    def mission_step(self):
        if self.fire_pos is None or self.fire_intensity is None:
            return

        # Decide o objetivo final: ir para cima do foco se houver fogo, senão regressar à base
        if self.fire_intensity > 0.0:
            final_target = (
                self.fire_pos[0],
                self.fire_pos[1],
                max(self.fire_pos[2] + self.hover_height, self.hover_height),
            )
            state = "EXTINGUISHING"
        else:
            final_target = self.home_pos
            state = "RETURNING_HOME"

        # Recalcula o plano se o estado ou o alvo final mudaram
        if state != self._planned_for_state or self._target_changed_significantly(final_target):
            wps, hit_trees = self._plan_waypoints(self.drone_pos, final_target)
            self._waypoints = wps
            self._current_waypoint = self._waypoints.pop(0) if self._waypoints else ("DIRECT", final_target)
            self._planned_for_state = state
            self._planned_for_target = final_target
            if hit_trees:
                self.get_logger().info(
                    f"Árvores no trajeto {hit_trees}: plano com {len(self._waypoints) + 1} passo(s)."
                )

        # Avança para o próximo waypoint quando chega ao atual
        if self._current_waypoint is not None and self.drone_pos is not None:
            _, wp_pos = _extract_wp_pos(self._current_waypoint, final_target)
            if math.dist(self.drone_pos, wp_pos) <= self.arrival_threshold and self._waypoints:
                self._current_waypoint = self._waypoints.pop(0)

        phase, active_target = (
            _extract_wp_pos(self._current_waypoint, final_target)
            if self._current_waypoint is not None
            else ("DIRECT", (float(final_target[0]), float(final_target[1]), float(final_target[2])))
        )

        goal_msg = PoseStamped()
        goal_msg.header.stamp = self.get_clock().now().to_msg()
        goal_msg.header.frame_id = "world"
        goal_msg.pose.position.x = float(active_target[0])
        goal_msg.pose.position.y = float(active_target[1])
        goal_msg.pose.position.z = float(active_target[2])
        goal_msg.pose.orientation.w = 1.0
        self.goal_pub.publish(goal_msg)

        goal = [float(active_target[0]), float(active_target[1]), float(active_target[2]), 0.0]

        # Evita reenviar o mesmo objetivo repetidamente no timer/callback
        if goal != self._last_sent_goal and self.goto_client.service_is_ready():
            req = Vec4.Request()
            req.goal = goal
            self._last_sent_goal = goal
            future = self.goto_client.call_async(req)
            future.add_done_callback(self._on_goto_response)

        dist_info = ""
        if self.drone_pos is not None:
            dist = math.dist(self.drone_pos, active_target)
            arrived = dist <= self.arrival_threshold
            dist_info = f" | dist={dist:.2f}m | chegou={arrived}"

        self.get_logger().info(
            f"[{state}/{phase}] wp=({active_target[0]:.1f}, {active_target[1]:.1f}, {active_target[2]:.1f}) "
            f"final=({final_target[0]:.1f}, {final_target[1]:.1f}, {final_target[2]:.1f}) "
            f"| fogo={self.fire_intensity:.1f}%{dist_info}"
        )

    def _on_goto_response(self, future):
        try:
            res = future.result()
            self.get_logger().info(f'Goto resposta: success={res.success}, msg="{res.message}"')
        except Exception as exc:
            self.get_logger().error(f"Falha na chamada goto: {exc}")


def main(args=None):
    rclpy.init(args=args)
    node = FirefighterMissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()