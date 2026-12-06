import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PointStamped, PoseStamped
from std_msgs.msg import Float32
from firefighter_sim.fire_vision import quat_from_yaw

try:
    from mrs_msgs.srv import Vec4
except ImportError:
    Vec4 = None

PATROL = "PATROL"
EXTINGUISH = "EXTINGUISHING"
RETURN_HOME = "RETURNING_HOME"
DONE = "DONE"


class FirefighterMissionNode(Node):
    def __init__(self):
        super().__init__("firefighter_mission")
        defaults = {
            "patrol_height": 6.0, "safe_height": 6.0, "hover_height": 1.5,
            "arrival_threshold": 0.6, "lost_timeout": 2.0,
            "x_min": -10.0, "x_max": 10.0, "y_min": -9.0, "y_max": 9.0,
            "lane_spacing": 5.0,
            "home_x": 0.0, "home_y": 0.0, "home_z": 1.5,
            "extinguish_timeout": 300.0,
        }
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        self.declare_parameter("goal_pose_topic", "/uav1/mission/target_pose")
        self.declare_parameter("drone_pose_topic", "/uav1/estimation_manager/odom_main")
        self.declare_parameter("detection_topic", "/uav1/fire_sensor/detection")

        g = lambda k: float(self.get_parameter(k).value)
        self.patrol_h = g("patrol_height")
        # Altitude de cruzeiro: o drone sobe na vertical, voa a esta altura
        # e so desce na vertical por cima do destino (evita atravessar arvores)
        self.safe_h = max(g("safe_height"), self.patrol_h)
        self.hover_h = g("hover_height")
        self.arrival = g("arrival_threshold")
        self.lost_timeout = g("lost_timeout")
        self.extinguish_timeout = g("extinguish_timeout")
        self.home = (g("home_x"), g("home_y"), g("home_z"))
        self.patrol = self.build_patrol(
            g("x_min"), g("x_max"), g("y_min"), g("y_max"), g("lane_spacing"))

        self.state = PATROL
        self.wp_idx = 0
        self.drone_pos = None
        self.fire_est = None
        self.fire_locked = False
        self.yaw_cmd = 0.0
        self.last_detect = None
        self._last_sent_goal = None

        self.reading = None          # leitura do sensor de fogo
        self.reading_t = 0.0
        self.true_intensity = None   # intensidade publicada pelo simulador
        self.true_t = 0.0
        self.extinguish_start = None

        self.goto_client = (
            self.create_client(Vec4, "/uav1/control_manager/goto") if Vec4 else None)
        self.goal_pub = self.create_publisher(
            PoseStamped, str(self.get_parameter("goal_pose_topic").value), 10)
        self.create_subscription(
            PointStamped, str(self.get_parameter("detection_topic").value),
            self.detection_cb, 10)
        self.create_subscription(
            Odometry, str(self.get_parameter("drone_pose_topic").value),
            self.drone_cb, 10)
        self.create_subscription(
            Float32, "/uav1/fire_sensor/intensity", self.reading_cb, 10)
        self.create_subscription(
            Float32, "/fire/intensity", self.true_cb, 10)
        self.create_timer(0.2, self.step)
        self.get_logger().info(
            f"Missao iniciada: ronda com {len(self.patrol)} waypoints a {self.patrol_h} m.")

    def build_patrol(self, x0, x1, y0, y1, spacing):
        pts, y, forward = [], y0, True
        while y <= y1 + 1e-6:
            xs = (x0, x1) if forward else (x1, x0)
            for x in xs:
                pts.append((x, y, self.patrol_h))
            forward = not forward
            y += spacing
        return pts

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def reading_cb(self, msg):
        self.reading = float(msg.data)
        self.reading_t = self.now()

    def true_cb(self, msg):
        self.true_intensity = float(msg.data)
        self.true_t = self.now()

    def detection_cb(self, msg):
        self.last_detect = self.now()
        new = (msg.point.x, msg.point.y, msg.point.z)
        if self.fire_locked:
            return  # ja esta por cima do fogo: nao mexer mais no alvo
        if self.fire_est is None or self.state == PATROL:
            self.fire_est = new
        else:
            a = 0.3  # suavizacao para o alvo nao tremer
            self.fire_est = tuple(
                (1 - a) * o + a * n for o, n in zip(self.fire_est, new))

    def drone_cb(self, msg):
        p = msg.pose.pose.position
        self.drone_pos = (p.x, p.y, p.z)

    def current_intensity(self, now):
        if self.reading is not None and now - self.reading_t < 1.0:
            return self.reading
        if self.true_intensity is not None and now - self.true_t < 1.0:
            return self.true_intensity
        return None

    def route_to(self, final, tol=0.5):
        """Sobe na vertical, cruza a altitude segura, desce na vertical."""
        px, py, pz = self.drone_pos
        if math.hypot(final[0] - px, final[1] - py) <= tol:
            return final
        if pz < self.safe_h - 0.3:
            return (px, py, self.safe_h)
        return (final[0], final[1], self.safe_h)

    def step(self):
        if self.drone_pos is None:
            return
        now = self.now()
        detected = (self.last_detect is not None
                    and self.fire_est is not None
                    and now - self.last_detect < 1.0)
        target = self.home
        aim = self.home  # ponto para onde o drone deve olhar

        if self.state == PATROL:
            if detected:
                self.state = EXTINGUISH
                self.extinguish_start = now
                self.get_logger().info("Fogo detetado! Ronda interrompida, a aproximar.")
            else:
                wp = self.patrol[self.wp_idx]
                if math.dist(self.drone_pos, wp) <= self.arrival:
                    self.wp_idx += 1
                    if self.wp_idx >= len(self.patrol):
                        self.state = RETURN_HOME
                        self.get_logger().info("Ronda terminada sem fogo. A regressar.")
                    else:
                        wp = self.patrol[self.wp_idx]
                if self.state == PATROL:
                    target = self.route_to(wp)
                    aim = wp

        if self.state == EXTINGUISH:
            fx, fy, fz = self.fire_est
            final = (fx, fy, fz + self.hover_h)
            target = self.route_to(final)
            aim = final
            over = math.dist(self.drone_pos, final) <= 0.5
            if over:
                self.fire_locked = True
            intensity = self.current_intensity(now)
            fire_out = intensity is not None and intensity <= 0.0
            timeout = now - self.extinguish_start > self.extinguish_timeout
            if over:
                shown = intensity if intensity is not None else 0.0
                self.get_logger().info(
                    f"A apagar: fogo={shown:.0f}%", throttle_duration_sec=1.0)
            if (over and fire_out) or timeout:
                self.state = RETURN_HOME
                self.get_logger().info(
                    "Fogo extinto (0%)! A regressar a base." if fire_out
                    else "Timeout a apagar. A regressar a base.")

        if self.state == RETURN_HOME:
            target = self.route_to(self.home)
            aim = self.home
            if math.dist(self.drone_pos, self.home) <= self.arrival:
                self.state = DONE
                self.get_logger().info("Missao concluida.")

        if self.state == DONE:
            target = self.home

        # Vira o drone (e a camara) para onde vai; parado, mantem a orientacao
        dxa = aim[0] - self.drone_pos[0]
        dya = aim[1] - self.drone_pos[1]
        if math.hypot(dxa, dya) > 0.5:
            self.yaw_cmd = math.atan2(dya, dxa)

        self.send_goal(target, self.yaw_cmd)
        self.get_logger().info(
            f"[{self.state}] alvo=({target[0]:.1f}, {target[1]:.1f}, {target[2]:.1f})",
            throttle_duration_sec=1.0)

    def send_goal(self, target, yaw=0.0):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "uav1/fixed_origin"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = target
        qx, qy, qz, qw = quat_from_yaw(yaw)
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        self.goal_pub.publish(msg)

        goal = [float(target[0]), float(target[1]), float(target[2]), float(yaw)]
        changed = (self._last_sent_goal is None
                   or math.dist(goal[:3], self._last_sent_goal[:3]) > 0.5)
        if (self.goto_client is not None and changed
                and self.goto_client.service_is_ready()):
            req = Vec4.Request()
            req.goal = goal
            self._last_sent_goal = goal
            self.goto_client.call_async(req).add_done_callback(self._on_goto)

    def _on_goto(self, future):
        try:
            res = future.result()
            self.get_logger().info(f"Goto: success={res.success}, msg={res.message}")
        except Exception as exc:
            self.get_logger().error(f"Falha no goto: {exc}")


def main(args=None):
    rclpy.init(args=args)
    node = FirefighterMissionNode()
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