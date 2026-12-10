import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PointStamped, PoseStamped
from std_msgs.msg import Float32, String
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
            # Se o raio do fogo for maior que isto, o drone nao ataca:
            # avisa e volta a base
            "max_fightable_size": 4.0,
            # Altura de combate: o drone fica acima do pico das chamas.
            # pico das chamas ~= flame_height_per_m * raio do fogo
            # (com HEIGHT_GAIN=1.6 no fire_markers: ~3.9; com 1.0: ~2.5)
            "flame_height_per_m": 4.0,
            "hover_margin": 1.0,   # folga acima do pico (m)
            # A altitude de aproximacao e fixada na deteção a partir do tamanho
            # do fogo nessa altura + esta folga de crescimento (raio, em m)
            "approach_growth_margin": 1.5,
            # Distancia horizontal ao fogo a partir da qual deixa de aproximar
            # e passa a ir para a altura de combate
            "engage_radius": 1.5,
            # Velocidades (m/s): normal na ronda, no combate e no regresso;
            # mais rapida a caminho do fogo, depois de o detetar
            "patrol_speed": 2.0,
            "approach_speed": 4.0,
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
        self.max_fightable = g("max_fightable_size")
        self.flame_per_m = g("flame_height_per_m")
        self.hover_margin = g("hover_margin")
        self.approach_margin = g("approach_growth_margin")
        self.engage_radius = g("engage_radius")
        self.patrol_speed = g("patrol_speed")
        self.approach_speed = g("approach_speed")
        self.home = (g("home_x"), g("home_y"), g("home_z"))
        self.patrol = self.build_patrol(
            g("x_min"), g("x_max"), g("y_min"), g("y_max"), g("lane_spacing"))

        self.state = PATROL
        self.wp_idx = 0
        self.drone_pos = None
        self.fire_est = None
        self.fire_locked = False
        self.hover_locked = None     # altura de combate fixada ao chegar
        self.approach_alt = None     # altitude de aproximacao (fixada na deteção)
        self.engaged = False         # ja esta junto ao fogo
        self.yaw_cmd = 0.0
        self.last_detect = None
        self._last_sent_goal = None

        self.reading = None          # leitura do sensor de fogo
        self.reading_t = 0.0
        self.true_intensity = None   # intensidade publicada pelo simulador
        self.true_t = 0.0
        self.size_reading = None     # tamanho estimado pela camara
        self.size_reading_t = 0.0
        self.true_size = None        # tamanho publicado pelo simulador
        self.true_size_t = 0.0
        self.last_size = None        # ultimo tamanho conhecido
        self.extinguish_start = None

        self.goto_client = (
            self.create_client(Vec4, "/uav1/control_manager/goto") if Vec4 else None)
        self.goal_pub = self.create_publisher(
            PoseStamped, str(self.get_parameter("goal_pose_topic").value), 10)
        self.warning_pub = self.create_publisher(String, "/fire/warning", 10)
        # Velocidade pretendida (m/s), lida pelo fake_drone
        self.speed_pub = self.create_publisher(Float32, "/uav1/mission/speed", 10)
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
        self.create_subscription(
            Float32, "/uav1/fire_sensor/size", self.size_reading_cb, 10)
        self.create_subscription(
            Float32, "/fire/size", self.true_size_cb, 10)
        self.create_timer(0.2, self.step)
        self.get_logger().info(
            f"Missao iniciada: ronda com {len(self.patrol)} waypoints a {self.patrol_h} m. "
            f"Limite de fogo combatível: raio {self.max_fightable:.1f} m.")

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

    def size_reading_cb(self, msg):
        self.size_reading = float(msg.data)
        self.size_reading_t = self.now()

    def true_size_cb(self, msg):
        self.true_size = float(msg.data)
        self.true_size_t = self.now()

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

    def current_size(self, now):
        # Camara primeiro; se o fogo nao estiver no campo de visao
        # (por exemplo, mesmo por baixo do drone), usa o valor do simulador
        size = None
        if self.size_reading is not None and now - self.size_reading_t < 1.0:
            size = self.size_reading
        elif self.true_size is not None and now - self.true_size_t < 1.0:
            size = self.true_size
        if size is not None:
            self.last_size = size
        return size

    def hover_target(self, now):
        """Altura (acima do chao do fogo) a que o drone combate: um pouco
        acima do pico das chamas, nunca abaixo de hover_height."""
        size = self.current_size(now)
        if size is None:
            size = self.last_size if self.last_size is not None else 0.0
        return max(self.hover_h, self.flame_per_m * size + self.hover_margin)

    def fire_too_big(self, now):
        """Verifica o tamanho do fogo em todos os ciclos desde que e detetado
        ate o drone ficar por cima dele. Como o fogo continua a crescer
        durante a aproximacao, o drone pode desistir a qualquer momento, antes
        de chegar la. Se for demasiado grande, publica um aviso e devolve True."""
        if self.fire_est is None:
            return False
        fx, fy, _ = self.fire_est
        size = self.current_size(now)
        if size is None:
            return False  # sem leitura valida: tenta outra vez no proximo ciclo
        if size <= self.max_fightable:
            return False
        text = (f"AVISO: fogo demasiado grande (raio {size:.1f} m > "
                f"{self.max_fightable:.1f} m) em ({fx:.1f}, {fy:.1f}). "
                f"Sem condicoes para combater. A regressar a base.")
        self.get_logger().warn(text)
        self.warning_pub.publish(String(data=text))
        return True

    def route_to(self, final, tol=0.5, cruise_min=0.0):
        """Sobe na vertical, cruza a altitude segura, desce na vertical."""
        px, py, pz = self.drone_pos
        # Se o destino for mais alto que a altitude segura (fogo grande),
        # cruza ja a essa altura
        cruise = max(self.safe_h, final[2], cruise_min)
        if math.hypot(final[0] - px, final[1] - py) <= tol:
            return final
        if pz < cruise - 0.3:
            return (px, py, cruise)
        return (final[0], final[1], cruise)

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
                size = self.current_size(now)
                if size is None:
                    size = self.last_size if self.last_size is not None else 0.0
                size = min(size + self.approach_margin, self.max_fightable)
                self.approach_alt = self.flame_per_m * size + self.hover_margin
                self.get_logger().info(
                    "Fogo detetado! Ronda interrompida, a aproximar "
                    f"a {self.approach_speed:.1f} m/s "
                    f"(altitude de aproximacao {self.approach_alt:.1f} m).")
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

        # Fogo demasiado grande (na deteção ou durante a aproximação):
        # avisa e volta a base sem chegar a ir para cima dele
        if (self.state == EXTINGUISH and not self.fire_locked
                and self.fire_too_big(now)):
            self.state = RETURN_HOME

        if self.state == EXTINGUISH:
            fx, fy, fz = self.fire_est
            # Na aproximacao a altura acompanha o tamanho do fogo; ao chegar
            # fica fixa, para o drone nao continuar a subir enquanto apaga
            h = (self.hover_locked if self.hover_locked is not None
                 else self.hover_target(now))
            final = (fx, fy, fz + h)
            # Aproximacao em diagonal: sobe a caminho do fogo, em vez de subir
            # tudo primeiro. Nunca fica abaixo da altitude segura.
            hdist = math.hypot(self.drone_pos[0] - fx, self.drone_pos[1] - fy)
            if hdist <= self.engage_radius:
                self.engaged = True
            if self.fire_locked or self.engaged:
                # Junto ao fogo: vai para a altura de combate e mantem-se
                target = final
            else:
                target = (fx, fy, max(self.safe_h, fz + self.approach_alt))
            aim = final
            over = math.dist(self.drone_pos, final) <= 0.5
            if over:
                self.fire_locked = True
                self.hover_locked = h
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

        # Mais rapido so na aproximacao ao fogo; junto ao fogo (engage e
        # combate), na ronda e no regresso usa a velocidade normal
        approaching = (self.state == EXTINGUISH
                       and not self.engaged and not self.fire_locked)
        speed = self.approach_speed if approaching else self.patrol_speed
        self.speed_pub.publish(Float32(data=float(speed)))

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