import math
import rclpy
from nav_msgs.msg import Odometry
from mrs_msgs.srv import Vec4
from rclpy.node import Node
from geometry_msgs.msg import Point, PoseStamped
from std_msgs.msg import Float32


class FirefighterMissionNode(Node):
    def __init__(self):
        super().__init__("firefighter_mission")
        self.goto_client = self.create_client(Vec4, '/uav1/control_manager/goto')
        self._last_sent_goal = None

        # Parâmetros de missão e segurança do drone
        self.declare_parameter("hover_height", 1.5)
        self.declare_parameter("arrival_threshold", 0.6)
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

    def mission_step(self):
        if self.fire_pos is None or self.fire_intensity is None:
            return

        # Decide o objetivo: ir para cima do foco se houver fogo, senão regressar à base
        if self.fire_intensity > 0.0:
            target = (
                self.fire_pos[0],
                self.fire_pos[1],
                max(self.fire_pos[2] + self.hover_height, self.hover_height),
            )
            state = "EXTINGUISHING"
        else:
            target = self.home_pos
            state = "RETURNING_HOME"

        goal_msg = PoseStamped()
        goal_msg.header.stamp = self.get_clock().now().to_msg()
        goal_msg.header.frame_id = "world"
        goal_msg.pose.position.x = target[0]
        goal_msg.pose.position.y = target[1]
        goal_msg.pose.position.z = target[2]
        goal_msg.pose.orientation.w = 1.0
        self.goal_pub.publish(goal_msg)
        
        goal = [float(target[0]), float(target[1]), float(target[2]), 0.0]

        # Evita reenviar o mesmo objetivo repetidamente no timer/callback
        if goal != self._last_sent_goal and self.goto_client.service_is_ready():
            req = Vec4.Request()
            req.goal = goal
            self._last_sent_goal = goal
            future = self.goto_client.call_async(req)
            future.add_done_callback(self._on_goto_response)

        dist_info = ""
        if self.drone_pos is not None:
            dist = math.dist(self.drone_pos, target)
            arrived = dist <= self.arrival_threshold
            dist_info = f" | dist={dist:.2f}m | chegou={arrived}"

        self.get_logger().info(
            f"[{state}] alvo=({target[0]:.1f}, {target[1]:.1f}, {target[2]:.1f}) "
            f"| fogo={self.fire_intensity:.1f}%{dist_info}"
        )
        
    def _on_goto_response(self, future):
        try:
            res = future.result()
            self.get_logger().info(f'Goto resposta: success={res.success}, msg="{res.message}"')
        except Exception as exc:
            self.get_logger().error(f'Falha na chamada goto: {exc}')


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