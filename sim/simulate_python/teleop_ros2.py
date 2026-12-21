"""Teleoperação do trote embutido (``--gait teleop``) por ROS 2.

- /cmd_vel (geometry_msgs/Twist): linear.x [m/s] e angular.z [rad/s] no frame do corpo (REP 103:
  x para a frente, z para cima, giro anti-horário positivo). São normalizados por --max-vx e
  --max-wz e entregues ao TrotGait.set_command. Sem mensagem por --cmd-timeout segundos, o
  comando volta a zero (o robô para em pé).
- /go2/sit (std_msgs/Bool): true deita o robô (pose baixa do stand_go2.py), false levanta.

O loop da simulação não roda o executor do rclpy; ``poll()`` (chamado a cada publicação, 50 Hz)
processa as mensagens pendentes com até POLL_MAX chamadas de spin_once sem espera (cada uma trata
no máximo um callback).
"""

import time

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

POLL_MAX = 8


class TeleopSubscriber:
    def __init__(self, node, gait, max_vx: float, max_wz: float, timeout: float):
        if not (max_vx > 0 and max_wz > 0):  # também recusa NaN
            raise ValueError("--max-vx e --max-wz precisam ser > 0")
        self.node = node
        self.gait = gait
        self.max_vx = max_vx
        self.max_wz = max_wz
        self.timeout = timeout
        self.last_cmd = None  # time.monotonic() da última /cmd_vel
        self.cmd_count = 0
        node.create_subscription(Twist, "cmd_vel", self._on_cmd_vel, 10)
        node.create_subscription(Bool, "go2/sit", self._on_sit, 10)
        node.get_logger().info(
            f"teleop: /cmd_vel (vx máx {max_vx} m/s, wz máx {max_wz} rad/s, timeout {timeout} s) e /go2/sit")

    def _on_cmd_vel(self, msg: Twist) -> None:
        self.gait.set_command(msg.linear.x / self.max_vx, msg.angular.z / self.max_wz)
        if self.cmd_count == 0 or (abs(msg.linear.x) + abs(msg.angular.z) > 0) != self._moving:
            self.node.get_logger().info(f"/cmd_vel: vx={msg.linear.x:.3f} m/s wz={msg.angular.z:.3f} rad/s")
        self._moving = abs(msg.linear.x) + abs(msg.angular.z) > 0
        self.last_cmd = time.monotonic()
        self.cmd_count += 1

    _moving = False

    def _on_sit(self, msg: Bool) -> None:
        if msg.data != self.gait.sit:
            self.node.get_logger().info("/go2/sit: deitar" if msg.data else "/go2/sit: levantar")
        self.gait.set_sit(msg.data)

    def poll(self) -> None:
        for _ in range(POLL_MAX):
            rclpy.spin_once(self.node, timeout_sec=0.0)
        if self.last_cmd is not None and time.monotonic() - self.last_cmd > self.timeout:
            self.gait.set_command(0.0, 0.0)
            self.last_cmd = None
            self._moving = False
