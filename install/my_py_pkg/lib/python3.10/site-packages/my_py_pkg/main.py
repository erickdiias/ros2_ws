import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

from my_robot_navigation.odometry_module import OdometryHandler
from my_robot_navigation.laser_module    import LaserHandler
from my_robot_navigation.navigation_module import Navigation


# ---------------------------------------------------------------------------
# Configuração da missão — edite aqui
# ---------------------------------------------------------------------------

INITIAL_POSE = (-7.0, -7.0, math.radians(250))  # (x0, y0, theta0)

WAYPOINTS = [
    (7.0,  7.0),
    (7.0, -3.0),
]

NAV_PARAMS = dict(
    GOAL_TOL   = 0.30,
    D_OBS      = 0.45,
    WALL_DIST  = 0.60,
    LIN        = 0.35,
    ANG        = 0.90,
)

CONTROL_HZ = 10.0   # frequência do loop de controle


# ---------------------------------------------------------------------------
# Nó ROS2
# ---------------------------------------------------------------------------

class RobotNavigator(Node):
    """
    Nó ROS2 que orquestra os módulos de odometria, laser e navegação.

    Subscrições:
        /odom       (nav_msgs/Odometry)
        /base_scan  (sensor_msgs/LaserScan)

    Publicações:
        /cmd_vel    (geometry_msgs/Twist)
    """

    def __init__(self) -> None:
        super().__init__('robot_navigator')

        x0, y0, t0 = INITIAL_POSE

        # ── Módulos ────────────────────────────────────────────────────
        self.odom_handler  = OdometryHandler(x0=x0, y0=y0, theta0=t0)
        self.laser_handler = LaserHandler()

        # ── Interfaces ROS2 ────────────────────────────────────────────
        self.odom_sub  = self.create_subscription(
            Odometry, '/odom', self.odom_handler.odom_callback, 10
        )
        self.laser_sub = self.create_subscription(
            LaserScan, '/base_scan', self.laser_handler.laser_callback, 10
        )
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # ── Lógica de navegação ────────────────────────────────────────
        self.navigation = Navigation(
            odom_handler  = self.odom_handler,
            laser_handler = self.laser_handler,
            publisher     = self.cmd_pub,
            logger        = self.get_logger(),
            targets       = WAYPOINTS,
            **NAV_PARAMS,
        )

        # ── Timer de controle ──────────────────────────────────────────
        self.timer = self.create_timer(1.0 / CONTROL_HZ, self.navigation.go_to)

        self.get_logger().info('=== RobotNavigator iniciado ===')
        self.get_logger().info(f'Pose inicial : ({x0}, {y0})  θ={math.degrees(t0):.0f}°')
        self.get_logger().info(f'Waypoints    : {WAYPOINTS}')


# ---------------------------------------------------------------------------
# Entry-point
# ---------------------------------------------------------------------------

def main(args=None) -> None:
    rclpy.init(args=args)
    node = RobotNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Encerrado pelo usuário.')
    finally:
        # Para o robô de forma segura antes de encerrar
        try:
            node.cmd_pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
