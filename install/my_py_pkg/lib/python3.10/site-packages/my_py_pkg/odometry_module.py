import math
from nav_msgs.msg import Odometry


class OdometryHandler:
    """
    Manipula dados de odometria do ROS2.

    Suporta uma pose inicial (x0, y0, theta0) para referenciar
    as coordenadas do robô no frame do mundo, compensando o offset
    entre a origem do odômetro e a posição real de partida.
    """

    def __init__(self, x0: float = 0.0, y0: float = 0.0, theta0: float = 0.0):
        # Pose inicial no frame do mundo
        self.x0 = x0
        self.y0 = y0
        self.theta0 = theta0

        # Pose atual no frame do mundo (atualizada pelo callback)
        self.x: float = x0
        self.y: float = y0
        self.yaw: float = theta0

        # Referência inicial do odômetro (capturada no primeiro callback)
        self._ox0: float = 0.0
        self._oy0: float = 0.0
        self._ot0: float = 0.0
        self._first_msg: bool = True

    # ------------------------------------------------------------------
    # Callback ROS2
    # ------------------------------------------------------------------

    def odom_callback(self, msg: Odometry) -> None:
        """Recebe mensagem de odometria e atualiza a pose no frame do mundo."""
        ox = msg.pose.pose.position.x
        oy = msg.pose.pose.position.y
        ot = 2.0 * math.atan2(
            msg.pose.pose.orientation.z,
            msg.pose.pose.orientation.w,
        )

        if self._first_msg:
            self._ox0 = ox
            self._oy0 = oy
            self._ot0 = ot
            self._first_msg = False

        # Deslocamento no frame do odômetro
        dx = ox - self._ox0
        dy = oy - self._oy0

        # Rotação para o frame do mundo
        a = self.theta0 - self._ot0
        self.x   = self.x0 + math.cos(a) * dx - math.sin(a) * dy
        self.y   = self.y0 + math.sin(a) * dx + math.cos(a) * dy
        self.yaw = _normalize_angle(ot - self._ot0 + self.theta0)

    # ------------------------------------------------------------------
    # Utilitários
    # ------------------------------------------------------------------

    @property
    def ready(self) -> bool:
        """Retorna True após o primeiro callback ter sido recebido."""
        return not self._first_msg

    def __repr__(self) -> str:
        return (
            f"OdometryHandler(x={self.x:.2f}, y={self.y:.2f}, "
            f"yaw={math.degrees(self.yaw):.1f}°)"
        )


def _normalize_angle(a: float) -> float:
    """Normaliza um ângulo para o intervalo [-pi, pi]."""
    while a >  math.pi: a -= 2.0 * math.pi
    while a < -math.pi: a += 2.0 * math.pi
    return a
