import math
from sensor_msgs.msg import LaserScan


class LaserHandler:
    """
    Manipula dados do sensor laser (LiDAR).

    Além de armazenar as leituras brutas, oferece métodos utilitários
    para consultar distâncias mínimas em setores angulares — necessário
    para o algoritmo de desvio de obstáculos e seguimento de parede.
    """

    def __init__(self) -> None:
        self.ranges: list[float] = []
        self._angle_min: float   = 0.0
        self._angle_inc: float   = 0.0

    # ------------------------------------------------------------------
    # Callback ROS2
    # ------------------------------------------------------------------

    def laser_callback(self, msg: LaserScan) -> None:
        """Recebe mensagem do laser e armazena os dados."""
        self.ranges      = list(msg.ranges)
        self._angle_min  = msg.angle_min
        self._angle_inc  = msg.angle_increment

    # ------------------------------------------------------------------
    # Utilitários
    # ------------------------------------------------------------------

    @property
    def ready(self) -> bool:
        """Retorna True se já há leituras disponíveis."""
        return len(self.ranges) > 0

    def sector_min(self, deg_min: float, deg_max: float) -> float:
        """
        Retorna a menor leitura válida entre deg_min e deg_max graus
        (relativos à frente do robô, positivo = esquerda).

        Leituras inválidas (inf, nan, < 5 cm, > 30 m) são ignoradas.
        Retorna 999.0 se não houver leituras válidas no setor.
        """
        if not self.ready or self._angle_inc == 0.0:
            return 999.0

        i1 = self._angle_to_idx(math.radians(deg_min))
        i2 = self._angle_to_idx(math.radians(deg_max))
        if i1 > i2:
            i1, i2 = i2, i1

        valid = [
            r for r in self.ranges[i1 : i2 + 1]
            if 0.05 < r < 30.0 and math.isfinite(r)
        ]
        return min(valid) if valid else 999.0

    def _angle_to_idx(self, angle_rad: float) -> int:
        """Converte ângulo em radianos para índice no array de ranges."""
        if self._angle_inc == 0.0:
            return 0
        idx = int(round((angle_rad - self._angle_min) / self._angle_inc))
        return max(0, min(len(self.ranges) - 1, idx))

    def __repr__(self) -> str:
        return f"LaserHandler(rays={len(self.ranges)}, ready={self.ready})"
