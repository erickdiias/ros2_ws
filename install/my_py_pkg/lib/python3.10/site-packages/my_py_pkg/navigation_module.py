import math
from geometry_msgs.msg import Twist
from .odometry_module import _normalize_angle


# ---------------------------------------------------------------------------
# Constantes de configuração (podem ser sobrescritas no construtor)
# ---------------------------------------------------------------------------

_DEF = dict(
    # Tolerâncias
    GOAL_TOL   = 0.30,   # metros — raio de chegada ao alvo
    MLINE_TOL  = 0.60,   # metros — largura da m-line para detecção de cruzamento
    # Obstáculos
    D_OBS      = 0.45,   # metros — distância mínima frontal para iniciar contorno
    WALL_DIST  = 0.60,   # metros — distância alvo ao seguir a parede lateral
    # Velocidades
    LIN        = 0.35,   # m/s    — velocidade linear de cruzeiro
    ANG        = 0.90,   # rad/s  — velocidade angular máxima
    # Bug2: limiares de saída
    LOS_FTICKS  = 15,    # ticks mínimos no contorno antes de sair por LoS
    MLINE_FTICKS = 25,   # ticks mínimos no contorno antes de sair pela m-line
    LOS_DIST_MARGIN  = 0.20,  # deve ser dist < hit_dist - margem
    MLINE_DIST_MARGIN = 0.30,
    # Detecção de travamento
    STUCK_FTICKS = 250,
    STUCK_DIST_EXCESS = 3.0,
    LOOP_FTICKS  = 150,
    LOOP_RADIUS  = 0.80,
    # Histerese de direção
    HYSTERESIS_TICKS = 30,
)


class Navigation:
    """
    Navegação autônoma por waypoints usando o algoritmo Bug2.

    Máquina de estados:
        GO_TO_GOAL  — move diretamente ao alvo usando controle proporcional
        WALL_FOLLOW — contorna obstáculos mantendo distância lateral constante

    Saída do contorno por:
        - Line-of-Sight (LoS): caminho livre e mais perto do alvo que o ponto de hit
        - M-Line: robô cruza a linha reta partida→alvo mais próximo do alvo
        - Anti-travamento: inverte direção ao detectar loop ou distância crescente
    """

    def __init__(
        self,
        odom_handler,
        laser_handler,
        publisher,
        logger,
        targets: list[tuple[float, float]] = None,
        **kwargs,
    ) -> None:
        self.odom  = odom_handler
        self.laser = laser_handler
        self.pub   = publisher
        self.log   = logger

        # Waypoints
        self.targets: list[tuple[float, float]] = targets or [(10.0, -6.0), (18.0, -0.2)]
        self.tidx: int = 0

        # Parâmetros (defaults + overrides)
        cfg = {**_DEF, **kwargs}
        for k, v in cfg.items():
            setattr(self, k, v)

        # Estado Bug2
        self.state: str   = 'GO_TO_GOAL'
        self.wdir: int    = 1          # +1 = esquerda, -1 = direita
        self.hit_dist: float   = 999.0
        self.hit_x: float      = 0.0
        self.hit_y: float      = 0.0
        self.min_dist_wf: float = 999.0
        self.fticks: int       = 0
        self.tick: int         = 0

        # M-line: ponto de partida do segmento atual
        self._ml_sx: float = odom_handler.x
        self._ml_sy: float = odom_handler.y

        # Histerese de direção
        self._last_leave_tick: int = -1000
        self._last_wdir: int       = 1

    # ------------------------------------------------------------------
    # Interface pública — chamada pelo timer do nó
    # ------------------------------------------------------------------

    def go_to(self) -> None:
        """Executa um ciclo de controle e publica Twist em /cmd_vel."""
        if not self.laser.ready or not self.odom.ready:
            return

        self.tick += 1
        cmd = Twist()

        # Todos os alvos alcançados
        if self.tidx >= len(self.targets):
            self.pub.publish(cmd)
            return

        dist, _, ga_r, ex, ey = self._goal_info()

        # ── Chegada ao alvo ────────────────────────────────────────────
        if ex < self.GOAL_TOL and ey < self.GOAL_TOL:
            self._on_goal_reached(cmd)
            return

        # ── Leituras do laser por setor ────────────────────────────────
        fm     = self.laser.sector_min(-25,   25)
        fleft  = self.laser.sector_min( 15,   60)
        fright = self.laser.sector_min(-60,  -15)
        sleft  = self.laser.sector_min( 60,  120)
        sright = self.laser.sector_min(-120, -60)

        # ── Máquina de estados ─────────────────────────────────────────
        if self.state == 'GO_TO_GOAL':
            cmd = self._state_go_to_goal(fm, fleft, fright, sleft, sright, ga_r, dist)
        else:
            cmd = self._state_wall_follow(fm, fleft, fright, sleft, sright, ga_r, dist)

        # ── Log periódico (a cada ~3 s) ────────────────────────────────
        if self.tick % 30 == 0:
            ml_tag = 'ML' if self._on_mline() else '--'
            self.log.info(
                f'[{self.state}] pos=({self.odom.x:.1f},{self.odom.y:.1f}) '
                f'dist={dist:.1f}m {ml_tag} fm={fm:.2f}'
            )

        self.pub.publish(cmd)

    # ------------------------------------------------------------------
    # Estados
    # ------------------------------------------------------------------

    def _state_go_to_goal(self, fm, fleft, fright, sleft, sright, ga_r, dist) -> Twist:
        if fm < self.D_OBS:
            self._enter_wall_follow(fleft, fright, sleft, sright, ga_r, dist)
            return self._follow_wall(fm, fleft, fright, sleft, sright)
        return self._drive_to_goal(ga_r, fm)

    def _state_wall_follow(self, fm, fleft, fright, sleft, sright, ga_r, dist) -> Twist:
        self.fticks += 1

        if dist < self.min_dist_wf:
            self.min_dist_wf = dist

        # ── Condições de saída ─────────────────────────────────────────
        los_ok = self._line_of_sight_to_goal(ga_r, dist)

        los_exit = (
            self.fticks > self.LOS_FTICKS
            and los_ok
            and dist < self.hit_dist - self.LOS_DIST_MARGIN
        )
        mline_exit = (
            self.fticks > self.MLINE_FTICKS
            and self._on_mline()
            and dist < self.hit_dist - self.MLINE_DIST_MARGIN
            and fm > self.D_OBS
        )
        stuck = (
            self.fticks > self.STUCK_FTICKS
            and dist > self.hit_dist + self.STUCK_DIST_EXCESS
        )
        back_to_hit = (
            self.fticks > self.LOOP_FTICKS
            and math.hypot(self.odom.x - self.hit_x, self.odom.y - self.hit_y) < self.LOOP_RADIUS
        )

        if los_exit:
            self._leave_wall_follow('LOS_EXIT', dist)
        elif mline_exit:
            self._leave_wall_follow('MLINE_EXIT', dist)
        elif stuck:
            self._reverse_wall_dir('STUCK', dist)
        elif back_to_hit:
            self._reverse_wall_dir('LOOP', dist)

        return self._follow_wall(fm, fleft, fright, sleft, sright)

    # ------------------------------------------------------------------
    # Transições de estado
    # ------------------------------------------------------------------

    def _enter_wall_follow(self, fleft, fright, sleft, sright, ga_r, dist) -> None:
        self.hit_dist    = dist
        self.hit_x       = self.odom.x
        self.hit_y       = self.odom.y
        self.min_dist_wf = dist
        self.fticks      = 0

        if self.tick - self._last_leave_tick < self.HYSTERESIS_TICKS:
            self.wdir = self._last_wdir
            reason = 'histerese'
        else:
            left_score  = min(sleft, fleft * 1.5)  + 1.5 * ga_r
            right_score = min(sright, fright * 1.5) - 1.5 * ga_r
            self.wdir   = 1 if left_score > right_score else -1
            reason = f'L={left_score:.2f} R={right_score:.2f}'

        self.state = 'WALL_FOLLOW'
        side = 'ESQ' if self.wdir == 1 else 'DIR'
        self.log.info(
            f'HIT ({self.odom.x:.1f},{self.odom.y:.1f}) d={dist:.1f}m '
            f'→ contorno pela {side} ({reason})'
        )

    def _leave_wall_follow(self, reason: str, dist: float) -> None:
        self.state = 'GO_TO_GOAL'
        self._ml_sx = self.odom.x
        self._ml_sy = self.odom.y
        self._last_leave_tick = self.tick
        self._last_wdir = self.wdir
        self.log.info(
            f'{reason} ({self.odom.x:.1f},{self.odom.y:.1f}) d={dist:.1f}m'
        )

    def _reverse_wall_dir(self, reason: str, dist: float) -> None:
        self.wdir       *= -1
        self.fticks      = 0
        self.hit_dist    = dist
        self.hit_x       = self.odom.x
        self.hit_y       = self.odom.y
        self.min_dist_wf = dist
        side = 'ESQ' if self.wdir == 1 else 'DIR'
        self.log.warn(
            f'{reason} ({self.odom.x:.1f},{self.odom.y:.1f}) d={dist:.1f}m '
            f'→ invertendo para {side}'
        )

    def _on_goal_reached(self, cmd: Twist) -> None:
        self.log.info(
            f'*** ALVO {self.tidx + 1}/{len(self.targets)} alcançado em '
            f'({self.odom.x:.2f},{self.odom.y:.2f}) ***'
        )
        self.tidx   += 1
        self.state   = 'GO_TO_GOAL'
        self._ml_sx  = self.odom.x
        self._ml_sy  = self.odom.y
        self.fticks  = 0

        if self.tidx >= len(self.targets):
            self.log.info('=== Todos os alvos alcançados! ===')

        self.pub.publish(cmd)

    # ------------------------------------------------------------------
    # Controle de movimento
    # ------------------------------------------------------------------

    def _drive_to_goal(self, ga_r: float, fm: float) -> Twist:
        """Controle proporcional direto ao alvo."""
        tw = Twist()
        speed_factor = max(0.3, min(1.0, fm / (2.0 * self.D_OBS)))

        if abs(ga_r) > math.radians(45):
            # Giro no lugar
            tw.linear.x  = 0.0
            tw.angular.z = self.ANG * (1.0 if ga_r > 0 else -1.0)
        elif abs(ga_r) > math.radians(15):
            # Curva apertada
            tw.linear.x  = self.LIN * 0.4 * speed_factor
            tw.angular.z = ga_r * 2.0
        else:
            # Reto com pequena correção
            tw.linear.x  = self.LIN * speed_factor
            tw.angular.z = ga_r * 1.5
        return tw

    def _follow_wall(self, fm, fleft, fright, sleft, sright) -> Twist:
        """Seguimento de parede com controle proporcional lateral."""
        tw   = Twist()
        turn = float(self.wdir)

        side_dist  = sright if self.wdir == 1 else sleft
        front_diag = fright if self.wdir == 1 else fleft

        if fm < 0.30:
            # Parede muito próxima à frente — giro no lugar
            tw.linear.x  = 0.0
            tw.angular.z = self.ANG * turn
        elif fm < self.D_OBS or front_diag < self.D_OBS * 0.8:
            # Obstáculo à frente/diagonal — recua e gira
            tw.linear.x  = 0.08
            tw.angular.z = self.ANG * 0.65 * turn
        elif side_dist < 0.30:
            # Muito perto da parede lateral — afasta
            tw.linear.x  = self.LIN * 0.3
            tw.angular.z = self.ANG * 0.5 * turn
        elif side_dist > self.WALL_DIST + 0.6:
            # Muito longe da parede lateral — aproxima
            tw.linear.x  = self.LIN * 0.4
            tw.angular.z = self.ANG * 0.4 * (-turn)
        else:
            # Controle proporcional: mantém WALL_DIST
            err = self.WALL_DIST - side_dist
            tw.linear.x  = self.LIN * 0.6
            tw.angular.z = err * 1.5 * turn
        return tw

    # ------------------------------------------------------------------
    # Geometria e utilidades internas
    # ------------------------------------------------------------------

    def _goal_info(self) -> tuple[float, float, float, float, float]:
        """
        Retorna (dist, ga_world, ga_robot, |dx|, |dy|) para o alvo atual.
        ga_robot é o ângulo ao alvo no referencial do robô (frame local).
        """
        tx, ty = self.targets[self.tidx]
        dx     = tx - self.odom.x
        dy     = ty - self.odom.y
        dist   = math.hypot(dx, dy)
        ga_w   = math.atan2(dy, dx)
        ga_r   = _normalize_angle(ga_w - self.odom.yaw)
        return dist, ga_w, ga_r, abs(dx), abs(dy)

    def _on_mline(self) -> bool:
        """Verifica se o robô está sobre a m-line (segmento partida→alvo)."""
        tx, ty = self.targets[self.tidx]
        sx, sy = self._ml_sx, self._ml_sy
        ll = math.hypot(tx - sx, ty - sy)
        if ll < 0.01:
            return True
        d = abs((ty - sy) * (self.odom.x - sx) - (tx - sx) * (self.odom.y - sy)) / ll
        return d < self.MLINE_TOL

    def _line_of_sight_to_goal(self, ga_r: float, dist: float) -> bool:
        """
        Verifica visibilidade direta ao alvo:
        setor de ±20° centrado na direção do alvo deve estar livre.
        """
        center_deg = math.degrees(ga_r)
        if abs(center_deg) > 120:
            return False
        sec_min = self.laser.sector_min(center_deg - 20.0, center_deg + 20.0)
        return sec_min > min(dist - 0.2, 3.0)
