"""논문(Jeong, 2026) 종방향 군집주행 제어기. ROS 의존성 없음: controller_manager가 매 주기 step()을 부른다.

차량 번호는 논문과 같다.
    0    : 가상 선두. 기준 신호 y0(t)만 있고 실제 차량은 없다.
    1    : 첫 번째 실제 차량 (LeaderController). y0를 스스로 만들어 추종한다.
    2 .. : 후속 차량 (FollowerController). 앞차들의 출력을 통신으로 받는다.

분산 제어 입력. 논문 식 (6), (9), (21), (26)은 모두 아래 한 식의 특수한 경우다.
    u_i = k * sum_{j in P_i} (y_j - y_i),    P_i = {max(0, i - m), ..., i - 1}
    m = 1: PF,  m = 2: TPF,  m: mPF

속도 명령으로 구동되는 차량 v = g / (tau s + 1) * v_cmd (g: DC gain) 위에서의 구현.
    passive         (3장, y = 속도): v_cmd = (alpha u + beta int(u)) / g
                                     -> u -> v = (alpha s + beta) / (s (tau s + 1))        식 (20)
    passivity_short (4장, y = 위치): v_cmd = int(u - kv v)
                                     -> u -> p = g / (s (tau s^2 + s + g kv))              4.3.1절
"""
from dataclasses import dataclass, fields
import math

PASSIVE = 'passive'
PASSIVITY_SHORT = 'passivity_short'

IDLE = 'IDLE'    # 시작 전. 속도 명령 0, 적분기 0
ARMED = 'ARMED'  # 시작 명령을 받고 대기 중. 속도 명령 0. 모든 차량이 0으로 되돌린 주행 거리가 서로에게 도착하기를 기다린다
RUN = 'RUN'      # 실험 중
STOP = 'STOP'    # 정지 명령 또는 통신 두절. stop_decel로 감속해 멈춘다. 다시 start해야 움직인다

START_DELAY = 0.5         # ARMED로 기다리는 시간 [s]. 차량마다 시작 명령을 받는 시각의 차이와 통신 지연보다 길어야 한다
START_MAX_DISTANCE = 2.0  # passivity_short: 출발할 때 앞차의 주행 거리가 이보다 크면 이전 실험의 값으로 보고 출발하지 않는다 [m]


@dataclass
class PlatoonParams:
    """pltn_params.yaml의 값. 단위는 SI."""
    scheme: str                  # 'passive' | 'passivity_short'
    vehicle_index: int           # 1 = 첫 차량, 2.. = 후속 차량
    num_predecessors: int        # m. 1 = PF, 2 = TPF
    k: float                     # 분산 제어 이득

    # 식별한 차량 모델 v = dc_gain / (tau s + 1) * v_cmd
    tau: float
    dc_gain: float

    # passive: 직렬 PD K(s) = alpha s + beta
    alpha: float
    beta: float
    # passivity_short: 국소 속도 피드백 a_d = u - kv v
    kv: float

    # 기준 신호 (가상 선두). 1번 차량만 쓴다
    ref_scale: float             # passive: 논문 r(t) [m/s]에 곱하는 배율
    ref_filter_tau: float        # passive: r(t)에 거는 1차 저역통과 시정수 [s]
    ref_cruise_speed: float      # passivity_short: 순항 속도 [m/s]
    ref_sine_amplitude: float    # passivity_short: 위치 섭동 진폭 [m]
    ref_sine_omega: float        # passivity_short: 섭동 각주파수 [rad/s]
    ref_sine_start: float        # passivity_short: 섭동 시작 시각 [s]
    ref_sine_end: float          # passivity_short: 섭동 종료 시각 [s]

    # 안전
    v_cmd_max: float             # 속도 명령 상한 [m/s]. 닿으면 선형 모델이 깨지므로 닿지 않게 실험을 설계한다
    stop_decel: float            # STOP 상태의 감속도 [m/s^2]
    predecessor_timeout: float   # 앞차 출력이 이보다 오래되면 STOP [s]

    @classmethod
    def from_dict(cls, values):
        names = {f.name for f in fields(cls)}
        unknown, missing = set(values) - names, names - set(values)
        if unknown or missing:
            raise ValueError(f'pltn_params: unknown keys {sorted(unknown)}, missing keys {sorted(missing)}')
        params = cls(**values)
        params.validate()
        return params

    def validate(self):
        if self.scheme not in (PASSIVE, PASSIVITY_SHORT):
            raise ValueError(f"scheme must be '{PASSIVE}' or '{PASSIVITY_SHORT}', got {self.scheme!r}")
        if self.vehicle_index < 1:
            raise ValueError('vehicle_index starts at 1 (0 is the virtual leader)')
        if self.num_predecessors < 1:
            raise ValueError('num_predecessors must be >= 1')
        for name in ('k', 'tau', 'dc_gain', 'v_cmd_max', 'stop_decel', 'predecessor_timeout'):
            if not getattr(self, name) > 0.0:
                raise ValueError(f'{name} must be positive')


def predecessor_indices(vehicle_index, num_predecessors):
    """P_i: i번 차량이 듣는 앞차 번호. 예) i = 2, m = 2 -> [0, 1],  i = 4, m = 2 -> [2, 3]."""
    return list(range(max(0, vehicle_index - num_predecessors), vehicle_index))


def passivity_shortage(dc_gain, tau, kv):
    """식 (35): G(s) = g / (s (tau s^2 + s + g kv))의 passivity-shortage 정도 epsilon."""
    a = min(dc_gain * kv * tau, 0.5)
    return 2.0 * dc_gain * tau ** 2 / (a * (2.0 * dc_gain * kv * tau - a))


def design_report(params):
    """이득이 논문의 충분조건 안에 있는지 확인한다. (조건 만족 여부, 설명 줄 목록)을 돌려준다."""
    m, lines, ok = params.num_predecessors, [], True
    if params.scheme == PASSIVE:
        bound = params.beta * params.tau
        ok = params.alpha >= bound and params.alpha >= 0.0 and params.beta >= 0.0
        lines.append(f'Lemma 3: alpha >= beta*tau  ->  {params.alpha:.3f} >= {bound:.3f}: {"OK" if ok else "VIOLATED"}')
        lines.append(f'Theorem {1 if m == 1 else 2}: any k > 0, guaranteed '
                     + ('||e_i|| <= ||e_(i-1)||' if m == 1 else f'||e_i|| <= ||e_1|| / {m}'))
    else:
        if params.kv <= 0.0:
            return False, ['kv must be positive']
        eps = passivity_shortage(params.dc_gain, params.tau, params.kv)
        k_max = 1.0 / (m * eps)
        ok = params.k <= k_max and m <= 2
        lines.append(f'eq. (35): epsilon = {eps:.4f}')
        if m <= 2:
            lines.append(f'Theorem {3 if m == 1 else 4}: k <= 1/({m if m > 1 else ""}eps) = {k_max:.3f}, '
                         f'k = {params.k:.3f}: {"OK" if ok else "VIOLATED"}')
        else:
            lines.append(f'm = {m}: the thesis only covers PF and TPF for passivity-short platoons')
    return ok, lines


# ---------------------------------------------------------------------------------------------------------------------
# 기준 신호 (가상 선두, 0번)
# ---------------------------------------------------------------------------------------------------------------------
class VelocityReference:
    """3장 3.3.3절: r(t) = 2.5t (0~10 s), 30 (10~20 s), 25 (20 s~) [m/s]에 배율을 곱하고 1차 저역통과시킨 y0 = v0."""

    def __init__(self, scale, filter_tau):
        self.scale, self.filter_tau = scale, filter_tau
        self.reset()

    def reset(self):
        self.t, self.p, self.v = 0.0, 0.0, 0.0

    def raw(self, t):
        if t < 0.0:
            return 0.0
        if t < 10.0:
            return 2.5 * t * self.scale
        if t < 20.0:
            return 30.0 * self.scale
        return 25.0 * self.scale

    def step(self, dt):
        self.t += dt
        self.v += (1.0 - math.exp(-dt / self.filter_tau)) * (self.raw(self.t) - self.v)
        self.p += self.v * dt
        return self.p, self.v


class PositionReference:
    """4장 4.3.2절: 순항 -> 사인 섭동 -> 순항하는 위치 y0 = p0. 논문 값의 1/10이 기본 (20 m/s -> 2 m/s, 2 m -> 0.2 m)."""

    def __init__(self, cruise_speed, amplitude, omega, sine_start, sine_end):
        self.cruise_speed, self.amplitude, self.omega = cruise_speed, amplitude, omega
        self.sine_start, self.sine_end = sine_start, sine_end
        self.reset()

    def reset(self):
        self.t = 0.0

    def step(self, dt):
        self.t += dt
        p, v = self.cruise_speed * self.t, self.cruise_speed
        if self.sine_start <= self.t < self.sine_end:
            phase = self.omega * (self.t - self.sine_start)
            p += self.amplitude * math.sin(phase)
            v += self.amplitude * self.omega * math.cos(phase)
        return p, v


# ---------------------------------------------------------------------------------------------------------------------
# 제어기
# ---------------------------------------------------------------------------------------------------------------------
@dataclass
class VehicleOutput:
    """한 차량(또는 가상 선두)의 출력. age는 받은 뒤 지난 시간 [s]."""
    p: float     # 출발 후 주행 거리 [m]
    v: float     # 속도 [m/s]
    age: float = 0.0


@dataclass
class PlatoonCommand:
    v_cmd: float               # /drive로 내보낼 속도 명령 [m/s]
    u: float = 0.0             # 분산 제어 입력 u_i
    e: float = 0.0             # e_i = y_(i-1) - y_i
    e_l2: float = 0.0          # ||e_i||_L2[0,t]
    saturated: bool = False    # 속도 명령이 0 또는 v_cmd_max에 걸림
    state: str = IDLE
    leader: VehicleOutput = None   # 1번 차량만: 가상 선두의 (p0, v0)


class PlatoonController:
    """선두·후속 공통 부분: 상태 전환, u_i 계산, 속도 명령 생성."""

    def __init__(self, params):
        self.params = params
        self.predecessors = predecessor_indices(params.vehicle_index, params.num_predecessors)
        self.state, self.stop_reason = IDLE, ''
        self._reset()

    def _reset(self):
        self.v_cmd = 0.0
        self.integral = 0.0      # passive: int(u)
        self.e_sq = 0.0          # int(e^2)
        self.wait = 0.0          # ARMED로 더 기다릴 시간 [s]

    def start(self, delay=0.0):
        """정지 상태에서 부른다 (논문의 영 초기조건). delay [s] 동안 ARMED로 기다린 뒤 RUN이 된다."""
        self._reset()
        self.wait = delay
        self.state, self.stop_reason = (ARMED if delay > 0.0 else RUN), ''

    def stop(self, reason='stop command'):
        if self.state in (ARMED, RUN):
            self.state, self.stop_reason = STOP, reason

    def step(self, dt, p, v, outputs):
        """dt [s], 자기 주행 거리 p [m]와 속도 v [m/s], outputs = {차량 번호: VehicleOutput}."""
        prm = self.params
        if self.state == ARMED:
            self.wait -= dt
            if self.wait > 0.0:
                return PlatoonCommand(v_cmd=0.0, state=ARMED)
            self.state = RUN
            if prm.scheme == PASSIVITY_SHORT:
                old = [j for j in self.predecessors if j in outputs and abs(outputs[j].p) > START_MAX_DISTANCE]
                if old:
                    self.stop(f'vehicle(s) {old} still send the distance of the previous run, '
                              'did they receive the start command?')

        if self.state == RUN:
            stale = [j for j in self.predecessors
                     if j not in outputs or outputs[j].age > prm.predecessor_timeout]
            if stale:
                self.stop(f'no fresh output from vehicle(s) {stale}')

        if self.state != RUN:
            # IDLE이면 이미 0. STOP이면 0까지 일정 감속
            self.v_cmd = max(0.0, self.v_cmd - prm.stop_decel * dt)
            return PlatoonCommand(v_cmd=self.v_cmd, e_l2=math.sqrt(self.e_sq), state=self.state)

        passive = prm.scheme == PASSIVE
        y = v if passive else p
        y_pred = {j: (outputs[j].v if passive else outputs[j].p) for j in self.predecessors}

        u = prm.k * sum(y_j - y for y_j in y_pred.values())
        e = y_pred[prm.vehicle_index - 1] - y
        self.e_sq += e * e * dt

        if passive:
            integral = self.integral + u * dt
            raw = (prm.alpha * u + prm.beta * integral) / prm.dc_gain
            # 포화된 방향으로는 더 적분하지 않는다 (anti-windup)
            if not ((raw > prm.v_cmd_max and u > 0.0) or (raw < 0.0 and u < 0.0)):
                self.integral = integral
        else:
            raw = self.v_cmd + (u - prm.kv * v) * dt

        v_cmd = min(max(raw, 0.0), prm.v_cmd_max)
        saturated = v_cmd != raw
        self.v_cmd = v_cmd
        return PlatoonCommand(v_cmd=v_cmd, u=u, e=e, e_l2=math.sqrt(self.e_sq), saturated=saturated, state=RUN)


class LeaderController(PlatoonController):
    """1번 차량: 가상 선두 y0(t)를 직접 만들어 u_1 = k (y0 - y1)로 추종한다."""

    def __init__(self, params):
        if params.vehicle_index != 1:
            raise ValueError('LeaderController is vehicle 1')
        super().__init__(params)
        if params.scheme == PASSIVE:
            self.reference = VelocityReference(params.ref_scale, params.ref_filter_tau)
        else:
            self.reference = PositionReference(params.ref_cruise_speed, params.ref_sine_amplitude,
                                               params.ref_sine_omega, params.ref_sine_start, params.ref_sine_end)
        self.leader = VehicleOutput(0.0, 0.0)

    def start(self, delay=0.0):
        self.reference.reset()
        self.leader = VehicleOutput(0.0, 0.0)
        super().start(delay)

    def step(self, dt, p, v, outputs=None):
        if self.state == RUN:
            self.leader = VehicleOutput(*self.reference.step(dt))
        # RUN이 아니면 y0를 멈춘 값으로 둔다: 후속 차량이 계속 달려 나가지 않도록
        command = super().step(dt, p, v, {0: self.leader})
        command.leader = self.leader if self.state == RUN else VehicleOutput(self.leader.p, 0.0)
        return command


class FollowerController(PlatoonController):
    """i >= 2번 차량: 통신으로 받은 앞차 출력으로 u_i = k sum_j (y_j - y_i)."""

    def __init__(self, params):
        if params.vehicle_index < 2:
            raise ValueError('FollowerController is vehicle 2 or later')
        super().__init__(params)


def make_controller(params):
    return LeaderController(params) if params.vehicle_index == 1 else FollowerController(params)


class DistanceTracker:
    """프레넷 s (트랙 한 바퀴마다 0으로 돌아감)를 이어 붙여 출발 후 주행 거리로 만든다."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.traveled, self._last_s = 0.0, None

    def update(self, s, track_length):
        if self._last_s is not None:
            ds = s - self._last_s
            if ds < -0.5 * track_length:
                ds += track_length
            elif ds > 0.5 * track_length:
                ds -= track_length
            self.traveled += ds
        self._last_s = s
        return self.traveled
