"""Longitudinal platoon controller of the thesis (Jeong, 2026). No ROS dependency: controller_manager calls step() every
control cycle.

The vehicles are numbered as in the thesis.
    0    : virtual leader. Only the reference signal y0(t), there is no such vehicle.
    1    : first real vehicle (LeaderController). Generates y0 itself and tracks it.
    2 .. : followers (FollowerController). Receive the outputs of the vehicles ahead over the network.

Distributed control input. Equations (6), (9), (21) and (26) of the thesis are all special cases of
    u_i = k * sum_{j in P_i} (y_j - y_i),    P_i = {max(0, i - m), ..., i - 1}
    m = 1: PF,  m = 2: TPF,  any m: mPF

Implementation on a vehicle driven by speed commands, v = g / (tau s + 1) * v_cmd (g: DC gain).
    passive         (Chapter 3, y = speed):    v_cmd = (alpha u + beta int(u)) / g
                                               -> u -> v = (alpha s + beta) / (s (tau s + 1))   eq. (20)
    passivity_short (Chapter 4, y = position): v_cmd = int(u - kv v)
                                               -> u -> p = g / (s (tau s^2 + s + g kv))         Section 4.3.1
"""
from dataclasses import dataclass, fields
import math

PASSIVE = 'passive'
PASSIVITY_SHORT = 'passivity_short'

IDLE = 'IDLE'    # before the start: speed command 0, integrators 0
ARMED = 'ARMED'  # start command received, speed command 0: waits until the distances that every vehicle has reset to 0
                 # have reached the others
RUN = 'RUN'      # experiment running
STOP = 'STOP'    # stop command or a fault, e.g. lost communication: decelerates at stop_decel to standstill. Only a new
                 # start leaves it

START_DELAY = 0.5         # time in ARMED [s]. Must exceed the communication delay plus the spread of the times at which
                          # the vehicles receive the start command
START_MAX_DISTANCE = 2.0  # [m] passivity_short: a predecessor that reports more than this at the start still sends the
                          # distance of the previous run, so the vehicle does not start


@dataclass
class PlatoonParams:
    """Values of pltn_params.yaml, in SI units."""
    scheme: str                  # 'passive' | 'passivity_short'
    vehicle_index: int           # 1 = first vehicle, 2.. = followers
    num_predecessors: int        # m. 1 = PF, 2 = TPF
    k: float                     # distributed control gain

    # identified vehicle model v = dc_gain / (tau s + 1) * v_cmd
    tau: float
    dc_gain: float

    # passive: series PD K(s) = alpha s + beta
    alpha: float
    beta: float
    # passivity_short: local speed feedback a_d = u - kv v
    kv: float

    # reference signal (virtual leader), used by vehicle 1 only
    ref_scale: float             # passive: scale of the r(t) [m/s] of the thesis
    ref_filter_tau: float        # passive: time constant of the first-order low-pass on r(t) [s]
    ref_cruise_speed: float      # passivity_short: cruise speed [m/s]
    ref_sine_amplitude: float    # passivity_short: amplitude of the position perturbation [m]
    ref_sine_omega: float        # passivity_short: angular frequency of the perturbation [rad/s]
    ref_sine_start: float        # passivity_short: start time of the perturbation [s]
    ref_sine_end: float          # passivity_short: end time of the perturbation [s]

    # safety
    v_cmd_max: float             # upper limit of the speed command [m/s]. Design the experiment so that it is never
                                 # reached: the linear model does not hold there
    stop_decel: float            # deceleration in STOP [m/s^2]
    predecessor_timeout: float   # STOP when the output of a predecessor is older than this [s]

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
    """P_i: the vehicles that vehicle i listens to, e.g. i = 2, m = 2 -> [0, 1] and i = 4, m = 2 -> [2, 3]."""
    return list(range(max(0, vehicle_index - num_predecessors), vehicle_index))


def passivity_shortage(dc_gain, tau, kv):
    """eq. (35): passivity-shortage index epsilon of G(s) = g / (s (tau s^2 + s + g kv))."""
    a = min(dc_gain * kv * tau, 0.5)
    return 2.0 * dc_gain * tau ** 2 / (a * (2.0 * dc_gain * kv * tau - a))


def design_report(params):
    """Checks the gains against the sufficient conditions of the thesis. Returns (satisfied, list of report lines)."""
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
# Reference signal (virtual leader, vehicle 0)
# ---------------------------------------------------------------------------------------------------------------------
class VelocityReference:
    """Section 3.3.3: y0 = v0 is r(t) = 2.5t (0-10 s), 30 (10-20 s), 25 (from 20 s) [m/s], scaled and passed through a
    first-order low-pass."""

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
    """Section 4.3.2: position y0 = p0 that cruises, with a sinusoidal perturbation in between. The default is 1/10 of
    the thesis values (20 m/s -> 2 m/s, 2 m -> 0.2 m)."""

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
# Controllers
# ---------------------------------------------------------------------------------------------------------------------
@dataclass
class VehicleOutput:
    """Output of a vehicle or of the virtual leader. age: time since it was received [s]."""
    p: float     # distance traveled since the start [m]
    v: float     # speed [m/s]
    age: float = 0.0


@dataclass
class PlatoonCommand:
    v_cmd: float               # speed command for /drive [m/s]
    u: float = 0.0             # distributed control input u_i
    e: float = 0.0             # e_i = y_(i-1) - y_i
    e_l2: float = 0.0          # ||e_i||_L2[0,t]
    saturated: bool = False    # the speed command is clipped at 0 or v_cmd_max
    state: str = IDLE
    leader: VehicleOutput = None   # vehicle 1 only: (p0, v0) of the virtual leader


class PlatoonController:
    """Common part of the leader and the followers: state transitions, u_i and the speed command."""

    def __init__(self, params):
        self.params = params
        self.predecessors = predecessor_indices(params.vehicle_index, params.num_predecessors)
        self.state, self.stop_reason = IDLE, ''
        self._reset()

    def _reset(self):
        self.v_cmd = 0.0
        self.integral = 0.0      # passive: int(u)
        self.e_sq = 0.0          # int(e^2)
        self.wait = 0.0          # time left in ARMED [s]

    def start(self, delay=0.0):
        """Call at standstill (zero initial conditions in the thesis). Goes to RUN after delay [s] in ARMED."""
        self._reset()
        self.wait = delay
        self.state, self.stop_reason = (ARMED if delay > 0.0 else RUN), ''

    def stop(self, reason='stop command'):
        if self.state in (ARMED, RUN):
            self.state, self.stop_reason = STOP, reason

    def step(self, dt, p, v, outputs):
        """dt [s], own distance traveled p [m] and speed v [m/s], outputs = {vehicle number: VehicleOutput}."""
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
            # already 0 in IDLE, constant deceleration to 0 in STOP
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
            # anti-windup: no further integration in the direction of the saturation
            if not ((raw > prm.v_cmd_max and u > 0.0) or (raw < 0.0 and u < 0.0)):
                self.integral = integral
        else:
            raw = self.v_cmd + (u - prm.kv * v) * dt

        v_cmd = min(max(raw, 0.0), prm.v_cmd_max)
        saturated = v_cmd != raw
        self.v_cmd = v_cmd
        return PlatoonCommand(v_cmd=v_cmd, u=u, e=e, e_l2=math.sqrt(self.e_sq), saturated=saturated, state=RUN)


class LeaderController(PlatoonController):
    """Vehicle 1: generates the virtual leader y0(t) itself and tracks it with u_1 = k (y0 - y1)."""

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
        # outside RUN y0 is held at standstill, so that the followers do not keep driving
        command = super().step(dt, p, v, {0: self.leader})
        command.leader = self.leader if self.state == RUN else VehicleOutput(self.leader.p, 0.0)
        return command


class FollowerController(PlatoonController):
    """Vehicles i >= 2: u_i = k sum_j (y_j - y_i) with the received outputs of the predecessors."""

    def __init__(self, params):
        if params.vehicle_index < 2:
            raise ValueError('FollowerController is vehicle 2 or later')
        super().__init__(params)


def make_controller(params):
    return LeaderController(params) if params.vehicle_index == 1 else FollowerController(params)


class DistanceTracker:
    """Distance traveled since the start, unwrapped from the Frenet s, which returns to 0 every lap."""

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
