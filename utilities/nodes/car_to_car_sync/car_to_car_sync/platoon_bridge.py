"""Copy the platoon topics (/platoon/*) between the ROS domains of the platoon.

Vehicle i runs in ROS_DOMAIN_ID base_domain + i (41..45), the base station in base_domain (40).
Each topic is taken from the domain of the machine that publishes it and republished here under the same
name: a message crosses one bridge only, and no domain gets a second publisher of the same topic.

role car, on vehicle i (i = vehicle_index of stack_master/config/$RACECAR_VERSION/pltn_params.yaml):
    /platoon/veh{j}/state for every j < i from the domain of vehicle j, as the controller subscribes to all of
    them (veh0, the virtual leader, from vehicle 1, which makes it itself), and /platoon/start from the base station.
role base, on the base station:
    /platoon/veh{i}/state, control and e_l2 of every vehicle and /platoon/veh0/state, to record the whole
    platoon on one clock.

The other machines are reached through the local zenoh router: stack_master/scripts/run_zenoh.sh <IP> ...
On the base station, with ROS_DOMAIN_ID=40:
    ros2 bag record -e '/platoon/.*'
    ros2 topic pub -1 -w 6 /platoon/start std_msgs/msg/Bool "{data: true}"   # waits for 5 bridges + the recorder
"""
import os
import signal
import threading
import time
from dataclasses import dataclass
from typing import Optional

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Vector3Stamped
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, Float64

START_TOPIC = '/platoon/start'
QOS_DEPTH = 10            # as in controller_manager
LOST_AFTER = 1.0          # [s] without messages on a periodic topic: reported as lost
REPORT_MISSING_AFTER = 5.0  # [s] after startup: report the periodic topics that never arrived


@dataclass
class Route:
    domain: int                   # ROS domain the topic is taken from
    topic: str
    msg_type: type
    periodic: bool = True         # published every control cycle (40 Hz). /platoon/start is not
    last: Optional[float] = None  # time.monotonic() of the last message
    alive: bool = False


def source_domain(base_domain, j):
    """Domain of the vehicle that publishes /platoon/veh{j}/*. Vehicle 1 also publishes veh0, the virtual leader."""
    return base_domain + max(j, 1)


def car_routes(base_domain, index):
    # vehicle 1 makes veh0 itself: copying it from its own domain would feed every copy back into itself
    routes = [Route(source_domain(base_domain, j), f'/platoon/veh{j}/state', Vector3Stamped)
              for j in range(index) if source_domain(base_domain, j) != base_domain + index]
    routes.append(Route(base_domain, START_TOPIC, Bool, periodic=False))
    return routes


def base_routes(base_domain, num_vehicles):
    routes = [Route(source_domain(base_domain, 0), '/platoon/veh0/state', Vector3Stamped)]
    for i in range(1, num_vehicles + 1):
        routes += [Route(base_domain + i, f'/platoon/veh{i}/state', Vector3Stamped),
                   Route(base_domain + i, f'/platoon/veh{i}/control', Vector3Stamped),
                   Route(base_domain + i, f'/platoon/veh{i}/e_l2', Float64)]
    return routes


def read_vehicle_index(racecar_version):
    """vehicle_index of stack_master/config/<racecar_version>/pltn_params.yaml, the file the controller reads."""
    path = os.path.join(get_package_share_directory('stack_master'), 'config', racecar_version, 'pltn_params.yaml')
    try:
        with open(path) as f:
            return int(yaml.safe_load(f)['vehicle_index'])
    except (OSError, KeyError, TypeError, ValueError) as e:
        raise SystemExit(f'platoon_bridge: no vehicle_index in {path} ({e}). '
                         'Set RACECAR_VERSION or the vehicle_index parameter')


class PlatoonBridge(Node):
    def __init__(self):
        super().__init__('platoon_bridge')
        role = self.declare_parameter('role', 'car').value
        base_domain = self.declare_parameter('base_domain', 40).value
        index = self.declare_parameter('vehicle_index', 0).value   # 0: from pltn_params.yaml
        racecar_version = self.declare_parameter('racecar_version', os.environ.get('RACECAR_VERSION', '')).value
        num_vehicles = self.declare_parameter('num_vehicles', 5).value

        if role == 'car':
            if index <= 0:
                index = read_vehicle_index(racecar_version)
            if index < 1:
                raise SystemExit(f'platoon_bridge: vehicle_index must be 1 or more, not {index}')
            own_domain, remote_name = base_domain + index, f'platoon_bridge_veh{index}'
            self.routes = car_routes(base_domain, index)
        elif role == 'base':
            own_domain, remote_name = base_domain, 'platoon_bridge_base'
            self.routes = base_routes(base_domain, num_vehicles)
        else:
            raise SystemExit(f"platoon_bridge: role must be 'car' or 'base', not '{role}'")
        # with a vehicle_index that does not match the domain, topics would be copied into the wrong domain,
        # even back into the one they come from (a loop)
        domain = self.context.get_domain_id()
        if domain != own_domain:
            who = f'vehicle {index}' if role == 'car' else 'the base station'
            raise SystemExit(f'platoon_bridge: ROS_DOMAIN_ID is {domain}, but {who} runs in {own_domain}')

        # one context (zenoh session) per source domain, spun in its own thread
        self.stopping = threading.Event()
        self.remotes = []
        for d in sorted({r.domain for r in self.routes}):
            ctx = rclpy.Context()
            rclpy.init(args=[], context=ctx, domain_id=d)  # args=[]: the CLI remaps/params are for this node
            # same name in every domain, so that the base station sees which vehicle is connected;
            # without rosout, as rosout publishers are per process and keyed by node name
            node = rclpy.create_node(remote_name, context=ctx, enable_rosout=False, start_parameter_services=False)
            for r in self.routes:
                if r.domain == d:
                    pub = self.create_publisher(r.msg_type, r.topic, QOS_DEPTH)
                    node.create_subscription(r.msg_type, r.topic, self.forwarder(r, pub), QOS_DEPTH)
            executor = SingleThreadedExecutor(context=ctx)
            executor.add_node(node)
            thread = threading.Thread(target=self.spin_remote, args=(executor,), daemon=True)
            thread.start()
            self.remotes.append((ctx, executor, node, thread))

        self.started = time.monotonic()
        self.missing_reported = False
        self.create_timer(0.5, self.report)
        self.get_logger().info(f'{role} bridge into domain {domain}: '
                               + ', '.join(f'{r.domain}:{r.topic}' for r in self.routes))

    def spin_remote(self, executor):
        # not executor.spin(): Executor.shutdown() from another thread destroys what a spinning executor waits on
        while not self.stopping.is_set():
            executor.spin_once(timeout_sec=0.1)

    def forwarder(self, route, pub):
        def forward(msg):
            pub.publish(msg)
            route.last = time.monotonic()
            if not route.periodic:
                self.get_logger().info(f'{route.topic}: {msg.data} (from domain {route.domain})')
        return forward

    def report(self):
        """Logs when a periodic topic starts or stops arriving."""
        now = time.monotonic()
        for r in self.routes:
            if not r.periodic or r.last is None:
                continue
            alive = now - r.last < LOST_AFTER
            if alive != r.alive:
                r.alive = alive
                if alive:
                    self.get_logger().info(f'receiving {r.topic} from domain {r.domain}')
                else:
                    self.get_logger().warning(f'no {r.topic} from domain {r.domain} for {LOST_AFTER:.0f} s')
        if not self.missing_reported and now - self.started > REPORT_MISSING_AFTER:
            self.missing_reported = True
            missing = [f'{r.domain}:{r.topic}' for r in self.routes if r.periodic and r.last is None]
            if missing:
                self.get_logger().warning('nothing received yet on ' + ', '.join(missing)
                                          + ' (is that controller running and its zenoh router connected?)')

    def destroy_node(self):
        # in order: no thread may still forward into this node when it goes
        self.stopping.set()
        for _, _, _, thread in self.remotes:
            thread.join(timeout=2.0)
        for ctx, executor, node, _ in self.remotes:
            executor.shutdown()
            node.destroy_node()
            rclpy.try_shutdown(context=ctx)
        super().destroy_node()


def stop_on_signal(signum, frame):
    """Ctrl+C or SIGTERM: leave rclpy.spin, and ignore further signals while shutting down."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    raise KeyboardInterrupt


def main(args=None):
    # Not rclpy's signal handler: on SIGINT it shuts every context down from its own thread, racing with the
    # threads of the other domains, and the process aborts. PlatoonBridge.destroy_node shuts down in order.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, stop_on_signal)
    signal.signal(signal.SIGTERM, stop_on_signal)
    node = None
    try:
        node = PlatoonBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
