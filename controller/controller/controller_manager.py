import os
import time

import yaml
import rclpy
from stack_master.qos import LATCHED_QOS
import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.node import Node
from rclpy.client import Client
from rcl_interfaces.srv import GetParameters

from ament_index_python import get_package_share_directory
from ackermann_msgs.msg import AckermannDriveStamped
from f110_msgs.msg import (CarStateStamped, GapData, ObstacleArray, PidData, Wpnt, WpntArray)
from geometry_msgs.msg import Point, PointStamped, Pose, PoseStamped, Vector3Stamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float64, String
from visualization_msgs.msg import Marker, MarkerArray
from frenet_conversion.frenet_converter import FrenetConverter

from controller.map import MAP_Controller
from controller.pp import PP_Controller
from controller import pltn
from rcl_interfaces.msg import ParameterValue, ParameterType, ParameterDescriptor, FloatingPointRange, IntegerRange, SetParametersResult
from rclpy.parameter import Parameter
from tf_transformations import quaternion_from_euler
from tf2_ros import Buffer, TransformListener

from forza_config_ros import get_remote_parameter

from typing import List, Dict, Union

ODOM_TIMEOUT = 0.3   # [s] stop when /state_estimation/odom (EKF) is older than this


class Controller(Node):
    def __init__(self):
        super().__init__('controller_manager',
                         allow_undeclared_parameters=True,
                         automatically_declare_parameters_from_overrides=True)

        # remote parameters
        self.map_path = get_remote_parameter(self, '/global_parameters', 'map_path')
        self.racecar_version = get_remote_parameter(self, '/global_parameters', 'racecar_version')
        self.floor = get_remote_parameter(self, '/global_parameters', 'floor')
        self.sim = get_remote_parameter(self, '/global_parameters', 'sim')
        self.state_machine_rate = get_remote_parameter(self, 'state_machine', 'rate_hz')

        # variables
        self.rate = 40
        self.state = "GB_TRACK"

        self.mode = self.get_parameter('mode').value
        self.mapping = self.get_parameter('mapping').value

        # Publishers
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.publish_topic = '/drive'  # TODO adapt car topic name here
        self.drive_pub = self.create_publisher(AckermannDriveStamped, self.publish_topic, 10)
        self.steering_pub = self.create_publisher(Marker, 'steering', 10)
        self.lookahead_pub = self.create_publisher(Marker, 'lookahead_point', 10)
        self.trailing_pub = self.create_publisher(Marker, 'trailing_opponent_marker', 10)
        self.waypoint_pub = self.create_publisher(MarkerArray, 'my_waypoints', 10)
        self.l1_pub = self.create_publisher(Point, 'l1_distance', 10)
        self.gap_data = self.create_publisher(PidData, '/trailing/gap_data', 10)

        self.track_length = None
        self.opponent = None
        self.waypoint_array_in_map = None
        self.speed_now = None
        self.position_in_odom = None
        self.map_to_odom_yaw = None  # yaw of the odom frame in map, to compare the car's yaw with the global raceline
        self.position_in_map_frenet = None
        self.waypoint_safety_counter = 0

        # buffers for improved computation
        self.waypoint_array_buf = MarkerArray()
        self.markers_buf = [Marker() for _ in range(1000)]

        # controller choice
        # TODO having to set prioritize_dyn like this is really ugly.
        if self.mode == "MAP":
            self.get_logger().info("Initializing MAP  controller")
            self.init_map_controller()
            self.prioritize_dyn = self.l1_params["prioritize_dyn"]
        elif self.mode == "PP":
            self.get_logger().info("Initializing PP controller")
            self.init_pp_controller()
            self.prioritize_dyn = self.l1_params["prioritize_dyn"]
        elif self.mode == "PLTN":
            # platooning: PP steers, controller/pltn.py commands the speed
            self.get_logger().info("Initializing PLTN controller")
            self.init_pp_controller()
            self.init_pltn_controller()
            self.prioritize_dyn = self.l1_params["prioritize_dyn"]
        else:
            self.get_logger().error(f"Invalid mode: {self.mode}")
            return

        # Subscribers
        # self.create_subscription(Config,
        # '/l1_param_tuner/parameter_updates',self.l1_params_cb) #l1 param
        # tuning/updating
        self.create_subscription(String, '/state', self.state_cb, 10)
        self.create_subscription(WpntArray, '/global_waypoints', self.track_length_cb, LATCHED_QOS)
        self.create_subscription(ObstacleArray, '/perception/obstacles', self.obstacle_cb, 10)
        self.create_subscription(WpntArray, '/local_waypoints', self.local_waypoint_cb,
                                 10)  # waypoints (x, y, v, norm trackbound, s, kappa)
        self.create_subscription(Odometry, '/state_estimation/odom', self.odom_cb, 10)  # car speed
        self.create_subscription(
            Odometry,
            '/car_state/frenet/odom',
            self.car_state_frenet_cb,
            10)  # car frenet coordinates

        # Block until relevant data is here
        self.wait_for_messages()

        # Init converter
        self.converter = FrenetConverter(self.waypoints[:, 0], self.waypoints[:, 1], self.waypoints[:, 2])

        # dyn params: registered before the declarations, so values overridden at launch reach the controllers too
        self.add_on_set_parameters_callback(self.controller_param_cb)

        param_dicts = [{'name': 't_clip_min',
                        'default': self.l1_params["t_clip_min"],
                        'descriptor': ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=1.5, step=0.01)])},
                       {'name': 't_clip_max',
                        'default': self.l1_params["t_clip_max"],
                        'descriptor': ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=10.0, step=0.01)])},
                       {'name': 'm_l1',
                        'default': self.l1_params["m_l1"],
                        'descriptor': ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=1.0, step=0.001)])},
                       {'name': 'q_l1',
                        'default': self.l1_params["q_l1"],
                        'descriptor': ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=-1.0, to_value=1.0, step=0.001)])},
                       {'name': 'speed_lookahead',
                        'default': self.l1_params["speed_lookahead"],
                        'descriptor': ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=1.0, step=0.01)])},
                       {'name': 'lat_err_coeff',
                        'default': self.l1_params["lat_err_coeff"],
                        'descriptor': ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=1.0, step=0.01)])},
                       {'name': 'acc_scaler_for_steer',
                        'default': self.l1_params["acc_scaler_for_steer"],
                        'descriptor': ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=1.5, step=0.01)])},
                       {'name': 'dec_scaler_for_steer',
                        'default': self.l1_params["dec_scaler_for_steer"],
                        'descriptor': ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=1.5, step=0.01)])},
                       {'name': 'start_scale_speed',
                        'default': self.l1_params["start_scale_speed"],
                        'descriptor': ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=10.0, step=0.01)])},
                       {'name': 'end_scale_speed',
                        'default': self.l1_params["end_scale_speed"],
                        'descriptor': ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=10.0, step=0.01)])},
                       {'name': 'downscale_factor',
                        'default': self.l1_params["downscale_factor"],
                        'descriptor': ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=0.5, step=0.01)])},
                       {'name': 'speed_lookahead_for_steer',
                        'default': self.l1_params["speed_lookahead_for_steer"],
                        'descriptor': ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=0.2, step=0.01)])},
                       {'name': 'prioritize_dyn',
                        'default': self.prioritize_dyn,
                        'descriptor': ParameterDescriptor(type=ParameterType.PARAMETER_BOOL)},
                       {'name': 'trailing_gap',
                        'default': self.l1_params["trailing_gap"],
                        'descriptor': ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=3.0, step=0.1)])},
                       {'name': 'trailing_p_gain',
                        'default': self.l1_params["trailing_p_gain"],
                        'descriptor': ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=3.0, step=0.01)])},
                       {'name': 'trailing_i_gain',
                        'default': self.l1_params["trailing_i_gain"],
                        'descriptor': ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=0.5, step=0.001)])},
                       {'name': 'trailing_d_gain',
                        'default': self.l1_params["trailing_d_gain"],
                        'descriptor': ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=1.0, step=0.01)])},
                       {'name': 'blind_trailing_speed',
                        'default': self.l1_params["blind_trailing_speed"],
                        'descriptor': ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=3.0, step=0.01)])}]
        self.declare_dyn_parameters(param_dicts)

        if self.mode == "PLTN":
            # The longitudinal experiment must not leak into the steering: PP scales the steering angle with the
            # measured acceleration (+-1 m/s^2 thresholds) and with the raceline speed, which PLTN does not follow.
            self.set_parameters([Parameter('acc_scaler_for_steer', value=1.0),
                                 Parameter('dec_scaler_for_steer', value=1.0),
                                 Parameter('downscale_factor', value=0.0)])
            self.get_logger().info("PLTN: acc_scaler_for_steer = dec_scaler_for_steer = 1.0, downscale_factor = 0.0")

        # main loop
        self.create_timer(1 / self.rate, self.control_loop)

        self.get_logger().info("Controller ready")

    def wait_for_messages(self):
        self.get_logger().info('Controller Manager waiting for messages...')
        track_length_print = False
        waypoint_array_print = False
        state_print = False

        while not track_length_print or not waypoint_array_print or not state_print:
            rclpy.spin_once(self)
            if self.track_length is not None and not track_length_print:
                self.get_logger().info('Received track length')
                track_length_print = True
            if self.waypoint_array_in_map is not None and not waypoint_array_print:
                self.get_logger().info('Received waypoint array')
                waypoint_array_print = True
            if self.speed_now is not None and self.position_in_odom is not None and self.map_to_odom_yaw is not None and self.position_in_map_frenet is not None and not state_print:
                self.get_logger().info('Received car state messages')
                state_print = True

        self.get_logger().info('All required messages received. Continuing...')

    def declare_dyn_parameters(self, param_dicts):
        params = []
        for param_dict in param_dicts:
            param = self.declare_parameter(param_dict['name'], param_dict['default'], param_dict['descriptor'])
            params.append(param)
        return params

    def init_map_controller(self):

        # get l1 parameres
        stack_master_path = get_package_share_directory('stack_master')
        config_path = os.path.join(stack_master_path, 'config', self.racecar_version, 'l1_params.yaml')
        with open(config_path, 'r') as f:
            self.l1_params = yaml.safe_load(f)
            self.l1_params = self.l1_params['controller']['ros__parameters']

        self.create_subscription(Imu, '/vesc/sensors/imu/raw', self.imu_cb,
                                 10)  # acceleration subscriber for steer change
        self.acc_now = np.zeros(10)  # rolling buffer for acceleration

        self.map_controller = MAP_Controller(
            self.l1_params["t_clip_min"],
            self.l1_params["t_clip_max"],
            self.l1_params["m_l1"],
            self.l1_params["q_l1"],
            self.l1_params["speed_lookahead"],
            self.l1_params["lat_err_coeff"],
            self.l1_params["acc_scaler_for_steer"],
            self.l1_params["dec_scaler_for_steer"],
            self.l1_params["start_scale_speed"],
            self.l1_params["end_scale_speed"],
            self.l1_params["downscale_factor"],
            self.l1_params["speed_lookahead_for_steer"],
            self.l1_params["prioritize_dyn"],
            self.l1_params["trailing_gap"],
            self.l1_params["trailing_p_gain"],
            self.l1_params["trailing_i_gain"],
            self.l1_params["trailing_d_gain"],
            self.l1_params["blind_trailing_speed"],
            self.rate,
            self.racecar_version,
            self.floor)

    def init_pp_controller(self):

        # get l1 parameres
        stack_master_path = get_package_share_directory('stack_master')
        config_path = os.path.join(stack_master_path, 'config', self.racecar_version, 'l1_params.yaml')
        with open(config_path, 'r') as f:
            self.l1_params = yaml.safe_load(f)
            self.l1_params = self.l1_params['controller']['ros__parameters']

        # get wheelbase
        config_path = os.path.join(stack_master_path, 'config', self.racecar_version, 'car_model.yaml')
        with open(config_path, 'r') as f:
            car_params = yaml.safe_load(f)
            self.wheelbase = car_params['lr'] + car_params['lf']

        self.create_subscription(Imu, '/imu', self.imu_cb,
                                 10)  # acceleration subscriber for steer change
        self.acc_now = np.zeros(10)  # rolling buffer for acceleration

        self.pp_controller = PP_Controller(
            self.l1_params["t_clip_min"],
            self.l1_params["t_clip_max"],
            self.l1_params["m_l1"],
            self.l1_params["q_l1"],
            self.l1_params["speed_lookahead"],
            self.l1_params["lat_err_coeff"],
            self.l1_params["acc_scaler_for_steer"],
            self.l1_params["dec_scaler_for_steer"],
            self.l1_params["start_scale_speed"],
            self.l1_params["end_scale_speed"],
            self.l1_params["downscale_factor"],
            self.l1_params["speed_lookahead_for_steer"],
            self.l1_params["prioritize_dyn"],
            self.l1_params["trailing_gap"],
            self.l1_params["trailing_p_gain"],
            self.l1_params["trailing_i_gain"],
            self.l1_params["trailing_d_gain"],
            self.l1_params["blind_trailing_speed"],
            self.rate,
            self.wheelbase)

    def load_pltn_controller(self):
        """Builds the longitudinal platoon controller from config/<racecar_version>/pltn_params.yaml."""
        config_path = os.path.join(get_package_share_directory('stack_master'), 'config', self.racecar_version,
                                   'pltn_params.yaml')
        with open(config_path, 'r') as f:
            params = pltn.PlatoonParams.from_dict(yaml.safe_load(f))
        ok, lines = pltn.design_report(params)
        log = self.get_logger().info if ok else self.get_logger().warning
        log(f"PLTN vehicle {params.vehicle_index}, {params.scheme}, m = {params.num_predecessors}, k = {params.k}, "
            f"listens to vehicle(s) {pltn.predecessor_indices(params.vehicle_index, params.num_predecessors)}: "
            + "; ".join(lines))
        return pltn.make_controller(params)

    def init_pltn_controller(self):
        self.pltn_controller = self.load_pltn_controller()
        index = self.pltn_controller.params.vehicle_index
        self.pltn_distance = pltn.DistanceTracker()   # distance travelled since the start, from the Frenet s
        self.pltn_outputs = {}                        # vehicle index -> (p, v, time of reception)
        self.pltn_last_time = None
        self.pltn_logged_state = None

        # x: distance travelled since the start [m], y: speed [m/s]. This is what the other vehicles listen to.
        self.pltn_state_pub = self.create_publisher(Vector3Stamped, f'/platoon/veh{index}/state', 10)
        # x: u_i, y: speed command [m/s], z: e_i = y_(i-1) - y_i
        self.pltn_control_pub = self.create_publisher(Vector3Stamped, f'/platoon/veh{index}/control', 10)
        # ||e_i||_L2[0,t]
        self.pltn_e_l2_pub = self.create_publisher(Float64, f'/platoon/veh{index}/e_l2', 10)
        # vehicle 1 generates the virtual leader y0 and shares it as vehicle 0
        self.pltn_leader_pub = None
        if index == 1:
            self.pltn_leader_pub = self.create_publisher(Vector3Stamped, '/platoon/veh0/state', 10)
        else:
            # every upstream vehicle, so that num_predecessors can change without restarting the node
            for j in range(index):
                self.create_subscription(Vector3Stamped, f'/platoon/veh{j}/state',
                                         lambda msg, j=j: self.pltn_output_cb(j, msg), 10)
        # True: start the experiment from standstill, False: stop
        self.create_subscription(Bool, '/platoon/start', self.pltn_start_cb, 10)

    def pltn_output_cb(self, index, data: Vector3Stamped):
        # stamped on reception: the clocks of the cars are not synchronised
        self.pltn_outputs[index] = (data.vector.x, data.vector.y, time.monotonic())

    def pltn_start_cb(self, data: Bool):
        if not data.data:
            self.pltn_controller.stop('stop command')
            return
        if self.pltn_controller.state in (pltn.ARMED, pltn.RUN):
            self.get_logger().warning("PLTN: already running, start ignored. Stop first.")
            return
        try:
            controller = self.load_pltn_controller()   # picks up edited gains
        except Exception as e:
            self.get_logger().error(f"PLTN: pltn_params.yaml rejected, not starting: {e}")
            return
        if controller.params.vehicle_index != self.pltn_controller.params.vehicle_index:
            self.get_logger().error("PLTN: vehicle_index changed, restart the controller node. Not starting.")
            return
        if self.speed_now is not None and abs(self.speed_now) > 0.1:
            self.get_logger().warning(
                f"PLTN: starting at {self.speed_now:.2f} m/s, the analysis assumes zero initial conditions")
        self.pltn_controller = controller
        self.pltn_distance.reset()
        self.pltn_last_time = None
        # The latest predecessor outputs are still those of the previous run: wait until every vehicle has reset its
        # distance and published it
        self.pltn_controller.start(pltn.START_DELAY)

    #############
    # CALLBACKS #
    #############

    def controller_param_cb(self, params: List[Parameter]) -> SetParametersResult:
        """
        Applies the changed parameters to the active controller. Called before the values are stored, also on
        declaration: read them from params, not get_parameter().
        """
        for param in params:
            # the L1 parameter names match the controllers' attributes
            for ctrl in (getattr(self, 'map_controller', None), getattr(self, 'pp_controller', None)):
                if ctrl is not None and hasattr(ctrl, param.name):
                    setattr(ctrl, param.name, param.value)
        return SetParametersResult(successful=True)

    def track_length_cb(self, data: WpntArray):
        self.track_length = data.wpnts[-1].s_m
        self.waypoints = np.array([[wpnt.x_m, wpnt.y_m, wpnt.psi_rad] for wpnt in data.wpnts])

    def obstacle_cb(self, data: ObstacleArray):
        if len(data.obstacles) > 0 and \
                self.position_in_map_frenet is not None and len(self.position_in_map_frenet) and \
                self.track_length is not None:

            self.opponent_s = None
            static_flag = False  # If we have a Static and a Dynamic obstacle we prefer the dynamic
            closest_opp = self.track_length
            for obstacle in data.obstacles:
                opponent_dist = (obstacle.s_start - self.position_in_map_frenet[0]) % self.track_length
                if opponent_dist < closest_opp or (static_flag and not obstacle.is_static):
                    closest_opp = opponent_dist
                    opponent_static = obstacle.is_static
                    opponent_s = obstacle.s_center
                    opponent_d = obstacle.d_center
                    opponent_vs = obstacle.vs
                    opponent_visible = obstacle.is_visible
                    if opponent_static:
                        static_flag = self.prioritize_dyn  # Chosen Obstacle is static
                    else:
                        static_flag = False  # Chosen obstacle is dynamic
                    self.opponent = [opponent_s, opponent_d, opponent_vs, opponent_static, opponent_visible]
        else:
            self.opponent = None

    def odom_cb(self, data: Odometry):
        # the controllers work in the odom frame, like the local waypoints
        self.last_odom_time = time.monotonic()
        self.speed_now = data.twist.twist.linear.x
        self.vel_y = data.twist.twist.linear.y
        self.yaw_rate = data.twist.twist.angular.z
        x = data.pose.pose.position.x
        y = data.pose.pose.position.y
        rot = Rotation.from_quat([data.pose.pose.orientation.x, data.pose.pose.orientation.y,
                                    data.pose.pose.orientation.z, data.pose.pose.orientation.w])
        rot_euler = rot.as_euler('xyz', degrees=False)
        theta = rot_euler[2]
        self.position_in_odom = np.array([x, y, theta])[np.newaxis]
        try:
            q = self.tf_buffer.lookup_transform('map', data.header.frame_id, rclpy.time.Time()).transform.rotation
            self.map_to_odom_yaw = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('xyz', degrees=False)[2]
        except Exception as e:
            self.get_logger().warn(f"map->{data.header.frame_id} lookup failed: {e}", throttle_duration_sec=1.0)

    def local_waypoint_cb(self, data: WpntArray):
        # x, y, vx, d, s, kappa, psi, ax
        self.waypoint_array_in_map = np.array([[wpnt.x_m, wpnt.y_m, wpnt.vx_mps, wpnt.d_m, wpnt.s_m, wpnt.kappa_radpm,
                                                wpnt.psi_rad, wpnt.ax_mps2] for wpnt in data.wpnts])
        self.waypoint_safety_counter = 0

    def imu_cb(self, data):
        # save acceleration in a rolling buffer
        self.acc_now[1:] = self.acc_now[:-1]
        self.acc_now[0] = data.linear_acceleration.x

    def car_state_frenet_cb(self, data: Odometry):
        s = data.pose.pose.position.x
        d = data.pose.pose.position.y
        vs = data.twist.twist.linear.x
        vd = data.twist.twist.linear.y
        self.position_in_map_frenet = np.array([s, d, vs, vd])
        if self.mode == "PLTN" and self.track_length is not None:
            self.pltn_distance.update(s, self.track_length)

    def state_cb(self, data):
        self.state = data.data

    def map_cycle(self):
        speed, acceleration, jerk, steering_angle, L1_point, L1_distance, idx_nearest_waypoint = self.map_controller.main_loop(self.state,
                                                                                                                               self.position_in_odom,
                                                                                                                               self.waypoint_array_in_map,
                                                                                                                               self.speed_now,
                                                                                                                               self.opponent,
                                                                                                                               self.position_in_map_frenet,
                                                                                                                               self.acc_now,
                                                                                                                               self.track_length)
        self.set_lookahead_marker(L1_point, 100)
        self.visualize_steering(steering_angle)
        self.visualize_trailing_opponent()
        self.l1_pub.publish(Point(x=float(idx_nearest_waypoint), y=L1_distance))

        self.waypoint_safety_counter += 1
        if self.waypoint_safety_counter >= self.rate / self.state_machine_rate * 10:  # we can use the same waypoints for 5 cycles
            self.get_logger().warning("[controller_manager] Received no local wpnts. STOPPING!!")
            speed = 0.0
            steering_angle = 0.0
        self.map_controller.flag1 = False

        # Publish PID data of the Trailing controller for tuning
        if self.map_controller.flag1:
            pid_msg = self.create_pid_msg(self.map_controller.gap_should,
                                          self.map_controller.gap,
                                          self.map_controller.gap_error,
                                          self.map_controller.v_diff,
                                          self.map_controller.i_gap,
                                          self.map_controller.trailing_command)
            self.gap_data.publish(pid_msg)

        return speed, steering_angle

    def pp_cycle(self):
        speed, acceleration, jerk, steering_angle, L1_point, L1_distance, idx_nearest_waypoint = self.pp_controller.main_loop(self.state,
                                                                                                                              self.position_in_odom,
                                                                                                                              self.waypoint_array_in_map,
                                                                                                                              self.speed_now,
                                                                                                                              self.opponent,
                                                                                                                              self.position_in_map_frenet,
                                                                                                                              self.acc_now,
                                                                                                                              self.track_length)
        self.set_lookahead_marker(L1_point, 100)
        self.visualize_steering(steering_angle)
        self.visualize_trailing_opponent()
        self.l1_pub.publish(Point(x=float(idx_nearest_waypoint), y=L1_distance))

        self.waypoint_safety_counter += 1
        if self.waypoint_safety_counter >= self.rate / self.state_machine_rate * 10:  # we can use the same waypoints for 5 cycles
            self.get_logger().warning("[controller_manager] Received no local wpnts. STOPPING!!")
            speed = 0.0
            steering_angle = 0.0
        self.pp_controller.flag1 = False

        # Publish PID data of the Trailing controller for tuning
        if self.pp_controller.flag1:
            pid_msg = self.create_pid_msg(self.pp_controller.gap_should,
                                          self.pp_controller.gap,
                                          self.pp_controller.gap_error,
                                          self.pp_controller.v_diff,
                                          self.pp_controller.i_gap,
                                          self.pp_controller.trailing_command)
            self.gap_data.publish(pid_msg)
        return speed, steering_angle

    def pltn_cycle(self):
        # lateral: PP on the local waypoints, its speed command is discarded
        _, _, _, steering_angle, L1_point, L1_distance, idx_nearest_waypoint = self.pp_controller.main_loop(
            "GB_TRACK", self.position_in_odom, self.waypoint_array_in_map, self.speed_now, None,
            self.position_in_map_frenet, self.acc_now, self.track_length)
        self.set_lookahead_marker(L1_point, 100)
        self.visualize_steering(steering_angle)
        self.l1_pub.publish(Point(x=float(idx_nearest_waypoint), y=L1_distance))

        # longitudinal: thesis controller
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = 1 / self.rate if self.pltn_last_time is None else min(max(now - self.pltn_last_time, 0.0), 0.1)
        self.pltn_last_time = now
        p, v = self.pltn_distance.traveled, float(self.speed_now)
        received = time.monotonic()
        outputs = {j: pltn.VehicleOutput(p_j, v_j, received - t_j) for j, (p_j, v_j, t_j) in self.pltn_outputs.items()}
        command = self.pltn_controller.step(dt, p, v, outputs)
        speed = command.v_cmd

        if command.state != self.pltn_logged_state:
            self.pltn_logged_state = command.state
            reason = f" ({self.pltn_controller.stop_reason})" if command.state == pltn.STOP else ""
            self.get_logger().info(f"PLTN: {command.state}{reason}")
        if command.saturated:
            self.get_logger().warning("PLTN: speed command saturated, the run is outside the linear model",
                                      throttle_duration_sec=1.0)

        stamp = self.get_clock().now().to_msg()
        self.pltn_state_pub.publish(self.create_vector3_msg(stamp, p, v, 0.0))
        self.pltn_control_pub.publish(self.create_vector3_msg(stamp, command.u, command.v_cmd, command.e))
        self.pltn_e_l2_pub.publish(Float64(data=float(command.e_l2)))
        if self.pltn_leader_pub is not None:
            self.pltn_leader_pub.publish(self.create_vector3_msg(stamp, command.leader.p, command.leader.v, 0.0))

        self.waypoint_safety_counter += 1
        if self.waypoint_safety_counter >= self.rate / self.state_machine_rate * 10:
            self.get_logger().warning("[controller_manager] Received no local wpnts. STOPPING!!")
            self.pltn_controller.stop('no local waypoints')
            speed = 0.0
            steering_angle = 0.0
        return speed, steering_angle

    @staticmethod
    def create_vector3_msg(stamp, x, y, z):
        msg = Vector3Stamped()
        msg.header.stamp = stamp
        msg.vector.x, msg.vector.y, msg.vector.z = float(x), float(y), float(z)
        return msg

    def create_pid_msg(self, should, actual, error, d_value, i_value, input):
        pid_msg = PidData()
        pid_msg.header.stamp = self.get_clock().now().to_msg()
        pid_msg.should = should
        pid_msg.actual = actual
        pid_msg.error = error
        pid_msg.d_value = d_value
        pid_msg.i_value = i_value
        pid_msg.input = input
        return pid_msg

    #############
    # MAIN LOOP #
    #############
    def control_loop(self):
        acceleration, jerk = 0.0, 0.0
        odom_age = time.monotonic() - self.last_odom_time
        odom_lost = odom_age > ODOM_TIMEOUT
        if odom_lost:
            self.get_logger().error(f"STOPPED: no odometry from the EKF for {odom_age:.1f} s (/state_estimation/odom)",
                                    throttle_duration_sec=1.0)
            if self.mode == "PLTN":
                self.pltn_controller.stop('no odometry from the EKF')

        if self.mode == "MAP":
            speed, steer = self.map_cycle()
        elif self.mode == "PP":
            speed, steer = self.pp_cycle()
        elif self.mode == "PLTN":
            speed, steer = self.pltn_cycle()
        if odom_lost:
            speed = 0.0

        ack_msg = AckermannDriveStamped()
        ack_msg.header.stamp = self.get_clock().now().to_msg()
        ack_msg.header.frame_id = 'base_link'
        ack_msg.drive.steering_angle = float(steer)
        ack_msg.drive.speed = float(speed)
        ack_msg.drive.acceleration = float(acceleration)
        ack_msg.drive.jerk = float(jerk)
        self.drive_pub.publish(ack_msg)

    ############################################ MSG CREATION############################################
    # visualization utilities
    def visualize_steering(self, theta):

        quaternions = quaternion_from_euler(0, 0, theta)

        lookahead_marker = Marker()
        lookahead_marker.header.frame_id = "car_state/base_link"
        lookahead_marker.header.stamp = self.get_clock().now().to_msg()
        lookahead_marker.type = 0
        lookahead_marker.id = 50
        lookahead_marker.scale.x = 0.6
        lookahead_marker.scale.y = 0.05
        lookahead_marker.scale.z = 0.01
        lookahead_marker.color.r = 1.0
        lookahead_marker.color.g = 0.0
        lookahead_marker.color.b = 0.0
        lookahead_marker.color.a = 1.0
        lookahead_marker.pose.position.x = 0.0
        lookahead_marker.pose.position.y = 0.0
        lookahead_marker.pose.position.z = 0.0
        lookahead_marker.pose.orientation.x = quaternions[0]
        lookahead_marker.pose.orientation.y = quaternions[1]
        lookahead_marker.pose.orientation.z = quaternions[2]
        lookahead_marker.pose.orientation.w = quaternions[3]
        self.steering_pub.publish(lookahead_marker)

    def set_waypoint_markers(self, waypoints):
        wpnt_id = 0

        for waypoint in waypoints:
            waypoint_marker = self.markers_buf[wpnt_id]
            waypoint_marker.header.frame_id = "map"
            waypoint_marker.header.stamp = self.get_clock().now().to_msg()
            waypoint_marker.type = 2
            waypoint_marker.scale.x = 0.1
            waypoint_marker.scale.y = 0.1
            waypoint_marker.scale.z = 0.1
            waypoint_marker.color.r = 0.0
            waypoint_marker.color.g = 0.0
            waypoint_marker.color.b = 1.0
            waypoint_marker.color.a = 1.0
            waypoint_marker.pose.position.x = waypoint[0]
            waypoint_marker.pose.position.y = waypoint[1]
            waypoint_marker.pose.position.z = 0.0
            waypoint_marker.pose.orientation.x = 0.0
            waypoint_marker.pose.orientation.y = 0.0
            waypoint_marker.pose.orientation.z = 0.0
            waypoint_marker.pose.orientation.w = 1.0
            waypoint_marker.id = wpnt_id + 1
            wpnt_id += 1
        self.waypoint_array_buf.markers = self.markers_buf[:wpnt_id]
        self.waypoint_pub.publish(self.waypoint_array_buf)

    def set_lookahead_marker(self, lookahead_point, id):
        lookahead_marker = Marker()
        lookahead_marker.header.frame_id = "map"
        lookahead_marker.header.stamp = self.get_clock().now().to_msg()
        lookahead_marker.type = 2
        lookahead_marker.id = id
        lookahead_marker.scale.x = 0.15
        lookahead_marker.scale.y = 0.15
        lookahead_marker.scale.z = 0.15
        lookahead_marker.color.r = 1.0
        lookahead_marker.color.g = 0.0
        lookahead_marker.color.b = 0.0
        lookahead_marker.color.a = 1.0
        lookahead_marker.pose.position.x = lookahead_point[0]
        lookahead_marker.pose.position.y = lookahead_point[1]
        lookahead_marker.pose.position.z = 0.0
        lookahead_marker.pose.orientation.x = 0.0
        lookahead_marker.pose.orientation.y = 0.0
        lookahead_marker.pose.orientation.z = 0.0
        lookahead_marker.pose.orientation.w = 1.0
        self.lookahead_pub.publish(lookahead_marker)

    def visualize_trailing_opponent(self):
        if (self.state == "TRAILING" and (self.opponent is not None)):
            on = True
        else:
            on = False
        opponent_marker = Marker()
        opponent_marker.header.frame_id = "map"
        opponent_marker.header.stamp = self.get_clock().now().to_msg()
        opponent_marker.type = 2
        opponent_marker.scale.x = 0.3
        opponent_marker.scale.y = 0.3
        opponent_marker.scale.z = 0.3
        opponent_marker.color.r = 1.0
        opponent_marker.color.g = 0.0
        opponent_marker.color.b = 0.0
        opponent_marker.color.a = 1.0
        if self.opponent is not None:
            pos = self.converter.get_cartesian([self.opponent[0]], [self.opponent[1]])
            opponent_marker.pose.position.x = pos[0][0]
            opponent_marker.pose.position.y = pos[1][0]
            opponent_marker.pose.position.z = 0.0

        opponent_marker.pose.orientation.x = 0.0
        opponent_marker.pose.orientation.y = 0.0
        opponent_marker.pose.orientation.z = 0.0
        opponent_marker.pose.orientation.w = 1.0
        if not on:
            opponent_marker.action = Marker.DELETE
        self.trailing_pub.publish(opponent_marker)


def main():
    rclpy.init()
    node = Controller()
    rclpy.spin(node)
    rclpy.shutdown()
