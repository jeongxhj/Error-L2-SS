import copy
import numpy as np
import rclpy
from stack_master.qos import LATCHED_QOS
from rclpy.node import Node
from rclpy.time import Time

import tf2_ros
from tf_transformations import concatenate_matrices, translation_matrix, quaternion_matrix, euler_from_quaternion

from f110_msgs.msg import WpntArray
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray

from local_planner.local_planner_params import LocalPlannerParams


class LocalPlanner(Node):
    """
    Local Planner which calculates and pubishes local waypoints in the odom frame
    """

    def __init__(self):
        super().__init__("local_planner",
                         allow_undeclared_parameters=True,
                         automatically_declare_parameters_from_overrides=True)

        # PARAMETER DECLARATION
        self.params = LocalPlannerParams(self)

        # Position variables
        self.cur_s = 0.0

        # waypoint variables
        self.current_position = None
        self.odom = None
        self.glb_wpnts = None
        self.max_speed = -1  # max speed in global waypoints for visualising
        self.local_wpnts = WpntArray()
        self.waypoints_dist = 0.1  # [m]
        self.num_glb_wpnts = 0  # number of waypoints on global trajectory
        self.gb_og_vx = None  # unscaled mincurv speeds, to get the sector scaling ratio
        self.ref_wpnts = None  # tracked raceline if not mincurv (frenet stays on mincurv)
        self.ref_xy = None
        self.ref_to_gb_idx = None  # nearest mincurv index for each ref waypoint

        # create TF listener, to transform local waypoints from the map into the odom frame
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Subscriptions
        self.create_subscription(WpntArray, "/global_waypoints", self.glb_wpnts_og_cb, LATCHED_QOS)  # from og wpnts
        self.create_subscription(Odometry, "/state_estimation/odom", self.odom_cb, 10)
        self.create_subscription(WpntArray, "/global_waypoints_scaled", self.glb_wpnts_cb, LATCHED_QOS)  # from velocity scaler
        self.get_logger().info("[Local Planner] Waiting for scaled global waypoints message...")
        while self.glb_wpnts is None:
            rclpy.spin_once(self)
        self.get_logger().info("[Local Planner] Received scaled global waypoints message.")
        self.get_logger().info("[Local Planner] Waiting for unscaled global waypoints message...")
        while self.gb_og_vx is None:
            rclpy.spin_once(self)
        self.get_logger().info("[Local Planner] Received unscaled global waypoints message.")

        raceline_topics = {
            "mincurv": None,
            "shortest_path": "/global_waypoints/shortest_path",
            "centerline": "/centerline_waypoints",
        }
        self.raceline = self.get_parameter("raceline").value
        if self.raceline not in raceline_topics:
            raise ValueError(f"[Local Planner] Unknown raceline '{self.raceline}', choose from {list(raceline_topics)}")
        if raceline_topics[self.raceline] is not None:
            self.create_subscription(WpntArray, raceline_topics[self.raceline], self.ref_wpnts_cb, LATCHED_QOS)
            self.get_logger().info(f"[Local Planner] Waiting for {self.raceline} waypoints...")
            while self.ref_wpnts is None:
                rclpy.spin_once(self)
            self.get_logger().info(f"[Local Planner] Tracking {self.raceline}, frenet and sectors on mincurv.")

        # PUBLICATIONS
        self.loc_wpnt_pub = self.create_publisher(WpntArray, "/local_waypoints", 1)
        self.vis_loc_wpnt_pub = self.create_publisher(MarkerArray, "/local_waypoints/markers", 10)

        # main loop
        self.create_timer(1 / self.params.rate_hz, self.loop)

    #################
    #   Callbacks   #
    #################
    def odom_cb(self, msg: Odometry):
        self.odom = msg

    def glb_wpnts_cb(self, data: WpntArray):
        """
        Callback function of velocity interpolator subscriber.

        Parameters
        ----------
        data
            Data received from velocity interpolator topic
        """
        self.glb_wpnts = data.wpnts[:-1]  # exclude last point (because last point == first point)
        self.num_glb_wpnts = len(self.glb_wpnts)

    def glb_wpnts_og_cb(self, data):
        """
        Callback function of OG global waypoints 100% speed.

        Parameters
        ----------
        data
            Data received from velocity interpolator topic
        """
        if self.max_speed == -1:
            self.max_speed = max([wpnt.vx_mps for wpnt in data.wpnts])
        else:
            pass
        self.gb_og_vx = np.array([w.vx_mps for w in data.wpnts[:-1]])

    def ref_wpnts_cb(self, data: WpntArray):
        """Alternative raceline (shortest path / centerline) to track instead of mincurv."""
        wpnts = data.wpnts[:-1]  # last point == first point
        self.ref_xy = np.array([[w.x_m, w.y_m] for w in wpnts])
        gb_xy = np.array([[w.x_m, w.y_m] for w in self.glb_wpnts])
        self.ref_to_gb_idx = np.argmin(((self.ref_xy[:, None, :] - gb_xy[None, :, :]) ** 2).sum(-1), axis=1)
        self.ref_wpnts = wpnts

    # Helpers
    def get_map_to_odom(self):
        """Returns (trans, rot) of the map->odom transform, or None if unavailable."""
        try:
            tf = self.tf_buffer.lookup_transform("odom", "map", Time())
        except tf2_ros.TransformException as e:
            self.get_logger().warn(f"[Local Planner] map->odom lookup failed: {e}", throttle_duration_sec=1.0)
            return None
        t = tf.transform.translation
        r = tf.transform.rotation
        return [t.x, t.y, t.z], [r.x, r.y, r.z, r.w]

    def _pub_local_wpnts(self, wpts: WpntArray):
        loc_markers = MarkerArray()
        loc_wpnts = wpts
        loc_wpnts.header.stamp = self.get_clock().now().to_msg()
        loc_wpnts.header.frame_id = "odom"

        map_to_odom = self.get_map_to_odom()
        if map_to_odom is None:
            return
        trans, rot = map_to_odom
        T = concatenate_matrices(translation_matrix(trans), quaternion_matrix(rot))
        yaw = euler_from_quaternion(rot)[2]

        loc_wpnts.wpnts = [copy.copy(w) for w in loc_wpnts.wpnts]
        for i, wpnt in enumerate(loc_wpnts.wpnts):
            # transform from map to odom
            p_map = [wpnt.x_m, wpnt.y_m, 0.0, 1.0]
            p_odom = T.dot(p_map)

            wpnt.x_m = float(p_odom[0])
            wpnt.y_m = float(p_odom[1])
            wpnt.psi_rad = float((wpnt.psi_rad + yaw + np.pi) % (2 * np.pi) - np.pi)

            mrk = Marker()
            mrk.header.frame_id = "odom"
            mrk.type = mrk.SPHERE
            mrk.scale.x = 0.15
            mrk.scale.y = 0.15
            mrk.scale.z = 0.15
            mrk.color.a = 1.0
            mrk.color.g = 1.0

            mrk.id = i
            mrk.pose.position.x = wpnt.x_m
            mrk.pose.position.y = wpnt.y_m
            mrk.pose.position.z = wpnt.vx_mps / self.max_speed  # Visualise speed in z dimension
            mrk.pose.orientation.w = 1.0
            loc_markers.markers.append(mrk)

        if len(loc_wpnts.wpnts) == 0:
            self.get_logger().warn("[Local Planner] No local waypoints published...", throttle_duration_sec=1.0)
        else:
            self.loc_wpnt_pub.publish(loc_wpnts)

        self.vis_loc_wpnt_pub.publish(loc_markers)

    def update_pose(self) -> bool:
        """Updates current_position from the odometry, moved into map. Returns False if unavailable."""
        if self.odom is None:
            return False
        # only map->odom from TF: the whole map->base_link chain lags behind by the localization latency
        try:
            tf = self.tf_buffer.lookup_transform("map", self.odom.header.frame_id, Time())
        except tf2_ros.TransformException as e:
            self.get_logger().warn(f"[Local Planner] map->{self.odom.header.frame_id} lookup failed: {e}",
                                   throttle_duration_sec=1.0)
            return False
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw0 = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
        p = self.odom.pose.pose.position
        q = self.odom.pose.pose.orientation
        x = t.x + np.cos(yaw0) * p.x - np.sin(yaw0) * p.y
        y = t.y + np.sin(yaw0) * p.x + np.cos(yaw0) * p.y
        theta = yaw0 + euler_from_quaternion([q.x, q.y, q.z, q.w])[2]

        self.current_position = [x, y, theta]
        return True

    def update_frenet_from_pose(self):
        x, y, _ = self.current_position

        xs = np.array([w.x_m for w in self.glb_wpnts])
        ys = np.array([w.y_m for w in self.glb_wpnts])

        d2 = (xs - x)**2 + (ys - y)**2
        idx = np.argmin(d2)
        self.cur_s = self.glb_wpnts[idx].s_m  # nearest point on track

    ########################################################
    # Functions to calculate local waypoints in Odom frame #
    ########################################################
    def GlobalTracking(self):
        if self.ref_wpnts is None:
            s = int(self.cur_s / self.waypoints_dist + 0.5)
            return [self.glb_wpnts[(s + i) % self.num_glb_wpnts] for i in range(self.params.n_loc_wpnts)]

        # alternative raceline: start from nearest ref point, apply the mincurv sector scaling ratio
        x, y, _ = self.current_position
        start = int(np.argmin(((self.ref_xy - [x, y]) ** 2).sum(-1)))
        wpnts = []
        for i in range(self.params.n_loc_wpnts):
            j = (start + i) % len(self.ref_wpnts)
            g = self.ref_to_gb_idx[j]
            w = copy.copy(self.ref_wpnts[j])
            w.vx_mps *= self.glb_wpnts[g].vx_mps / max(self.gb_og_vx[g], 1e-3)
            wpnts.append(w)
        return wpnts

    def loop(self):
        """
        Main loop of the local planner.
        """
        # update position, skip this iteration if odometry or TF is not available yet
        if not self.update_pose():
            return
        self.update_frenet_from_pose()

        self.local_wpnts.wpnts = self.GlobalTracking()
        self._pub_local_wpnts(self.local_wpnts)


def main(args=None):
    rclpy.init(args=args)

    local_planner = LocalPlanner()
    rclpy.spin(local_planner)

    local_planner.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
