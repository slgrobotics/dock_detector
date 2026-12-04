"""ROS node that detects dock poses from laser scans and publishes diagnostics."""
import json
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.clock import Clock, ClockType
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Point
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, String
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformListener, TransformException
from .core.geometry import detect_v, detect_trapezoid
from .core.transforms import rotation
from .shape_parameters import SHAPE_DEFAULTS, geometry_parameters
from .catalogue import Selection
from dock_detector_interfaces.msg import DockDetection
from dock_detector_interfaces.srv import SelectDock


def transform_points(xy, tf):
    xyz = np.column_stack([xy, np.zeros(len(xy))])
    t = tf.transform.translation
    return (xyz @ rotation(tf.transform.rotation).T + [t.x, t.y, t.z])[:, :2]


class DockDetector(Node):
    def __init__(self):
        super().__init__('dock_detector')
        defaults = dict(target_shape='trapezoid_bay', scan_topic='scan',
                        pose_topic='detected_dock_pose', fixed_frame='odom', expected_frame='map',
                        x_map_frame_m=-1.0, y_map_frame_m=3.0, yaw_map_frame_deg=180.,
                        search_radius=.85, max_scan_age=.5, detection_timeout=.6,
                        distance_threshold=.025, min_points=5, min_length=.12, max_length=1.30,
                        angle_tolerance_deg=math.degrees(.20), position_tolerance=.45,
                        yaw_tolerance_deg=math.degrees(.45), **SHAPE_DEFAULTS)
        self.cfg = geometry_parameters({k: self.declare_parameter(k, v).value for k, v in defaults.items()})
        for k in ('search_radius', 'max_scan_age', 'detection_timeout', 'distance_threshold',
                  'min_length', 'max_length', 'position_tolerance', 'yaw_tolerance',
                  'angle_tolerance', 'max_apex_gap',
                  'dimension_tolerance', 'max_corner_gap', 'trapezoid_width', 'trapezoid_depth', 'trapezoid_max_line_gap'):
            if self.cfg[k] <= 0:
                raise ValueError(f'{k} must be positive')
        for k in ('v_offset', 'trapezoid_offset'):
            if not math.isfinite(self.cfg[k]) or self.cfg[k] < 0:
                raise ValueError(f'{k} must be finite and nonnegative')
        if self.cfg['min_points'] < 3 or self.cfg['min_length'] >= self.cfg['max_length']:
            raise ValueError('Require min_points >= 3 and min_length < max_length')
        if not 0 < self.cfg['expected_angle'] < math.pi:
            raise ValueError('expected_angle must be between zero and pi')
        if not 0 < self.cfg['trapezoid_flare_angle'] < math.pi/2:
            raise ValueError('trapezoid_flare_angle must be between zero and pi/2')
        if self.cfg['target_shape'] not in ('v_shaped_bay', 'trapezoid_bay'):
            raise ValueError('target_shape must be v_shaped_bay or trapezoid_bay')
        ids = self.declare_parameter('dock_ids', rclpy.Parameter.Type.STRING_ARRAY).value or []
        if len(ids) != len(set(ids)) or any(not i or '.' in i or '/' in i for i in ids):
            raise ValueError('dock_ids must be unique nonempty parameter-safe names')
        docks = {}
        for dock_id in ids:
            raw = {}
            for key, default in defaults.items():
                # Topics, frames and timing stay common to this robot instance.
                if key in ('target_shape', 'x_map_frame_m', 'y_map_frame_m', 'yaw_map_frame_deg') or key in SHAPE_DEFAULTS:
                    raw[key] = self.declare_parameter(f'docks.{dock_id}.{key}', self.get_parameter(key).value).value
                else:
                    raw[key] = self.cfg[key] if key in self.cfg else self.get_parameter(key).value
            candidate = geometry_parameters(raw)
            if candidate['target_shape'] not in ('v_shaped_bay', 'trapezoid_bay'):
                raise ValueError(f'{dock_id}: target_shape must be v_shaped_bay or trapezoid_bay')
            if not all(math.isfinite(candidate[k]) for k in ('x_map_frame_m', 'y_map_frame_m', 'expected_dock_yaw')):
                raise ValueError(f'{dock_id}: prior must be finite')
            docks[dock_id] = candidate
        mode = self.declare_parameter('coordinate_mode', 'xy').value
        if mode not in ('xy', 'gps'):
            raise ValueError(f'Unknown docking coordinate_mode: {mode}')
        if mode == 'gps':
            staging = self.declare_parameter('resolved_staging_poses_json', '').value
            if not ids or not staging or set(json.loads(staging)) != set(ids):
                raise ValueError('GPS docking requires resolved poses from the navigation launch')
            self.staging_publisher = self.create_publisher(
                String, '~/resolved_staging_poses',
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.staging_publisher.publish(String(data=staging))
        self.selection = Selection(docks)
        self.catalogue_mode = bool(ids)
        self.selection_stamp = 0
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.pub = self.create_publisher(PoseStamped, self.cfg['pose_topic'], 10)
        self.identified_pub = self.create_publisher(DockDetection, '~/detection', 10)
        self.select_service = self.create_service(SelectDock, '~/select_dock', self.select_dock)
        self.status = self.create_publisher(Bool, '~/detected', 10)
        self.markers = self.create_publisher(MarkerArray, '~/markers', 10)
        self.diagnostic_pub = self.create_publisher(DiagnosticArray, '~/diagnostics', 10)
        self.confidence_pub = self.create_publisher(Float32, '~/confidence', 10)
        self.last_diagnostic_wall = 0.
        self.scan_count = self.processed_count = self.match_count = 0
        self.last_scan_wall = time.monotonic()
        self.pending = None
        self.last_detection = None
        self.last_processed_stamp = None
        self.create_subscription(LaserScan, self.cfg['scan_topic'], self.on_scan, qos_profile_sensor_data)
        # Retry a scan briefly when TF is slightly behind the sensor stream.
        self.create_timer(0.05, self.process, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(
            ("Dock detector catalogue idle; select a named dock through ~/select_dock."
             if self.catalogue_mode else
             f"Dock detector active: {self.cfg['target_shape']} (perception only); parameters are startup-only."))

    def select_dock(self, request, response):
        if not self.catalogue_mode:
            response.success = False
            response.message = 'named selection requires nonempty dock_ids catalogue'
        else:
            response.success, response.message = self.selection.select(
                request.activate, request.dock_id, request.acquisition_id)
            if response.success:
                self.pending = None
                self.last_processed_stamp = None
                self.selection_stamp = self.get_clock().now().nanoseconds
                self.invalidate()
                if request.activate:
                    self.cfg = self.selection.docks[request.dock_id]
        response.dock_id = self.selection.dock_id
        response.acquisition_id = self.selection.acquisition_id
        return response

    def on_scan(self, scan):
        self.scan_count += 1
        self.last_scan_wall = time.monotonic()
        self.pending = scan
        self.received_at = time.monotonic()
        self.process()

    def report(self, reason, metrics=None, scan=None, throttled=False):
        now = time.monotonic()
        if throttled and now-self.last_diagnostic_wall < 1.:
            return
        self.last_diagnostic_wall = now
        values = dict(metrics or {})
        score = values.get('confidence')
        values.update(reason=reason, shape=self.cfg['target_shape'],
                      dock_id=self.selection.dock_id, acquisition_id=self.selection.acquisition_id,
                      scans_received=self.scan_count, scans_processed=self.processed_count,
                      matches=self.match_count,
                      match_fraction=self.match_count/max(1, self.processed_count))
        msg = DiagnosticArray()
        msg.header.stamp = scan.header.stamp if scan is not None else self.get_clock().now().to_msg()
        msg.header.frame_id = self.cfg['fixed_frame']
        status = DiagnosticStatus()
        status.name = self.get_fully_qualified_name()+'/match'
        status.hardware_id = 'lidar_dock_detector'
        status.level = DiagnosticStatus.OK if reason == 'matched' else DiagnosticStatus.WARN
        status.message = reason
        status.values = [KeyValue(key=k, value=json.dumps(v, allow_nan=False))
                         for k, v in values.items()]
        msg.status = [status]
        self.diagnostic_pub.publish(msg)
        self.confidence_pub.publish(Float32(data=float(score) if score is not None else 0.))

    def invalidate(self):
        self.status.publish(Bool(data=False))
        delete = Marker(action=Marker.DELETEALL)
        self.markers.publish(MarkerArray(markers=[delete]))
        self.last_detection = None

    def process(self):
        if getattr(self, 'catalogue_mode', False) and not self.selection.dock_id:
            self.pending = None
            return
        c = self.cfg
        now = time.monotonic()
        if self.last_detection is not None and now-self.last_detection > c['detection_timeout']:
            self.invalidate()
            self.report('detection_timeout', throttled=True)
        if now-self.last_scan_wall > c['detection_timeout']:
            self.invalidate()
            self.report('no_fresh_scan', throttled=True)
        scan = self.pending
        if scan is None:
            return
        stamp = Time.from_msg(scan.header.stamp)
        if getattr(self, 'catalogue_mode', False) and stamp.nanoseconds <= self.selection_stamp:
            self.pending = None
            return
        age = (self.get_clock().now()-stamp).nanoseconds / 1e9
        if age > c['max_scan_age'] or age < -0.1 or now-self.received_at > c['max_scan_age']:
            self.pending = None
            self.invalidate()
            self.report('stale_scan', {'scan_age_s': age}, scan)
            return
        key = (scan.header.stamp.sec, scan.header.stamp.nanosec)
        if key == self.last_processed_stamp:
            self.pending = None
            return
        if not scan.header.frame_id or not scan.ranges or scan.angle_increment == 0:
            self.pending = None
            self.invalidate()
            self.report('invalid_scan', scan=scan)
            return
        try:
            laser_tf = self.buffer.lookup_transform(c['fixed_frame'], scan.header.frame_id, stamp)
            prior_tf = self.buffer.lookup_transform(c['fixed_frame'], c['expected_frame'], stamp)
        except TransformException:
            self.report('waiting_for_tf', scan=scan, throttled=True)
            return
        self.pending = None
        self.last_processed_stamp = key
        ranges = np.asarray(scan.ranges)
        angles = scan.angle_min + np.arange(len(ranges))*scan.angle_increment
        good = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
        xy = np.column_stack([ranges[good]*np.cos(angles[good]), ranges[good]*np.sin(angles[good])])
        points = transform_points(xy, laser_tf)
        prior = transform_points(np.array([[c['x_map_frame_m'], c['y_map_frame_m']]]), prior_tf)[0]
        rot = rotation(prior_tf.transform.rotation)
        # Public priors use Nav2 inward heading; fitting uses the opening axis.
        expected_yaw = c['expected_dock_yaw']+math.atan2(rot[1, 0], rot[0, 0])-math.pi
        offset = c['v_offset'] if c['target_shape'] == 'v_shaped_bay' else c['trapezoid_offset']
        expected_apex = prior-offset*np.array([math.cos(expected_yaw), math.sin(expected_yaw)])
        points = points[np.linalg.norm(points-expected_apex, axis=1) <= c['search_radius']]
        keys = ('distance_threshold', 'min_points', 'min_length', 'max_length',
                'angle_tolerance', 'position_tolerance', 'yaw_tolerance')
        kwargs = {k: c[k] for k in keys}
        metrics = {}
        fit_started = time.monotonic()
        if c['target_shape'] == 'trapezoid_bay':
            detection = detect_trapezoid(
                points, expected_apex, expected_yaw, **kwargs,
                width=c['trapezoid_width'], depth=c['trapezoid_depth'],
                flare_angle=c['trapezoid_flare_angle'], max_line_gap=c['trapezoid_max_line_gap'],
                joint_refinement=c['joint_refinement'], diagnostics=metrics,
                dimension_tolerance=c['dimension_tolerance'], max_corner_gap=c['max_corner_gap'])
        else:
            detection = detect_v(points, expected_apex, expected_yaw, **kwargs,
                                 expected_angle=c['expected_angle'], max_apex_gap=c['max_apex_gap'],
                                 panel_width=c['v_shaped_bay.panel_width'], joint_refinement=c['v_shaped_bay.joint_refinement'],
                                 diagnostics=metrics)
            if detection is not None:
                metrics['fit_rms_m'] = detection.rms
        self.processed_count += 1
        metrics['processing_ms'] = (time.monotonic()-fit_started)*1000
        if detection is None:
            self.invalidate()
            self.report(metrics.get('reason', 'no_geometric_candidate'), metrics, scan)
            return
        self.match_count += 1
        self.report('matched', metrics, scan)
        pose = PoseStamped()
        pose.header.frame_id = c['fixed_frame']
        pose.header.stamp = scan.header.stamp  # Never replace measurement time with now.
        dock = detection.apex+offset*np.array([math.cos(detection.yaw), math.sin(detection.yaw)])
        pose.pose.position.x, pose.pose.position.y = map(float, dock)
        # Nav2 dock heading points into the bay, opposite the fitted opening axis.
        dock_yaw = math.atan2(math.sin(detection.yaw+math.pi), math.cos(detection.yaw+math.pi))
        pose.pose.orientation.z = math.sin(dock_yaw/2)
        pose.pose.orientation.w = math.cos(dock_yaw/2)
        self.pub.publish(pose)
        if getattr(self, 'catalogue_mode', False):
            identified = DockDetection(pose=pose, dock_id=self.selection.dock_id,
                                       acquisition_id=self.selection.acquisition_id)
            self.identified_pub.publish(identified)
        self.status.publish(Bool(data=True))
        self.last_detection = now
        line = Marker()
        line.header = pose.header
        line.ns = 'dock_target'; line.id = 0; line.type = Marker.LINE_LIST
        line.action = Marker.ADD; line.pose.orientation.w = 1.0
        line.scale.x = 0.02; line.color.g = 1.0; line.color.a = 1.0
        line.lifetime.sec = 1
        for arm in detection.arms:
            for x, y in arm:
                line.points.append(Point(x=float(x), y=float(y), z=0.1))
        arrow = Marker()
        arrow.header = pose.header; arrow.ns = 'parking_pose'; arrow.id = 1
        arrow.type = Marker.ARROW; arrow.action = Marker.ADD; arrow.pose = pose.pose
        arrow.scale.x = 0.3; arrow.scale.y = 0.04; arrow.scale.z = 0.04
        arrow.color.b = 1.0; arrow.color.a = 1.0; arrow.lifetime.sec = 1
        self.markers.publish(MarkerArray(markers=[line, arrow]))


def main(args=None):
    rclpy.init(args=args)
    node = DockDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
