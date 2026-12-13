#!/usr/bin/env python3
"""Onboard G1 PosNav execution, idle until Start Navigation is requested."""
import argparse
import json
import math
from pathlib import Path
import signal
import time

import numpy as np
import yaml
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String, Empty
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker
from unitree_api.msg import Request
from skimage.morphology import binary_dilation, disk
from g1_navigation_core import Navigation, velocity_xyz
from g1_final_approach import PosNav, FineApproachConfig, fine_metrics
from g1_navigation_core import result_reason, reason_message
from stg_error_recorder import STGErrorRecorder, STGErrorLog
from experiment_recorder import TrialRecorder, ExperimentSTGRecorder
from posnav_fmm.planner import plan_snapshot
from posnav_fmm.errors import PlanningRetry
from posnav_fmm.errors import StartInObstacle
from live_bev_core import (grid_start_status, obstacle_map_topic, OBSTACLE_MODES,
                           STATIC_TEST_WARNING)
from posnav_fmm.visibility import line_is_collision_free
from g1_control_pose import LatestControlPose, odometry_matrix
from g1_walk_guard import WalkGuardConfig
from g1_navigation_options import (add_navigation_options, checked_options, options_from_args,
                                   planning_options, FINE_DEFAULTS, guard_config, motion_config)
from g1_motion_policy import (effective_planning_config, source_identity, grid_identity, runtime_parameters,
    PLANNING_INFLATION_KEY, STOP_INFLATION_KEY, GOAL_EXEMPTION_ATTR)


def planar(message):
    p, q = message.pose.position, message.pose.orientation
    values = (p.x, p.y, q.x, q.y, q.z, q.w)
    if message.header.frame_id != 'map' or not all(math.isfinite(v) for v in values):
        raise ValueError('Expected finite map pose')
    norm = math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
    if norm < 1e-9:
        raise ValueError('Invalid pose quaternion')
    x, y, z, w = (v/norm for v in (q.x, q.y, q.z, q.w))
    return (p.x, p.y, math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))


def recovery_occupancy(occupancy, origin, resolution, pose, radius=.75, near_radius=.30):
    """Count uninflated occupied cell centers in body-frame quadrants.

    Half-open sectors are front [-45,45), left [45,135), back [135,225),
    right [225,315). Equal counts are resolved by that same order.
    """
    x, y, yaw = pose
    rows, cols = np.nonzero(occupancy)
    dx = origin[0] + (cols+.5)*resolution - x
    dy = origin[1] + (rows+.5)*resolution - y
    r2 = dx*dx + dy*dy
    selected = r2 <= radius*radius + 1e-12
    angle = (np.arctan2(dy[selected], dx[selected])-yaw+math.pi/4) % (2*math.pi)
    quadrant = angle/(math.pi/2)
    # Preserve half-open boundaries after translating grid/pose coordinates.
    nearest = np.rint(quadrant)
    quadrant = np.where(np.isclose(quadrant, nearest, rtol=0., atol=1e-12), nearest, quadrant)
    sectors = np.floor(quadrant).astype(int) % 4
    return dict(near_count=int(np.count_nonzero(r2 <= near_radius*near_radius+1e-12)),
                sector_counts=np.bincount(sectors, minlength=4).tolist())


class NavigationNode(Node):
    def __init__(self, config, record_stg_errors=False, stg_error_dir=None, experiment_dir=None,
                 obstacle_mode='dynamic', walk_guard=False, clearance_weight=0.,
                 clearance_safe_distance=.60, clip_stg_goal=False, **fine):
        self.navigation_options = checked_options(walk_guard, clearance_weight,
                                                 clearance_safe_distance, clip_stg_goal, **fine)
        if self.navigation_options['walk_turn'] and experiment_dir is None:
            raise ValueError('--walk-turn requires experiment recording (--record-experiment in LiveBEV)')
        map_topic = obstacle_map_topic(obstacle_mode)
        super().__init__('g1_navigation')
        self.obstacle_mode, self.navigation_map_topic = obstacle_mode, map_topic
        if obstacle_mode == 'static_test':
            self.get_logger().warning(STATIC_TEST_WARNING + '; map=' + map_topic)
        else:
            self.get_logger().info('Obstacle mode: dynamic; map=' + map_topic)
        self.cfg = effective_planning_config(yaml.safe_load(Path(config).read_text()),self.navigation_options)
        self.latest_control_pose = LatestControlPose(Navigation.pose_timeout, self.cfg['registration_timeout_s'])
        self.control_pose_status = dict(valid=False, reason='Waiting for latest-odometry control pose')
        self.last_control_pose_token = None
        self.control_reference_identity = None
        self.control_odom_source_stamp_ns = None
        self.error_log = None
        self.recording_error = None
        self.post_fine = None
        if record_stg_errors:
            directory = stg_error_dir or Path(__file__).resolve().parents[1]/'stg_error_results'
            self.error_log = STGErrorLog(directory)
            self.get_logger().info('STG error records: '+str(self.error_log.path))
        self.control = PosNav(self.plan, self.clear, self.navigation_route,
                                  STGErrorRecorder() if record_stg_errors else None,
                                  recovery=self.recovery_options,
                                   walk_guard=guard_config(self.navigation_options) if walk_guard else None,
                                  fine=FineApproachConfig(**{k: self.navigation_options[k] for k in FINE_DEFAULTS}))
        self.control.configure_motion(motion_config(self.navigation_options),
            legacy_omega=self.navigation_options['coarse_omega'],no_turn_out=self.navigation_options['no_turn_out'])
        self.runtime_sources=source_identity(Path(__file__).resolve().parent)
        self.task_map_identity=None
        self.experiment = None
        if experiment_dir is not None:
            parameters = {key: getattr(self.control, key) for cls in (Navigation, PosNav)
                          for key, value in vars(cls).items() if isinstance(value, (int, float))}
            parameters.pop('goal_tol', None)
            self.experiment = TrialRecorder(experiment_dir, dict(control=parameters, planning=self.cfg,
                obstacle_mode=obstacle_mode, navigation_map_topic=map_topic,
                navigation_options=self.navigation_options,
                walk_guard_config=vars(self.control.walk_guard.config) if walk_guard else None,
                runtime_parameters=self.runtime_parameters()))
            self.control.recorder = ExperimentSTGRecorder(self.experiment)
        self.goal = None
        self.goal_pose = None
        self.pose_source_stamp = None
        self.record_grid = self.record_grid_metadata = None
        self.last_health_time = -math.inf
        self.last_health_key = None
        self.occupancy = self.free = None
        self.allow_goal_in_inflation = False
        self.start_status_cache = None
        self.map_stamp = None
        self.last_status = None
        self.last_stg_selection = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.commands = self.create_publisher(Request, '/api/sport/request', 1)
        self.status = self.create_publisher(String, '/g1/navigation/status', latched)
        self.control_pose_output = self.create_publisher(PoseStamped, '/g1/navigation/control_pose', 1)
        # Read-only goal state for displays, distinct from the redraw command.
        self.goal_state = self.create_publisher(PoseStamped, '/g1/navigation/goal', latched)
        self.stg_display = self.create_publisher(Marker, '/g1/live_bev/stg_macro', latched)
        # This process is already separate from LiveBEV's cloud/BEV computation.
        # Depth one: use latest odometry, never drain a history to control motion.
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, self.cfg['odom_topic'], self.on_control_odom, latest)
        self.create_subscription(String, '/g1/live_bev/control_reference', self.on_control_reference, latched)
        self.create_subscription(OccupancyGrid, map_topic, self.on_map, latched)
        self.create_subscription(PoseStamped, '/g1/live_bev/goal_2d', self.on_goal, 10)
        self.create_subscription(Empty, '/g1/navigation/cancel', lambda _: self.cancel('Localization stopped or map reset'), 10)
        if self.experiment:
            self.create_subscription(String, '/g1/live_bev/status', self.on_health, latched)
            # Display-chain pose is kept separately, never used by control/error metrics.
            self.create_subscription(PoseStamped, '/g1/live_bev/robot', self.on_display_pose, 5)
        self.create_service(Trigger, '/g1/navigation/start', self.start)
        self.create_service(Trigger, '/g1/navigation/stop', self.stop)
        from g1_action_server import NavigationAction
        self.action = NavigationAction(self)
        self.create_timer(1./self.control.control_hz, self.tick)
        self.publish_status()

    def send(self, velocity):
        velocity = velocity_xyz(velocity)
        request = Request()
        request.header.identity.id = time.monotonic_ns()
        request.header.identity.api_id = 7105
        request.header.policy.noreply = True
        request.parameter = json.dumps({'velocity': list(velocity),
                                        'duration': self.control.duration})
        self.commands.publish(request)
        self.control.observe_walk_turn_command(time.monotonic(),velocity)
        if self.experiment:
            self.experiment.command(velocity, self.control.duration)

    def cancel(self, reason):
        self.last_stg_selection = None
        if self.post_fine is not None:
            if self.experiment:
                self.experiment.event('fine_post_completion_unavailable', reason='observation_cancelled: '+reason,
                    origin_trial_id=self.post_fine['origin_trial_id'])
            self.post_fine = None
        if self.control.active:
            self.send((0., 0.))
        if self.experiment:
            self.experiment.event('cancel', reason=reason, was_active=self.control.active)
        self.control.stop(reason)
        self.flush_recordings()
        self.publish_status()
        if hasattr(self, 'action'):
            self.action.update()

    def snapshot(self):
        if self.experiment:
            return self.experiment.snapshot(self.record_grid, self.record_grid_metadata)
        return None

    def on_health(self, msg):
        try:
            health = json.loads(msg.data)
        except (ValueError, TypeError):
            self.experiment.event('invalid_health_message', raw=msg.data)
            return
        key = (health.get('running'), str(health.get('message', '')).split(':')[0])
        now = time.monotonic()
        if now-self.last_health_time >= 1. or key != self.last_health_key:
            self.experiment.event('localization_health', health=health)
            self.last_health_time, self.last_health_key = now, key

    def flush_recordings(self):
        # Called only after command publication, including immediate stop paths.
        while self.control.walk_turn_events:
            data=self.control.walk_turn_events.popleft()
            if self.experiment:self.experiment.event('walk_turn',**data)
        if self.control.walk_turn_dropped and self.recording_error is None:
            self.recording_error='Walk-turn recording overflow'
            self.cancel(self.recording_error)
        if self.control.walk_guard is not None:
            while self.control.walk_guard.events:
                event, data = self.control.walk_guard.events.popleft()
                if self.experiment:
                    self.experiment.event(event, map_ref=self.snapshot(), **data)
        while self.control.recovery_events:
            event, data = self.control.recovery_events.popleft()
            if event == 'recovery_started':
                marker = Marker()
                marker.header.frame_id = 'map'
                marker.ns = 'stg_macro'
                marker.id = 0
                marker.action = Marker.DELETE
                self.stg_display.publish(marker)
            if self.experiment:
                self.experiment.event(event, map_ref=self.snapshot(), **data)
        while self.control.final_events:
            event, data = self.control.final_events.popleft()
            if event in ('fine_approach_started', 'fine_entry_align_started'):
                marker = Marker()
                marker.header.frame_id = 'map'
                marker.ns = 'stg_macro'
                marker.id = 0
                marker.action = Marker.DELETE
                self.stg_display.publish(marker)
            if self.experiment:
                self.experiment.event(event, map_ref=self.snapshot(), **data)
            if event == 'fine_approach_completed':
                self.post_fine = dict(due=time.monotonic()+3., final_goal=self.control.final_goal,
                    direction=self.control.position_direction, completion_stamp=self.pose_source_stamp,
                    origin_trial_id=self.experiment.trial_id if self.experiment else None)
                self.get_logger().info('Final approach completed: XY error %.4f m, yaw error %.4f rad; position tolerance not checked' %
                    (data['internal_error_m'], data['final_yaw_error_rad']))
        if self.experiment and self.experiment.writer.error and self.recording_error is None:
            self.recording_error = 'Experiment recording failed: '+self.experiment.writer.error
            self.get_logger().error(self.recording_error)
            self.cancel(self.recording_error)
        if self.experiment and self.error_log is None:
            self.control.recorder.completed.clear()
        if self.error_log is None or self.recording_error is not None:
            return
        try:
            self.error_log.flush(self.control.recorder)
        except (OSError, ValueError) as exc:
            self.recording_error = 'STG recording failed: '+str(exc)
            self.get_logger().error(self.recording_error)
            self.cancel(self.recording_error)

    def on_goal(self, msg):
        # Even a redraw of the same XY/yaw ends the old task.
        self.cancel('Goal redrawn; press Start Navigation')
        try:
            self.goal_pose = planar(msg)
            self.goal = self.goal_pose[:2]
            if self.experiment:
                self.experiment.event('goal_selected', source_stamp_ns=stamp_ns(msg), goal=self.goal_pose)
            marker = Marker()
            marker.header.frame_id = 'map'
            marker.ns = 'stg_macro'
            marker.id = 0
            marker.action = Marker.DELETE
            self.stg_display.publish(marker)
            self.publish_goal()
        except ValueError as exc:
            self.goal = None
            self.goal_pose = None
            self.control.reason = str(exc)
            if self.experiment:
                self.experiment.event('goal_rejected', reason=str(exc))
        self.publish_status()

    def on_control_reference(self, msg):
        old_identity = self.control_reference_identity
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError) as exc:
            data = {}  # The validator invalidates the lease, never keeps old T.
        changed = self.latest_control_pose.set_reference(data, time.monotonic())
        new = self.latest_control_pose.reference
        if changed and new:
            identity = (new['session_id'], new['map_epoch'])
            if old_identity is not None and old_identity != identity:
                self.control.map_time = -math.inf
                self.control.pose_time = -math.inf
                if self.control.active:
                    self.cancel('Control localization session or map epoch changed')
            self.control_reference_identity = identity
        self.refresh_control_pose()

    def on_control_odom(self, msg):
        try:
            matrix = odometry_matrix(msg, self.cfg['odom_frame'])
            source_stamp = stamp_ns(msg)
            if self.latest_control_pose.set_odometry(source_stamp/1e9, matrix, time.monotonic()):
                self.control_odom_source_stamp_ns = source_stamp
        except (ValueError, TypeError) as exc:
            self.latest_control_pose.seen_input = True
            self.latest_control_pose.odom = None
            self.latest_control_pose.error = str(exc)
        self.refresh_control_pose()

    def refresh_control_pose(self):
        source = self.latest_control_pose
        if not source.seen_input:
            return  # No production pose exists; deterministic controller fixtures may inject one.
        state = source.snapshot(time.monotonic())
        if state['valid'] and (self.map_stamp is None or self.map_stamp < state['required_map_stamp_ns']):
            state = dict(valid=False, reason='Waiting for selected map matching the control reference')
        self.control_pose_status = {k: v for k, v in state.items() if k not in ('transform', 'sample_time')}
        if not state['valid']:
            self.control.pose_time = -math.inf
            return
        matrix = state['transform']
        msg = PoseStamped(); msg.header.frame_id = 'map'
        msg.header.stamp.sec = self.control_odom_source_stamp_ns // 1000000000
        msg.header.stamp.nanosec = self.control_odom_source_stamp_ns % 1000000000
        self.control_pose_status['source_stamp_ns'] = self.control_odom_source_stamp_ns
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, matrix[:3, 3])
        quaternion = Rotation.from_matrix(matrix[:3, :3]).as_quat()
        msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = map(float, quaternion)
        token = (state['session_id'], state['revision'], self.control_odom_source_stamp_ns)
        if token != self.last_control_pose_token:
            self.on_pose(msg, sample_time=state['sample_time'])
            self.control_pose_output.publish(msg)
            if self.experiment:
                self.experiment.event('control_pose_sample', **self.control_pose_status)
            self.last_control_pose_token = token
        else:
            self.control.pose_time = state['sample_time']

    def on_pose(self, msg, sample_time=None):
        """Apply an internally validated control sample; not a ROS subscription."""
        try:
            self.control.pose = planar(msg)
            self.control.pose_time = time.monotonic() if sample_time is None else sample_time
            self.pose_source_stamp = stamp_ns(msg)
            self.control.pose_source_stamp_ns = self.pose_source_stamp
            if self.experiment:
                self.experiment.pose(self.control.pose, self.pose_source_stamp, self.control.state)
        except ValueError as exc:
            self.control.pose_time = -math.inf
            if self.experiment:
                self.experiment.event('pose_invalid', reason=str(exc), source_stamp_ns=stamp_ns(msg))

    def on_display_pose(self, msg):
        try:
            pose = planar(msg)
        except ValueError:
            return
        self.experiment.event('display_pose_sample', source_stamp_ns=stamp_ns(msg),
                              pose=pose, pose_source='live_bev_robot_display_only')

    def record_post_fine(self):
        """Passive observation only; never delays Action completion or commands motion."""
        pending = self.post_fine
        if pending is None:
            return
        now = time.monotonic()
        if self.control.active:
            reason = 'new_navigation_started'
        elif now < pending['due']:
            return
        elif (self.control.pose is not None and now-self.control.pose_time < self.control.pose_timeout
                and self.control.pose_time >= pending['due']
                and self.pose_source_stamp != pending['completion_stamp']):
            if self.experiment:
                self.experiment.event('fine_post_completion_3s', source_stamp_ns=self.pose_source_stamp,
                    pose_source='latest_fastlio_control_pose', pose=tuple(self.control.pose),
                    sample_time_monotonic=self.control.pose_time, observation_time_monotonic=now,
                    requested_time_monotonic=pending['due'], origin_trial_id=pending['origin_trial_id'],
                    final_goal=pending['final_goal'], position_direction=pending['direction'],
                    **fine_metrics(pending['final_goal'], pending['direction'], self.control.pose))
            self.post_fine = None
            return
        elif now < pending['due']+self.control.pose_timeout:
            return
        else:
            reason = 'no_fresh_sample_after_3s'
        if self.experiment:
            self.experiment.event('fine_post_completion_unavailable', reason=reason,
                                  origin_trial_id=pending['origin_trial_id'])
        self.post_fine = None

    def on_map(self, msg):
        try:
            stamp = msg.header.stamp.sec*1000000000 + msg.header.stamp.nanosec
            if msg.header.frame_id != 'map' or stamp == 0:
                self.control.map_time = -math.inf
                self.map_stamp = None
                if self.experiment:
                    self.experiment.event('map_invalid', reason='Expected nonzero map timestamp in map frame',
                                          source_stamp_ns=stamp)
                return
            if stamp == self.map_stamp:
                return  # Republishing retained maps must not refresh validity.
            age = max(0., (self.get_clock().now().nanoseconds-stamp)/1e9)
            self.control.map_time = time.monotonic()-age
            self.map_stamp = stamp
            data = np.asarray(msg.data).reshape(msg.info.height, msg.info.width)
            if data.size == 0 or not math.isclose(msg.info.resolution, .05, abs_tol=1e-8):
                raise ValueError('Expected 5 cm task grid')
            self.occupancy = data != 0
            self.origin = np.array([msg.info.origin.position.x, msg.info.origin.position.y])
            self.resolution = .05
            self.free = ~binary_dilation(self.occupancy, disk(self.cfg[PLANNING_INFLATION_KEY]))
            # 2026-11-26: 停止侧膨胀可单独设定（默认跟随规划膨胀）
            stop_cells = self.cfg.get(STOP_INFLATION_KEY)
            self.stop_free = (self.free if stop_cells is None else
                              ~binary_dilation(self.occupancy, disk(stop_cells)))
            self.task_map_identity=grid_identity(self.occupancy,self.origin,self.resolution)
            self.control.map_revision = stamp
            if getattr(self,'stop_free',None) is not None:
                owner=self
                def _stop_clear(a,b,_o=owner):
                    return line_is_collision_free(_o.cell(a), _o.cell(b), _o.stop_free)
                self.control.stop_clear=_stop_clear
            self.refresh_control_pose()
            if self.experiment:
                self.record_grid = data.astype(np.int8)
                p, q = msg.info.origin.position, msg.info.origin.orientation
                self.record_grid_metadata = dict(source_stamp_ns=stamp, frame_id=msg.header.frame_id,
                    obstacle_mode=self.obstacle_mode, navigation_map_topic=self.navigation_map_topic,
                    resolution_m=msg.info.resolution, width=msg.info.width, height=msg.info.height,
                    origin_position=[p.x, p.y, p.z], origin_quaternion=[q.x, q.y, q.z, q.w])
        except (ValueError, TypeError) as exc:
            self.control.map_time = -math.inf
            if self.experiment:
                self.experiment.event('map_invalid', reason=str(exc))

    def cell(self, xy):
        col, row = np.floor((np.asarray(xy)-self.origin)/self.resolution).astype(int)
        return (row, col)

    def recovery_options(self, pose):
        return recovery_occupancy(self.occupancy, self.origin, self.resolution, pose,
            self.control.recovery_radius, self.control.recovery_near_radius)

    def start_status(self):
        xy = None if self.control.pose is None else self.control.pose[:2]
        key = (self.map_stamp, xy)
        cached = self.start_status_cache
        if cached is None or cached[0] != key:
            status = grid_start_status(getattr(self,'stop_free',None) if getattr(self,'stop_free',None) is not None else self.free, getattr(self, 'origin', None),
                                       getattr(self, 'resolution', None), xy)
            self.start_status_cache = (key, status)
        return self.start_status_cache[1]

    def require_start_free(self):
        xy = None if self.control.pose is None else self.control.pose[:2]
        status = grid_start_status(getattr(self,'stop_free',None) if getattr(self,'stop_free',None) is not None else self.free,
                                   getattr(self, 'origin', None),
                                   getattr(self, 'resolution', None), xy, nearest=False)
        if status['start_free'] is not True:
            reason = status['start_rejection_reason']
            if reason == 'start_in_obstacle':
                raise StartInObstacle(reason+': current cell is occupied after obstacle inflation')
            raise ValueError(reason)

    # 2026-12-11 现场特化：pre 点向左偏 0.10 m（补偿右脚起步右偏），仅今天场景用
    DEMO_PRE_LATERAL_M = 0.00   # 2026-12-11 17:25 现场试验：关闭 pre 横偏
    # 2026-12-11 现场特化：pre 逐级回退距离（米）
    PRE_FALLBACK_M = (1.00, 0.60, 0.40)

    def navigation_route(self, goal):
        """Use pre only when its cell and the complete pre-to-goal segment are free."""
        self.require_start_free()
        # 2026-12-11 现场：终点/pre/pre→goal 段统一用停止膨胀(0.10 m)判，
        # 与末端 fine 段的执行判据一致；否则架子会把 pre 段误杀。
        free = getattr(self, 'stop_free', None)
        if free is None:
            free = self.free
        def free_point(point):
            r, c = self.cell(point)
            return 0 <= r < free.shape[0] and 0 <= c < free.shape[1] and free[r,c]
        if not free_point(goal[:2]):
            return dict(pre=None, reason='Final goal is outside the map or occupied after obstacle inflation')
        short_request = (self.control.short_direct if self.control.active else
            self.control.pose is not None and
            math.dist(self.control.pose[:2],goal[:2]) <= self.control.short_direct_range+1e-12)
        if short_request:
            return dict(pre=None, reason='Short-distance request: skip pre point')
        # 2026-12-11 现场特化：pre 逐级回退（1.00 → 0.60 → 0.40 → 不用 pre）
        # 每一级都带同样的左偏，用于补偿起步先迈右脚造成的右偏
        _lat = self.DEMO_PRE_LATERAL_M
        _reasons = []
        for _d in self.PRE_FALLBACK_M:
            _pre = (goal[0] - _d*math.cos(goal[2]) - _lat*math.sin(goal[2]),
                    goal[1] - _d*math.sin(goal[2]) + _lat*math.cos(goal[2]))
            if not free_point(_pre):
                _reasons.append('%.2f:occupied' % _d)
                continue
            if not line_is_collision_free(self.cell(_pre), self.cell(goal[:2]), free):
                _reasons.append('%.2f:blocked' % _d)
                continue
            return dict(pre=_pre, reason='Pre selected at %.2f m' % _d)
        return dict(pre=None, reason='No usable pre (%s); direct to goal' % ','.join(_reasons))

    def clear(self, start, end, limit):
        start, end = np.asarray(start), np.asarray(end)
        distance = np.linalg.norm(end-start)
        if distance > limit:
            end = start + (end-start)*(limit/distance)
        clear = line_is_collision_free(self.cell(start), self.cell(end), self.free)
        if not clear and self.experiment:
            self.experiment.obstacles += 1
            self.experiment.event('passage_blocked', start_xy=start, checked_end_xy=end,
                                  limit_m=limit if math.isfinite(limit) else None, map_ref=self.snapshot())
        return clear

    def plan(self, pose, goal):
        self.last_stg_selection = None
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.ns = 'stg_macro'
        marker.id = 0
        marker.action = Marker.DELETE
        map_ref = self.snapshot()
        planning_started = time.monotonic()
        if self.experiment:
            self.experiment.event('planning_started', attempt_id=self.experiment.attempt+1,
                                  start_xy=pose, goal_xy=goal, map_ref=map_ref)
        try:
            plan = plan_snapshot(self.occupancy, self.origin, self.resolution, pose, goal,
                # T1 终点用 stop 膨胀
                inflation_cells=(self.cfg[STOP_INFLATION_KEY]
                    if (getattr(self.control,'final_goal',None) is not None and
                        math.hypot(goal[0]-self.control.final_goal[0],
                                   goal[1]-self.control.final_goal[1]) < .05 and
                        self.cfg.get(STOP_INFLATION_KEY)) else self.cfg[PLANNING_INFLATION_KEY]),
                step_cells=self.cfg['fmm_step_cells'],
                max_stgs=self.cfg['fmm_max_stgs'], min_step_cells=self.cfg['fmm_min_step_cells'],
                direct_goal_range=self.control.direct_stg_range,
                allow_goal_in_inflation=bool(self.allow_goal_in_inflation),  # 2026-12-11 现场 B：允许终点在停止膨胀内
                allow_start_in_inflation=bool(getattr(self,'stop_free',None) is not None and
                    self.stop_free[tuple(int(v) for v in self.cell(pose))]),
                **planning_options(self.navigation_options))
        except Exception as exc:
            if self.experiment:
                self.experiment.planning(pose, goal, map_ref,
                    'retry' if isinstance(exc, PlanningRetry) else 'error', str(exc),
                    duration_s=time.monotonic()-planning_started)
            if isinstance(exc, PlanningRetry):
                self.stg_display.publish(marker)
            raise
        # 2026-12-11 现场 C 方案：把 rollout 格子转成米，供"沿路径 2 m"停止判据
        try:
            plan.rollout_xy = [(float(self.origin[0] + (c + .5) * self.resolution),
                                float(self.origin[1] + (r + .5) * self.resolution))
                               for r, c in (plan.rollout_rc or [])]
        except Exception:
            plan.rollout_xy = None
        self.last_stg_selection = getattr(plan,'stg_selection',None)
        if self.last_stg_selection is not None:
            self.last_stg_selection=dict(self.last_stg_selection,
                task_map_sha256=self.task_map_identity['sha256'] if self.task_map_identity else None,
                pose_source_stamp_ns=getattr(self.control,'pose_source_stamp_ns',None),
                planned_monotonic=planning_started)
        if self.experiment:
            self.experiment.planning(pose, goal, map_ref,
                'selected' if plan.stg_xy is not None else 'no_stg', plan.reason,
                stg=plan.stg_xy, rollout_rc=plan.rollout_rc,
                final_stg=getattr(plan, 'final_stg', False),
                stg_selection=self.last_stg_selection,
                duration_s=time.monotonic()-planning_started)
        if plan.stg_xy is not None:
            marker.action = Marker.ADD
            marker.type = Marker.SPHERE
            marker.pose.orientation.w = 1.
            marker.pose.position.x, marker.pose.position.y = plan.stg_xy
            marker.pose.position.z = .1
            marker.scale.x = marker.scale.y = marker.scale.z = .15
            marker.color.r = marker.color.b = marker.color.a = 1.
        self.stg_display.publish(marker)
        return plan

    def start(self, _, response):
        try:
            if self.action.busy:
                raise ValueError('An Action goal owns navigation')
            self.begin_navigation(self.goal_pose)
            response.success = True
            response.message = 'Navigation started'
        except ValueError as exc:
            response.success = False
            response.message = str(exc)
        if self.experiment:
            self.experiment.event('start_request', accepted=response.success, message=response.message)
        self.publish_status()
        return response

    def begin_navigation(self, goal_pose):
        # 2026-12-11 现场：把“允许终点在膨胀内”传给控制器，
        # 否则 _goal_clear() 会退回 0.35 m 规划膨胀，末端入口仍被架子挡住
        setattr(self.control,GOAL_EXEMPTION_ATTR,bool(getattr(self,GOAL_EXEMPTION_ATTR)))
        """Shared entry; caller holds the node's mutually exclusive callback group."""
        self.refresh_control_pose()
        if self.experiment and self.experiment.writer.error:
            raise ValueError('Experiment recording failed: '+self.experiment.writer.error)
        if self.recording_error is not None:
            raise ValueError(self.recording_error)
        if goal_pose is None:
            raise ValueError('Draw the goal arrow first')
        problem = self.control.input_problem(time.monotonic())
        if problem:
            raise ValueError(problem)
        self.require_start_free()
        self.control.start(goal_pose, time.monotonic())
        self.last_stg_selection = None
        self.record_post_fine()  # Mark a previous 3s observation unavailable on a new task.
        self.goal_pose = tuple(goal_pose)
        self.goal = self.goal_pose[:2]
        if self.experiment:
            self.experiment.begin(self.goal_pose, self.control.pose, self.pose_source_stamp, None)
            self.experiment.event('runtime_parameters',parameters=self.runtime_parameters(),
                                  task_map_identity=self.task_map_identity)
            self.experiment.event('initial_task_map', map_ref=self.snapshot())
        self.publish_goal()

    def publish_goal(self):
        """Publish the selected/started map goal without feeding the input topic."""
        x, y, yaw = self.goal_pose
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = float(x), float(y)
        msg.pose.orientation.z = math.sin(yaw/2.)
        msg.pose.orientation.w = math.cos(yaw/2.)
        self.goal_state.publish(msg)

    def stop(self, _, response):
        if self.experiment:
            self.experiment.event('stop_request')
        self.cancel('Stopped by user')
        response.success = True
        response.message = 'Navigation stopped'
        return response

    def tick(self):
        self.refresh_control_pose()
        self.action.update()
        try:
            if self.control.active and not self.control.input_problem(time.monotonic()):
                self.require_start_free()
            velocity = self.control.tick(time.monotonic())
            if velocity is not None:
                self.send(velocity)
        except StartInObstacle:
            self.cancel('start_in_obstacle')
        except Exception as exc:
            self.cancel('Navigation stopped: '+str(exc))
        # Disk I/O follows command publication, never precedes the stop command.
        self.flush_recordings()
        self.record_post_fine()
        self.publish_status()
        self.action.update()

    def destroy_node(self):
        self.action.close()
        return super().destroy_node()

    def runtime_parameters(self):
        return runtime_parameters(self.control,self.cfg,self.navigation_options,self.runtime_sources)

    def publish_status(self):
        c = self.control
        message = c.paused or reason_message(c.reason)
        if self.obstacle_mode == 'static_test':
            message = STATIC_TEST_WARNING + '; ' + message
        status = json.dumps(dict(active=c.active, state=c.state, message=message,
                                 controller_reason=c.reason,reason=result_reason(c.reason),
                                 short_direct=c.short_direct,short_direct_range_m=c.short_direct_range,
                                 short_large_angle=c.short_large_angle,
                                 obstacle_mode=self.obstacle_mode,
                                 navigation_map_topic=self.navigation_map_topic,
                                 dynamic_obstacles_used=self.obstacle_mode == 'dynamic',
                                 navigation_options=self.navigation_options,
                                 runtime_parameters=self.runtime_parameters(),task_map_identity=self.task_map_identity,
                                 stg_selection=self.last_stg_selection,
                                 motion_diagnostics=c.motion_status(),
                                 stop_path_diagnostics=c.stop_path_status(),
                                 **c.walk_turn_status(),
                                 fine_entry_diagnostics=c.entry_status(),
                                 walk_guard_diagnostics=(self.control.walk_guard.status(time.monotonic())
                                     if self.control.walk_guard is not None else None),
                                 control_pose_source='latest_fastlio', control_pose=self.control_pose_status,
                                 **self.start_status(),
                                 stg=c.stg, recovery_count=c.recovery_count,
                                 recovery_limit=c.recovery_limit, planning_failures=c.planning_failures,
                                 recovery_direction=c.recovery_direction,
                                 recovery_sector_counts=c.recovery_counts, pre=c.pre,
                                 coarse_target=c.goal if c.final_goal else None,
                                 final_goal=c.final_goal, internal_error_m=c.final_error_m,
                                 final_yaw_error_rad=c.final_yaw_error,
                                 position_tolerance_checked=False))
        if status != self.last_status:
            self.status.publish(String(data=status))
            self.last_status = status
            if self.experiment:
                self.experiment.event('navigation_status', status=json.loads(status))
        if self.experiment and self.experiment.trial_id and not c.active:
            age = time.monotonic()-c.pose_time
            self.experiment.finish(c.reason, c.pose, age if math.isfinite(age) else None,
                                   c.input_problem(time.monotonic()), self.snapshot())

    def close_recordings(self):
        if self.error_log is not None:
            self.error_log.close()
        if self.experiment is not None:
            self.experiment.close()


def stamp_ns(message):
    return message.header.stamp.sec*1000000000 + message.header.stamp.nanosec


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=Path(__file__).resolve().parents[1]/'fastlio/config/live_bev.yaml')
    parser.add_argument('--record-stg-errors', action='store_true',
                        help='Save per-STG poses, anomalies and valid XY L2 errors as JSONL')
    parser.add_argument('--experiment-dir', type=Path, help='Internal: existing experiment session directory')
    parser.add_argument('--obstacle-mode', choices=OBSTACLE_MODES, default='dynamic',
                        help='static_test ignores realtime obstacles; controlled static-map experiments only')
    add_navigation_options(parser)
    args = parser.parse_args()
    options_from_args(args)  # Reject malformed options before creating ROS resources.
    rclpy.init()
    node = NavigationNode(args.config, record_stg_errors=args.record_stg_errors,
                          experiment_dir=args.experiment_dir, obstacle_mode=args.obstacle_mode,
                          **options_from_args(args))
    if getattr(args, 'fmm_stop_inflation_cells', None):
        node.cfg['fmm_stop_inflation_cells'] = int(args.fmm_stop_inflation_cells)
        node.get_logger().info('Stop-side inflation overridden to '+str(args.fmm_stop_inflation_cells)+' cells')
    if getattr(args, 'allow_goal_in_inflation', False):
        node.allow_goal_in_inflation = True
        node.get_logger().info('Goal inside planning inflation allowed (stop-side band exempt)')
    def interrupted(*_):
        raise KeyboardInterrupt
    # Keep ROS alive until the final zero velocity has been published.
    signal.signal(signal.SIGINT, interrupted)
    signal.signal(signal.SIGTERM, interrupted)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cancel('Navigation process stopped')
        node.close_recordings()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
