"""G1 turn/walk state machine; no ROS, command acknowledgements or watchdog."""
import math
from collections import deque
from posnav_fmm.errors import PlanningRetry, GoalUnreachable
from g1_walk_guard import WalkGuard, FreshSampleWindow
from g1_motion_policy import MotionPolicy
from g1_walk_lateral import WalkLateral, trajectory


def velocity_xyz(velocity):
    """Accept legacy (vx, wz) commands and full (vx, vy, wz) commands."""
    if len(velocity) == 2:
        return (velocity[0], 0., velocity[1])
    if len(velocity) == 3:
        return tuple(velocity)
    raise ValueError('Expected (vx, wz) or (vx, vy, wz)')


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


REASON_ALIASES = {
    'Stopped': 'stopped', 'Stopped by user': 'stopped_by_user',
    'Goal redrawn; press Start Navigation': 'goal_redrawn',
    'Localization stopped or map reset': 'localization_stopped',
    'Control localization session or map epoch changed': 'localization_changed',
    'Navigation process stopped': 'shutdown',
    'Action cancelled': 'cancelled', 'Action timeout': 'timeout',
    'No valid STG; navigation stopped': 'no_stg',
}
REASON_TEXT = {
    'stopped': 'Navigation stopped', 'stopped_by_user': 'Stopped by operator',
    'goal_redrawn': 'Goal changed; a new start is required',
    'localization_stopped': 'Localization stopped or map reset',
    'localization_changed': 'Control localization session or map epoch changed',
    'shutdown': 'Navigation process stopped', 'cancelled': 'Action cancelled',
    'timeout': 'Action timeout', 'no_stg': 'Planner returned no valid STG',
    'recovery_exhausted': 'Recovery attempt budget exhausted',
    'start_in_obstacle': 'Current position is occupied after stop inflation',
    'final_goal_behind': 'Final goal is behind the body inside the near-end guard',
    'fine_position_settle_timeout': 'Final position did not settle within the fresh-input budget',
    'fine_entry_align_timeout': 'Final entry alignment time or attempt budget exhausted',
    'fine_lateral_exceeded': 'Near-end lateral deviation exceeded its bound',
    'fine_passage_blocked': 'Final passage remained blocked',
    'coarse_turn_timeout': 'Coarse turn fresh-input time budget exhausted',
    'coarse_turn_align_limit': 'Coarse turn attempt budget exhausted',
    'walk_guard_align_limit': 'Walk realignment attempt budget exhausted',
    'walk_guard_align_timeout': 'Walk realignment timeout',
    'walk_guard_stop_timeout': 'Body did not stop turning within the fresh-input budget',
    'walk_guard_no_progress_limit': 'Walking made insufficient progress after bounded replans',
    'walk_turn_heading_limit_near_stg': 'Heading exceeded walk-turn limit inside the no-realignment segment',
    'walk_turn_lateral_limit_near_stg': 'Lateral distance from the locked walking line exceeded its bound',
    'walk_turn_reference_invalid_near_stg': 'Locked walking reference is missing or invalid near STG',
    'close_stg_align_limit': 'Short-distance turn failed to align within the attempt budget',
    'close_stg_turn_timeout': 'Short-distance turn fresh-input time budget exhausted',
    'close_stg_pose_inconsistent': 'Control pose changed without an independent source sample',
    'no_pose': 'No control pose available', 'pose_stale': 'Control pose is stale',
    'start_failed': 'Navigation could not start; see raw controller_reason for detail',
    'controller_reason_missing': 'Controller ended without a reason string',
}


def result_reason(reason):
    """Stable known codes; preserve unknown detail instead of navigation_error."""
    return REASON_ALIASES.get(reason, reason) or 'controller_reason_missing'


def reason_message(reason):
    code = result_reason(reason)
    text = REASON_TEXT.get(code)
    return (text+' ['+code+']') if text else reason


class Navigation:
    control_hz = 50.
    duration = .1
    pose_timeout = .3
    map_timeout = 1.
    speed = .5
    omega = 1.
    stop_clear = None              # 2026-11-26: 停止侧判据（0.20m 膨胀），规划仍用 0.35m
    left_tol = .12
    right_tol = -.18
    epsilon = .150
    small_turn_angle = .4
    min_turn_angle = .03
    turn_settle = .75
    # Closed-loop turn stop (2026-11-21): the fixed settle is a lower bound; walk
    # only starts once the measured body yaw rate is small (or the extra bound
    # expires). Measured on the 619 run: the body still turned 27-55 deg/s for
    # ~1.2 s after the zero command while walk began at 0.76 s.
    turn_stop_yaw_rate = .15          # rad/s, approx 8.6 deg/s
    turn_stop_window = .30            # s of pose history used for the rate
    turn_stop_extra = 1.5             # s beyond turn_settle before giving up
    walk_settle = .50
    goal_tol = .50
    plan_retry_s = 1.
    recovery_speed = .5
    recovery_duration = 1.
    recovery_radius = .75
    recovery_near_radius = .30
    recovery_limit = 3
    recovery_failure_limit = 3

    def __init__(self, plan, clear, recorder=None, recovery=None, walk_guard=None, motion=None):
        self.plan = plan
        self.clear = clear
        self.recorder = recorder
        self.recovery = recovery
        self.walk_guard = None if walk_guard is None else WalkGuard(walk_guard)
        self.map_revision = None
        self.recovery_events = deque()
        self.reset_recovery()

        self.pose = None
        self.pose_time = self.map_time = -math.inf
        self.yaw_samples = deque(maxlen=128)
        self.active = False
        self.state = 'idle'
        self.reason = 'Ready'
        self.paused = ''
        self.stg = None
        self.origin = self.direction = None
        self.configure_motion(motion or MotionPolicy())

    def configure_motion(self, policy, legacy_omega=None, no_turn_out=False):
        if self.active:raise ValueError('Motion policy cannot change during navigation')
        if not isinstance(policy,MotionPolicy) or not isinstance(no_turn_out,bool):
            raise ValueError('Expected validated motion policy and boolean excursion switch')
        if legacy_omega is not None and (isinstance(legacy_omega,bool) or not math.isfinite(legacy_omega) or not 0<legacy_omega<=1.):
            raise ValueError('Invalid legacy coarse omega')
        if (policy.near_stg_no_realign or policy.coarse_turn_profile or policy.walk_turn or policy.walk_lateral) and self.walk_guard is None:
            raise ValueError('Round-one motion candidates require --walk-guard')
        if policy.walk_turn:
            cap=getattr(self,'wz_max',1.)
            if not math.isfinite(cap) or not 0 < policy.walk_turn_max_wz <= cap:
                raise ValueError('Walk-turn cap exceeds this controller wz_max')
            if policy.walk_turn_limit_deg <= self.walk_guard.config.align_deg:
                raise ValueError('Walk-turn limit must exceed guard alignment angle')
        self.motion = policy
        self.walk_turn_events=deque(maxlen=64)
        self.walk_turn_dropped=0
        self.walk_turn_last_sample=-math.inf
        self.walk_turn_last_state=None
        self.walk_turn_last_command=None
        self.walk_turn_last_err_deg=self.walk_turn_last_wz=None
        self.walk_turn_applied=False
        self.omega = type(self).omega if legacy_omega is None else legacy_omega
        self.turn_out_enabled = not no_turn_out
        self._reset_motion_segment()

    def _reset_motion_segment(self):
        self.walk_lateral_feedback = WalkLateral()
        self.walk_lateral_diagnostics = dict(enabled=self.motion.walk_lateral, active=False)
        self.motion_stg = None
        self.motion_origin = self.motion_direction = None
        self.near_stg_latched = False
        self.profile_attempts = 0
        self.profile_heading = self.profile_clock_start = None
        self.profile_turn_sign = 0.
        self.profile_samples = FreshSampleWindow()
        self.motion_axis_pending = True
        self.motion_axis_phase = 'planned'
        self.close_stg = False
        self.close_attempts = 0
        self.close_clock_start = None
        self.close_samples = FreshSampleWindow()
        self.close_step_origin = None
        self.last_near_stg_guard = None
        self._walk_segment_observation = None

    def _motion_segment(self):
        if ((self.motion.near_stg_no_realign or self.motion.coarse_turn_profile or self.close_stg) and
                self.motion_stg == self.stg and self.motion_direction is not None):
            return  # A repeated plan for the same point must not clear its latch/budget.
        self._reset_motion_segment()
        self.motion_stg = self.stg
        self.motion_origin = tuple(self.pose[:2])
        delta = tuple(g-p for g,p in zip(self.stg,self.motion_origin))
        distance = math.hypot(*delta)
        self.motion_direction = tuple(d/distance for d in delta) if distance else (0.,0.)

    def motion_remaining(self):
        if self.motion_direction is None or self.stg is None or self.pose is None:return None
        return sum((g-p)*u for g,p,u in zip(self.stg,self.pose,self.motion_direction))

    def _aligned_motion_axis(self):
        """Freeze pose->STG at actual walk entry, not body yaw or planning time."""
        if not self.motion_axis_pending:
            return
        if self.near_stg_latched:
            # A latched last-30cm segment keeps its axis through pauses/replans.
            self.motion_axis_pending = False
            return
        self.motion_origin = tuple(self.pose[:2])
        delta = tuple(g-p for g,p in zip(self.stg,self.motion_origin))
        distance = math.hypot(*delta)
        self.motion_direction = tuple(d/distance for d in delta) if distance else (0.,0.)
        self.motion_axis_phase = 'aligned_walk_entry'
        self.motion_axis_pending = False

    def _stg_heading(self):
        return wrap(math.atan2(self.stg[1]-self.pose[1], self.stg[0]-self.pose[0])-self.pose[2])

    def _close_event(self, name, now, **data):
        if self.walk_guard is not None:
            self.walk_guard.event(name, now, **data)

    def _start_close_turn(self, now):
        if self.close_attempts >= self.motion.close_stg_attempts:
            self.stop('close_stg_align_limit')
            return (0.,0.)
        self.close_attempts += 1
        self.motion_axis_pending = True
        if self.close_clock_start is None:self.close_clock_start = now
        self.close_samples.pause_samples()
        self.state = 'turn'
        self.reason = 'Short-distance STG: aligning before straight steps'
        self._close_event('close_stg_turn_started', now, attempt=self.close_attempts,
                          heading_error_deg=math.degrees(self._stg_heading()))
        return (0.,0.)

    def _close_turn_tick(self, now):
        samples = self.close_samples
        samples.observe_value(self.pose_time, self.pose[2], now, self.pose_timeout,
                              identity=getattr(self,'pose_source_stamp_ns',None))
        if samples.samples and samples.samples[-1][1] != self.pose[2]:
            self.stop('close_stg_pose_inconsistent')
            return (0.,0.)
        elapsed = samples.settle_elapsed(self.close_clock_start, now, self.pose_timeout, self.pose_timeout)
        if elapsed >= self.motion.coarse_turn_timeout_s-1e-9:
            self.stop('close_stg_turn_timeout')
            return (0.,0.)
        error = self._stg_heading()
        if self.state == 'turn':
            if abs(math.degrees(error)) <= self.motion.coarse_turn_stop_deg+1e-9:
                return self.wait('turn_settle', now, self.turn_settle)
            cfg = self.motion
            cap = cfg.coarse_turn_near_wz if abs(math.degrees(error)) <= cfg.coarse_turn_slow_deg else cfg.coarse_turn_max_wz
            rate = min(max(cfg.coarse_turn_kp*abs(error), cfg.coarse_turn_min_wz), cap)
            return (0., math.copysign(rate,error))
        if not self.turn_settled(now):return (0.,0.)
        if abs(math.degrees(error)) > self.motion.close_stg_release_deg+1e-9:
            return self._start_close_turn(now)
        return self.begin_walk(now)

    def _near_stg(self, now):
        remaining = self.motion_remaining()
        if (self.motion.near_stg_no_realign and not self.near_stg_latched and remaining is not None and
                remaining <= self.motion.near_stg_distance+1e-12):
            self.near_stg_latched = True
            self.walk_guard.event('near_stg_no_realign',now,remaining_m=remaining,
                pose=tuple(self.pose),stg=self.stg,axis=self.motion_direction,
                source_stamp_ns=getattr(self,'pose_source_stamp_ns',None))
        return self.motion.near_stg_no_realign and self.near_stg_latched

    def motion_status(self):
        return dict(near_stg_latched=self.near_stg_latched,remaining_m=self.motion_remaining(),
            origin=self.motion_origin,direction=self.motion_direction,profile_attempts=self.profile_attempts,
            axis_phase=self.motion_axis_phase,close_stg=self.close_stg,close_attempts=self.close_attempts,
            profile_heading=self.profile_heading,profile_fresh_s=self.profile_samples.settle_fresh_s,
            pose=tuple(self.pose) if self.pose is not None else None,
            source_stamp_ns=getattr(self,'pose_source_stamp_ns',None),
            sample_time=self.pose_time if math.isfinite(self.pose_time) else None,
            walk_geometry=self.walk_geometry(),last_near_stg_guard=self.last_near_stg_guard)

    def walk_geometry(self):
        """Two angular references plus signed metres from the frozen walking line."""
        data=dict(axis_valid=False,point_bearing_deg=None,point_error_deg=None,
            axis_heading_deg=None,axis_error_deg=None,lateral_m=None,
            heading_limit_deg=self.motion.walk_turn_limit_deg,
            lateral_limit_m=self.motion.near_stg_lateral_limit_m)
        if self.pose is None or self.stg is None:return data
        try:
            if not all(math.isfinite(v) for v in (*self.pose,*self.stg)):return data
            bearing=math.atan2(self.stg[1]-self.pose[1],self.stg[0]-self.pose[0])
            data.update(point_bearing_deg=math.degrees(bearing),point_error_deg=math.degrees(wrap(bearing-self.pose[2])))
            if self.motion_direction is None or self.motion_origin is None:return data
            ux,uy=self.motion_direction;ox,oy=self.motion_origin
            if not all(math.isfinite(v) for v in (ux,uy,ox,oy)):return data
            norm=math.hypot(ux,uy)
            if norm<=1e-9:return data
            ux,uy=ux/norm,uy/norm
            axis_heading=math.atan2(uy,ux)
            data.update(axis_valid=True,axis_heading_deg=math.degrees(axis_heading),
                axis_error_deg=math.degrees(wrap(axis_heading-self.pose[2])),
                lateral_m=-(self.pose[0]-ox)*uy+(self.pose[1]-oy)*ux)
        except (TypeError,ValueError,OverflowError):pass
        return data

    def _near_walk_guard(self,now):
        """Near-point straight walking uses the frozen axis, never a shrinking ray."""
        if not (self.motion.walk_turn and not self.close_stg and self._near_stg(now)):return None
        data=self.walk_geometry()
        reason=('walk_turn_reference_invalid_near_stg' if not data['axis_valid'] else
                'walk_turn_lateral_limit_near_stg' if abs(data['lateral_m'])>self.motion.near_stg_lateral_limit_m+1e-12 else
                'walk_turn_heading_limit_near_stg' if abs(data['axis_error_deg'])>self.motion.walk_turn_limit_deg+1e-9 else None)
        if reason:
            self.last_near_stg_guard=dict(data,reason=reason,pose=tuple(self.pose),stg=tuple(self.stg),
                axis=self.motion_direction,axis_origin=self.motion_origin,remaining_m=self.motion_remaining(),
                time_monotonic=now,source_stamp_ns=getattr(self,'pose_source_stamp_ns',None),
                error_reference='locked_walk_axis',near_stg_latched=self.near_stg_latched)
            self.walk_guard.event('near_stg_guard_triggered',now,**{k:v for k,v in self.last_near_stg_guard.items() if k!='time_monotonic'})
        return reason

    def _needs_alignment(self, now):
        if self.close_stg:
            return abs(math.degrees(self._stg_heading())) > self.motion.close_stg_release_deg+1e-9
        if self._near_stg(now):return False
        if self.motion.coarse_turn_profile:
            return abs(math.degrees(self.walk_guard.error(self.pose,self.stg)[1])) > self.motion.coarse_turn_release_deg+1e-9
        return self.walk_guard.needs_alignment(self.pose,self.stg,
            ignore_distance=self.motion.near_stg_no_realign)

    def _profile_fail(self, reason, now):
        self.walk_guard.event(reason,now,**self.motion_status())
        self.stop(reason)
        return (0.,0.)

    def _start_profile_turn(self, now):
        if self.profile_attempts >= self.motion.coarse_turn_attempts:
            return self._profile_fail('coarse_turn_align_limit',now)
        self.profile_attempts += 1
        self.motion_axis_pending = True
        self.profile_heading = math.atan2(self.stg[1]-self.pose[1],self.stg[0]-self.pose[0])
        self.profile_turn_sign = math.copysign(1.,wrap(self.profile_heading-self.pose[2]))
        if self.profile_clock_start is None:self.profile_clock_start=now
        self.profile_samples.pause_samples()
        self.walk_guard.event('coarse_turn_started',now,**self.motion_status())
        return (0.,0.)

    def _profile_budget(self, now):
        samples=self.profile_samples
        samples.observe_value(self.pose_time,self.pose[2],now,self.pose_timeout,
                              identity=getattr(self,'pose_source_stamp_ns',None))
        if samples.samples and samples.samples[-1][1] != self.pose[2]:
            samples.pause_samples()
            return False
        elapsed=samples.settle_elapsed(self.profile_clock_start,now,self.pose_timeout,self.pose_timeout)
        if elapsed >= self.motion.coarse_turn_timeout_s-1e-9:
            self._profile_fail('coarse_turn_timeout',now)
            return False
        return True

    def _profile_turn(self, now, settle_state):
        if self._near_stg(now):return self.wait(settle_state,now,self.turn_settle)
        error=wrap(self.profile_heading-self.pose[2])
        cfg=self.motion
        if abs(math.degrees(error)) <= cfg.coarse_turn_stop_deg+1e-9 or error*self.profile_turn_sign<=0:
            self.walk_guard.event('coarse_turn_stop',now,error_deg=math.degrees(error),**self.motion_status())
            return self.wait(settle_state,now,self.turn_settle)
        cap=(cfg.coarse_turn_near_wz if settle_state=='guard_settle' or
             abs(math.degrees(error)) <= cfg.coarse_turn_slow_deg else cfg.coarse_turn_max_wz)
        rate=min(max(cfg.coarse_turn_kp*abs(error),cfg.coarse_turn_min_wz),cap)
        return (0.,math.copysign(rate,error))

    def reset_recovery(self):
        self.recovery_count = 0
        self.planning_failures = 0
        self.failure_map_revision = None
        self.recovery_direction = None
        self.recovery_counts = None
        self.recovery_stop_map = None
        self.segment_walked = False
        self.segment_normal = False

    def feedback_stage(self):
        stage = self.state
        if stage.startswith('recovery_'):
            attempt = self.recovery_count + (stage == 'recovery_prepare')
            stage += ' (%d/%d)' % (attempt, self.recovery_limit)
        return stage + (': '+self.paused if self.paused else '')

    def planning_failed(self, reason, now, unreachable=False):
        """Count one failure per distinct valid task-map snapshot."""
        self.stg = None
        self.origin = self.direction = None
        if self.map_revision is not None and self.map_revision != self.failure_map_revision:
            self.planning_failures += 1
            self.failure_map_revision = self.map_revision
        self.reason = reason
        if self.recovery is not None and (unreachable or self.planning_failures >= self.recovery_failure_limit):
            info = self.recovery(self.pose)
            if info['near_count'] > 0:
                if self.recovery_count >= self.recovery_limit:
                    self.recovery_events.append(('recovery_exhausted', dict(attempts=self.recovery_count,
                        near_count=info['near_count'], sector_counts=info['sector_counts'], trigger=reason)))
                    self.stop('recovery_exhausted')
                    return (0., 0.)
                # Start on the next control cycle, after callbacks/freshness checks.
                self.recovery_trigger = reason
                self.state = 'recovery_prepare'
                self.reason = 'Preparing recovery (%d/%d)' % (self.recovery_count+1, self.recovery_limit)
                return (0., 0.)
        return self.wait('plan_wait', now, self.plan_retry_s)

    def finish_recovery_motion(self, now, reason):
        self.recovery_events.append(('recovery_motion_stopped', dict(attempt=self.recovery_count,
            direction=self.recovery_direction, reason=reason, pose=tuple(self.pose))))
        self.recovery_stop_map = self.map_revision
        self.reason = 'Recovery settling (%d/%d): %s' % (self.recovery_count, self.recovery_limit, reason)
        return self.wait('recovery_settle', now, self.walk_settle)

    def input_problem(self, now):
        if self.pose is None or now - self.pose_time >= self.pose_timeout:
            return 'Waiting for pose'
        if now - self.map_time >= self.map_timeout:
            return 'Waiting for map update'
        return ''

    def start(self, goal, now):
        if self.active:
            raise ValueError('Navigation is already running')
        problem = self.input_problem(now)
        if problem:
            raise ValueError(problem)
        self.goal = tuple(goal)
        self.active = True
        self.state = 'plan'
        self.reason = 'Navigation started'
        self.paused = ''
        self.stg = None
        self.origin = self.direction = None
        self.reset_recovery()
        self._reset_motion_segment()
        if self.walk_guard is not None:
            self.walk_guard.reset()

    def stop(self, reason='Stopped'):
        if self.walk_guard is not None:
            self.walk_guard.finish_alignment(self.walk_guard.last_now)
        if self.state.startswith('recovery_'):
            self.recovery_events.append(('recovery_cancelled', dict(attempt=self.recovery_count,
                direction=self.recovery_direction, reason=reason)))
        if self.recorder is not None:
            self.recorder.abort(reason)
        self.active = False
        self.state = 'idle'
        self.reason = reason
        self.paused = ''

    def goal_reached(self):
        return math.hypot(self.goal[0]-self.pose[0], self.goal[1]-self.pose[1]) <= self.goal_tol

    def remaining(self):
        if self.motion.near_stg_no_realign and self.motion_direction is not None:
            return self.motion_remaining()
        return sum((g-p)*u for g, p, u in zip(self.stg, self.pose, self.direction))

    def wait(self, state, now, seconds):
        self.state = state
        self.until = now + seconds
        return (0., 0.)

    def yaw_rate(self, window=None):
        """Measured yaw rate (rad/s) from recent poses; None when unknown."""
        window = self.turn_stop_window if window is None else window
        if len(self.yaw_samples) < 2:
            return None
        t1, y1 = self.yaw_samples[-1]
        for t0, y0 in reversed(self.yaw_samples):
            span = t1 - t0
            if span >= window:
                return wrap(y1-y0)/span if span > 1e-3 else None
        return None

    def turn_settled(self, now):
        """Fixed settle elapsed AND the body has effectively stopped turning."""
        if now < self.until:
            return False
        if self.walk_guard is not None:
            sample_gap = min(self.pose_timeout, self.walk_guard.config.stop_sample_gap_s)
            budget_gap = self.pose_timeout if self.motion.near_stg_no_realign or self.motion.coarse_turn_profile else sample_gap
            fresh_s = self.walk_guard.settle_elapsed(self.until, now, self.pose_timeout,
                                                     max_gap=budget_gap)
            if self.walk_guard.stopped_since(self.until-self.turn_settle, now,
                    self.turn_stop_window, self.turn_stop_yaw_rate, self.pose_timeout,
                    max_gap=sample_gap):
                return True
            if fresh_s >= self.turn_stop_extra-1e-9:
                self.walk_guard.event('walk_guard_stop_timeout', now, state=self.state,
                                      settle_fresh_s=fresh_s)
                self.stop('walk_guard_stop_timeout')
            return False
        rate = self.yaw_rate()
        if rate is None:
            return True                      # no measurement: keep original timing
        if abs(rate) <= self.turn_stop_yaw_rate:
            return True
        if now - self.until >= self.turn_stop_extra:
            if self.recorder is not None:
                self.recorder.anomaly('Turn settle bound reached at %.1f deg/s'
                                      % math.degrees(rate))
            return True
        return False

    def begin_walk(self, now):
        # Mode-local release, not a new heading gate on all walks.
        if self.close_stg and self._needs_alignment(now):
            return self._start_close_turn(now)
        if self.walk_guard is not None:
            self.walk_guard.finish_alignment(now)
        if self.goal_reached():
            self.segment_normal = False
            if self.recorder is not None:
                self.recorder.anomaly('Final goal radius triggered STG stop')
            return self.wait('walk_settle', now, self.walk_settle)
        self._near_stg(now)
        if (self.motion.near_stg_no_realign and not self.motion_axis_pending and self.motion_direction is not None and
                self.motion_remaining() <= self.epsilon):
            return self.wait('walk_settle', now, self.walk_settle)
        self.origin = self.pose[:2]
        delta = tuple(g-p for g, p in zip(self.stg, self.origin))
        distance = math.hypot(*delta)
        if distance <= self.epsilon:
            return self.wait('walk_settle', now, self.walk_settle)
        if self.walk_guard is not None and self._needs_alignment(now):
            return self.guard_align(now, 'turn_heading_recheck')
        self._aligned_motion_axis()
        if self.close_stg:self.close_step_origin = tuple(self.pose[:2])
        self.direction = tuple(d/distance for d in delta)
        self.state = 'walk'
        if self.walk_guard is not None:
            self.walk_guard.pause()
        return self.walk(now)

    def guard_align(self, now, reason):
        if self.close_stg:
            self.motion_axis_pending = True
            return self.wait('close_before_align', now, self.turn_settle)
        if self._near_stg(now):return self.begin_walk(now)
        guard = self.walk_guard
        guard.pause()
        self.segment_normal = False
        if guard.align_count >= guard.config.align_attempts:
            guard.event('walk_guard_align_limit', now, reason=reason)
            self.stop('walk_guard_align_limit')
            return (0., 0.)
        guard.align_count += 1
        self.motion_axis_pending = True
        guard.begin_alignment(now)
        guard.align_started = now
        guard.event('walk_guard_realign', now, reason=reason, attempt=guard.align_count,
                    pose=tuple(self.pose), stg=self.stg)
        if self.recorder is not None:
            self.recorder.anomaly('Walk guard realignment: '+reason)
        self.reason = 'Walk guard: stopping before STG realignment'
        # Stop first; do not reverse a moving body's angular velocity immediately.
        return self.wait('guard_before_align', now, self.turn_settle)

    def guard_tick(self, now):
        guard = self.walk_guard
        if self.state in ('guard_before_align', 'guard_settle'):
            if not self.turn_settled(now):
                return (0., 0.)
            if self.state == 'guard_settle':
                if not self._needs_alignment(now):
                    return self.begin_walk(now)
                return self.guard_align(now, 'post_align_heading_recheck')
            if (self.motion.near_stg_no_realign or self.motion.coarse_turn_profile) and not self._needs_alignment(now):
                return self.begin_walk(now)
            self.state = 'guard_align'
            guard.align_started = now
            self.reason = 'Walk guard: aligning to current STG'
            if self.motion.coarse_turn_profile:return self._start_profile_turn(now)
            return (0., 0.)
        if self.state == 'guard_align':
            if self._near_stg(now):return self.wait('guard_settle',now,self.turn_settle)
            if self.motion.coarse_turn_profile:return self._profile_turn(now,'guard_settle')
            if now-guard.align_started >= guard.config.align_timeout_s:
                guard.event('walk_guard_align_timeout', now)
                self.stop('walk_guard_align_timeout')
                return (0., 0.)
            distance, error = guard.error(self.pose, self.stg)
            if distance <= self.epsilon or abs(math.degrees(error)) <= guard.config.align_deg:
                return self.wait('guard_settle', now, self.turn_settle)
            rate = min(max(guard.config.align_kp*abs(error), guard.config.align_min_wz),
                       guard.config.align_max_wz)
            return (0., math.copysign(rate, error))
        if self.state == 'guard_replan_settle':
            if now >= self.until:
                self.state = 'plan'
            return (0., 0.)
        raise RuntimeError('Unknown walk guard state: '+self.state)

    def passage_clear(self, a, b):
        """Stop-side passage check: separate stop inflation when provided."""
        if self.stop_clear is None:
            return self.clear(a, b, 1.)
        return self.stop_clear(a, b)

    def walk(self, now):
        if self.motion.walk_turn:
            self.walk_turn_applied=False
            problem=self.input_problem(now)
            if problem:
                self.paused=problem
                return (0.,0.)
            near_problem=self._near_walk_guard(now)
            if near_problem:
                self.stop(near_problem)
                return (0.,0.)
        if self.goal_reached() or self.remaining() <= self.epsilon:
            if self.goal_reached():
                self.segment_normal = False
            if self.recorder is not None and self.goal_reached():
                self.recorder.anomaly('Final goal radius triggered STG stop')
            return self.wait('walk_settle', now, self.walk_settle)
        if (self.close_stg and self.close_step_origin is not None and
                math.dist(self.pose[:2], self.close_step_origin) >= self.motion.close_stg_step_m):
            if self.walk_guard is not None:self.walk_guard.pause()
            return self.wait('close_step_settle', now, self.walk_settle)
        if not self.passage_clear(self.pose[:2], self.stg):
            if self.walk_guard is not None:
                self.walk_guard.pause()
            self.segment_normal = False
            if self.recorder is not None:
                self.recorder.anomaly('Obstacle wait')
            return self.wait('obstacle', now, 2.)
        if self.walk_guard is not None:
            if self.motion.walk_turn and not self.close_stg and not self._near_stg(now):
                _,error=self.walk_guard.error(self.pose,self.stg)
                if abs(error) > math.radians(self.motion.walk_turn_limit_deg)+1e-12:
                    # Far from STG, keep the current point-bearing protection.
                    return self.guard_align(now,'walk_turn_heading_limit')
            reason = self.walk_guard.check_walk(self.pose, self.stg, self.remaining(), self.pose_time,
                allow_heading=not self._near_stg(now),ignore_distance=self.motion.near_stg_no_realign,
                heading_limit_deg=self.motion.walk_turn_limit_deg if self.motion.walk_turn and not self.close_stg else None)
            if reason == 'heading':
                return self.guard_align(now, 'persistent_stg_heading')
            if reason == 'progress':
                guard = self.walk_guard
                guard.replan_count += 1
                guard.event('walk_guard_no_progress', now, attempt=guard.replan_count,
                            **guard.diagnostics)
                if self.recorder is not None:
                    self.recorder.abort('Walk guard: no progress')
                guard.pause()
                self.segment_normal = False
                if guard.replan_count >= guard.config.progress_replans:
                    self.stop('walk_guard_no_progress_limit')
                    return (0., 0.)
                self.reason = 'Walk guard: no progress; settling before replanning'
                return self.wait('guard_replan_settle', now, self.walk_settle)
        self.segment_walked = True
        if self.motion.walk_turn and not self.close_stg and not self._near_stg(now):
            _,error=self.walk_guard.error(self.pose,self.stg)
            cap=min(self.motion.walk_turn_max_wz,getattr(self,'wz_max',1.))
            w=max(-cap,min(cap,self.motion.walk_turn_gain*error))
            if abs(w) < self.motion.walk_turn_min_wz:w=0.
            scale=(max(.4,min(1.,1.-abs(error)/math.radians(self.motion.walk_turn_limit_deg)))
                   if self.motion.walk_turn_slowdown else 1.)
            self.walk_turn_applied=True
            return self._walk_lateral_command(now, (self.speed*scale,w))
        return self._walk_lateral_command(now,
            (min(self.speed,self.motion.close_stg_speed) if self.close_stg else self.speed, 0.))

    def _walk_lateral_command(self, now, base):
        if not self.motion.walk_lateral:
            return base  # Exact legacy return shape and values with switch off.
        self.walk_lateral_diagnostics = dict(enabled=True, active=False)
        # Fine approach already has its own XY control. Last 30cm keeps its rule.
        if (self.state != 'walk' or self.close_stg or self._near_stg(now) or
                self.motion_remaining() is None or self.motion_remaining() <= .30):
            self.walk_lateral_feedback = WalkLateral()
            return base
        heading = math.atan2(self.motion_direction[1], self.motion_direction[0])
        if abs(wrap(heading-self.pose[2])) > math.radians(self.motion.walk_turn_limit_deg):
            self.walk_lateral_feedback = WalkLateral()
            return base
        try:
            command = self.walk_lateral_feedback.apply(now, self.pose,
                getattr(self,'pose_source_stamp_ns',None), self.motion_origin, self.motion_direction,
                velocity_xyz(base), self.motion, cap=min(.5, math.hypot(*velocity_xyz(base)[:2])))
        except (ValueError,TypeError,OverflowError):
            self.stop('walk_lateral_invalid_input')
            return (0.,0.,0.)
        self.walk_lateral_diagnostics.update(self.walk_lateral_feedback.status)
        if abs(self.walk_lateral_feedback.status['raw_m']) > self.motion.near_stg_lateral_limit_m:
            self.stop('walk_lateral_limit')
            return (0.,0.,0.)
        # Check the combined vx/vy/wz path on the existing planning-inflated map.
        # Original along-route stop checks above are also retained.
        if any(not self.clear(a,b,math.inf) for a,b in trajectory(self.pose,command,
                max(self.duration,self.motion.walk_lateral_preview_s))):
            self.walk_lateral_diagnostics.update(active=False, blocked=True)
            self.walk_lateral_feedback = WalkLateral()
            return self.wait('obstacle',now,2.)
        return command

    def observe_walk_turn_command(self, now, velocity):
        """Called by send AFTER publication; bounded 10Hz evidence plus state transitions."""
        if not self.motion.walk_turn:return
        xyz=velocity_xyz(velocity)
        geometry=self.walk_geometry()
        observation=self._walk_segment_observation
        if self.state=='walk' and self.pose is not None:
            if observation is None:
                observation=dict(entry_yaw_deg=math.degrees(self.pose[2]),last_yaw=self.pose[2],
                    yaw_change_deg=0.,excursion_logged=False,entry_pose=tuple(self.pose),stg=self.stg)
                self._walk_segment_observation=observation
                self.walk_guard.event('walk_segment_enter',now,pose=tuple(self.pose),stg=self.stg,
                    axis=self.motion_direction,source_stamp_ns=getattr(self,'pose_source_stamp_ns',None),**geometry)
            else:
                observation['yaw_change_deg']+=math.degrees(wrap(self.pose[2]-observation['last_yaw']))
                observation['last_yaw']=self.pose[2]
            if abs(observation['yaw_change_deg'])>self.motion.walk_turn_limit_deg and not observation['excursion_logged']:
                observation['excursion_logged']=True
                self.walk_guard.event('walk_segment_yaw_excursion',now,entry_yaw_deg=observation['entry_yaw_deg'],
                    yaw_change_deg=observation['yaw_change_deg'],pose=tuple(self.pose),stg=self.stg,
                    source_stamp_ns=getattr(self,'pose_source_stamp_ns',None),**geometry)
        elif observation is not None:
            exit_change=observation['yaw_change_deg']+(math.degrees(wrap(self.pose[2]-observation['last_yaw'])) if self.pose is not None else 0.)
            if abs(exit_change)>self.motion.walk_turn_limit_deg and not observation['excursion_logged']:
                self.walk_guard.event('walk_segment_yaw_excursion',now,entry_yaw_deg=observation['entry_yaw_deg'],
                    yaw_change_deg=exit_change,pose=self.pose,stg=self.stg,
                    source_stamp_ns=getattr(self,'pose_source_stamp_ns',None),**geometry)
            self.walk_guard.event('walk_segment_exit',now,entry_yaw_deg=observation['entry_yaw_deg'],
                exit_yaw_deg=math.degrees(self.pose[2]) if self.pose is not None else None,
                yaw_change_deg=exit_change,state=self.state,reason=self.reason,pose=self.pose,stg=self.stg,
                source_stamp_ns=getattr(self,'pose_source_stamp_ns',None),**geometry)
            self._walk_segment_observation=None
        previous=self.walk_turn_last_command
        self.walk_turn_last_command=xyz
        stopping=(previous is not None and any(previous) and not any(xyz))
        err=(self.walk_guard.error(self.pose,self.stg)[1]
             if self.pose is not None and self.stg is not None else None)
        self.walk_turn_last_err_deg=math.degrees(err) if err is not None else None
        self.walk_turn_last_wz=xyz[2]
        self.walk_turn_applied=bool(self.walk_turn_applied and self.state=='walk' and xyz[0]!=0. and not self.paused)
        if now-self.walk_turn_last_sample < .1-1e-9 and self.state==self.walk_turn_last_state and not stopping:return
        if len(self.walk_turn_events)==self.walk_turn_events.maxlen:self.walk_turn_dropped+=1
        self.walk_turn_events.append(dict(time_monotonic=now,pose=tuple(self.pose) if self.pose is not None else None,
            stg=tuple(self.stg) if self.stg is not None else None,err=err,v=xyz[0],w=xyz[2],vy=xyz[1],
            state=self.state,applied=self.walk_turn_applied,input_problem=self.paused,
            source_stamp_ns=getattr(self,'pose_source_stamp_ns',None),dropped=self.walk_turn_dropped,
            walk_lateral=dict(self.walk_lateral_diagnostics,active=bool(self.walk_lateral_diagnostics.get('active') and self.state in ('walk','fine_approach') and any(xyz[:2]))),
            error_reference='locked_walk_axis' if self.near_stg_latched else 'current_stg_ray',**geometry))
        self.walk_turn_last_sample,self.walk_turn_last_state=now,self.state

    def walk_turn_status(self):
        return dict(walk_turn_enabled=self.motion.walk_turn,last_err_deg=self.walk_turn_last_err_deg,
            last_wz=self.walk_turn_last_wz,walk_turn_active=self.walk_turn_applied,
            walk_turn_events_dropped=self.walk_turn_dropped,
            walk_lateral=dict(self.walk_lateral_diagnostics,active=bool(self.walk_lateral_diagnostics.get('active') and self.state in ('walk','fine_approach') and self.active and not self.paused)))

    def tick(self, now):
        if not self.active:
            return None
        if self.walk_guard is not None:
            self.walk_guard.last_now = now
        if self.walk_guard is not None and self.pose is not None:
            self.walk_guard.observe(self.pose_time, self.pose, now, self.pose_timeout,
                identity=(getattr(self,'pose_source_stamp_ns',None)
                    if self.motion.near_stg_no_realign or self.motion.coarse_turn_profile else None))
        if self.pose is not None:
            if not self.yaw_samples or self.pose[2] != self.yaw_samples[-1][1]:
                self.yaw_samples.append((now, self.pose[2]))
        self.paused = self.input_problem(now)
        if self.paused:
            self.profile_samples.pause_samples()
            self.close_samples.pause_samples()
            if self.walk_guard is not None:
                self.walk_guard.pause()
            self.segment_normal = False
            if self.recorder is not None:
                self.recorder.anomaly(self.paused)
            if self.state in ('recovery_forward', 'recovery_left', 'recovery_backward', 'recovery_right'):
                return self.finish_recovery_motion(now, self.paused)
            if self.state == 'recovery_prepare':
                self.reason = 'Recovery preparation interrupted: '+self.paused
                return self.wait('plan_wait', now, self.plan_retry_s)
            return (0., 0.)
        if self.close_stg and self.state in ('turn','turn_settle'):
            return self._close_turn_tick(now)
        if self.state == 'close_before_align':
            if not self.turn_settled(now):return (0.,0.)
            return self._start_close_turn(now)
        if self.state == 'close_step_settle':
            if now < self.until:return (0.,0.)
            return self.begin_walk(now)
        if self.motion.coarse_turn_profile:
            self._near_stg(now)
            if self.profile_clock_start is not None and self.state in ('turn','turn_settle','guard_before_align','guard_align','guard_settle') and not self.near_stg_latched:
                if not self._profile_budget(now):return (0.,0.)
            else:self.profile_samples.pause_samples()
        if self._near_stg(now):
            if self.state in ('turn','turn_out'):return self.wait('turn_settle',now,self.turn_settle)
            if self.state=='turn_out_settle':self.state='turn_settle'
        if self.walk_guard is not None and self.state.startswith('guard_'):
            return self.guard_tick(now)
        if self.state == 'recovery_prepare':
            info = self.recovery(self.pose)
            if info['near_count'] == 0:
                self.state = 'plan'
                self.reason = 'Near-field occupancy cleared; replanning'
                return (0., 0.)
            directions = ('forward', 'left', 'backward', 'right')
            self.recovery_counts = list(info['sector_counts'])
            index = min(range(4), key=lambda i: self.recovery_counts[i])
            self.recovery_direction = directions[index]
            v = self.recovery_speed
            self.recovery_velocity = ((v, 0., 0.), (0., v, 0.), (-v, 0., 0.), (0., -v, 0.))[index]
            self.recovery_count += 1
            failures = self.planning_failures
            self.planning_failures = 0
            self.failure_map_revision = None
            self.state = 'recovery_'+self.recovery_direction
            self.reason = 'Recovery %s (%d/%d)' % (self.recovery_direction, self.recovery_count, self.recovery_limit)
            self.until = now + self.recovery_duration
            self.recovery_events.append(('recovery_started', dict(attempt=self.recovery_count,
                direction=self.recovery_direction, sector_counts=self.recovery_counts,
                trigger=self.recovery_trigger, planning_failures=failures,
                near_count=info['near_count'], radius_m=self.recovery_radius,
                velocity=self.recovery_velocity, duration_s=self.recovery_duration, pose=tuple(self.pose))))
            return self.recovery_velocity
        if self.state in ('recovery_forward', 'recovery_left', 'recovery_backward', 'recovery_right'):
            if now >= self.until:
                return self.finish_recovery_motion(now, 'Timed motion complete')
            return self.recovery_velocity
        if self.state == 'recovery_settle':
            if now < self.until:
                return (0., 0.)
            if self.map_revision == self.recovery_stop_map:
                self.reason = 'Waiting for new task map after recovery (%d/%d)' % (self.recovery_count, self.recovery_limit)
                return (0., 0.)
            self.state = 'plan'
            self.reason = 'Recovery complete; replanning'
        if self.state == 'plan_wait':
            if now < self.until:
                return (0., 0.)
            self.state = 'plan'
        if self.state == 'plan':
            if self.goal_reached():
                self.stop('Arrived within 0.50 m')
                return (0., 0.)
            try:
                stg = self.plan(self.pose[:2], self.goal)
            except PlanningRetry as exc:
                return self.planning_failed(str(exc), now, isinstance(exc, GoalUnreachable))
            if stg is None:
                self.stop('No valid STG; navigation stopped')
                return (0., 0.)
            self.stg = tuple(stg)
            self._motion_segment()
            if self.walk_guard is not None:
                self.walk_guard.new_segment()
            self.segment_walked = False
            self.segment_normal = True
            if self.recorder is not None:
                self.recorder.begin(self.pose, self.stg)
            self.reason = 'Navigation running'
            if not self.clear(self.pose[:2], self.stg, math.inf):
                self.reason = 'STG segment is blocked'
                if self.recorder is not None:
                    self.recorder.abort('STG segment is blocked; replanning')
                return self.planning_failed(self.reason, now)
            self.planning_failures = 0
            self.failure_map_revision = None
            error = wrap(math.atan2(self.stg[1]-self.pose[1], self.stg[0]-self.pose[0])-self.pose[2])
            if (not self.near_stg_latched and
                    math.dist(self.pose[:2],self.stg) <= self.motion.close_stg_distance+1e-12 and
                    abs(math.degrees(error)) >= self.motion.close_stg_angle_deg-1e-9):
                self.close_stg = True
                return self._start_close_turn(now)
            if self._near_stg(now):
                self.state='walk_start'
                return (0.,0.)
            if self.motion.coarse_turn_profile:
                if self._near_stg(now) or abs(math.degrees(error)) <= self.motion.coarse_turn_release_deg+1e-9:
                    self.state='walk_start'
                    return (0.,0.)
                self.state='turn'
                return self._start_profile_turn(now)
            self.previous_error = self.turn_error = error
            self.turn_sign = 1 if error > self.left_tol else (-1 if error < self.right_tol else 0)
            if not self.turn_sign:
                if abs(error) <= self.min_turn_angle or not self.turn_out_enabled:
                    # No settling delay without a turn. Let callbacks and input
                    # freshness checks run after potentially slow planning.
                    self.state = 'walk_start'
                    return (0., 0.)
                self.turn_sign = 1 if error > 0. else -1
                self.previous_yaw = self.pose[2]
                self.turn_progress = 0.
                self.state = 'turn_out'
                return (0., 0.)
            self.state = 'turn'
            # Planning may take longer than one control cycle. Start moving on
            # the next cycle, after callbacks and freshness checks have run.
            return (0., 0.)
        if self.state == 'turn_out':
            # Measure the deliberate excursion, including feedback across +/-pi.
            # Unlike final alignment, this leg stops after 0.4 rad of measured
            # rotation; braking drift is handled by recomputing the return leg.
            self.turn_progress += self.turn_sign * wrap(self.pose[2]-self.previous_yaw)
            self.previous_yaw = self.pose[2]
            if self.turn_progress >= self.small_turn_angle:
                return self.wait('turn_out_settle', now, self.turn_settle)
            return (0., self.turn_sign*self.omega)
        if self.state == 'turn_out_settle':
            ready = self.turn_settled(now) if self.walk_guard is not None else now >= self.until
            if not ready:
                return (0., 0.)
            error = wrap(math.atan2(self.stg[1]-self.pose[1], self.stg[0]-self.pose[0])-self.pose[2])
            self.previous_error = self.turn_error = error
            self.turn_sign = 1 if error > 0. else -1
            # Use normal signed stop advances for the final alignment. Do not
            # recursively start another excursion if the latest error is small.
            self.state = 'turn'
            return (0., 0.)
        if self.state == 'turn':
            if self.motion.coarse_turn_profile:return self._profile_turn(now,'turn_settle')
            error = wrap(math.atan2(self.stg[1]-self.pose[1], self.stg[0]-self.pose[0])-self.pose[2])
            self.turn_error += wrap(error-self.previous_error)
            self.previous_error = error
            done = (self.turn_error <= self.left_tol if self.turn_sign > 0
                    else self.turn_error >= self.right_tol)
            if done:
                return self.wait('turn_settle', now, self.turn_settle)
            return (0., self.turn_sign*self.omega)
        if self.state == 'walk_start' or (self.state == 'turn_settle' and self.turn_settled(now)):
            if self.recorder is not None:
                self.recorder.turn_settled(self.pose)
            return self.begin_walk(now)
        if self.state == 'walk':
            return self.walk(now)
        if self.state == 'obstacle':
            self.segment_normal = False
            if self.goal_reached() or self.remaining() <= self.epsilon:
                if self.recorder is not None and self.goal_reached():
                    self.recorder.anomaly('Final goal radius triggered STG stop')
                return self.wait('walk_settle', now, self.walk_settle)
            if now < self.until:
                return (0., 0.)
            if self.passage_clear(self.pose[:2], self.stg):
                if self.walk_guard is not None:
                    return self.begin_walk(now)
                self.state = 'walk'
                self.segment_walked = True
                return (self.speed, 0.)
            if self.recorder is not None:
                self.recorder.abort('Obstacle persisted; replanning')
            self.state = 'plan'
            return (0., 0.)
        if self.state == 'walk_settle' and now >= self.until:
            if self.recorder is not None:
                self.recorder.walk_settled(self.pose)
            if self.segment_normal and self.segment_walked:
                if self.recovery_count:
                    self.recovery_events.append(('recovery_counter_reset', dict(previous_attempts=self.recovery_count)))
                self.recovery_count = 0
            if self.goal_reached():
                self.stop('Arrived within 0.50 m')
            else:
                self.state = 'plan'
        return (0., 0.)
