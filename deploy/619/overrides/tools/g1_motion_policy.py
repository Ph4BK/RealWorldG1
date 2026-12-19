"""Round-one motion candidates and runtime identity; no ROS or motion IO."""
from dataclasses import dataclass, asdict
import hashlib
import json
import math
from pathlib import Path

# Shared configuration/attribute names, not new clearance values or permissions.
PLANNING_INFLATION_KEY = 'fmm_inflation_cells'
STOP_INFLATION_KEY = 'fmm_stop_inflation_cells'
GOAL_EXEMPTION_ATTR = 'allow_goal_in_inflation'
GOAL_CARVE_RADIUS_CELLS = 3  # Existing field policy; changing it needs separate review.


@dataclass(frozen=True)
class MotionPolicy:
    near_stg_no_realign: bool = False
    near_stg_distance: float = .30       # User requirement: signed projection, not an arrival radius.
    near_stg_lateral_limit_m: float = .30 # User-selected candidate; uncalibrated, coarse walk-turn only.
    coarse_turn_profile: bool = False
    coarse_turn_kp: float = 1.5          # Existing fine/guard gain, reused; not G1 calibration.
    coarse_turn_max_wz: float = .5      # 11-25 observed coarse platform; unpaired field evidence.
    coarse_turn_near_wz: float = .3     # 11-25 observed guard platform, not a precision guarantee.
    coarse_turn_min_wz: float = .15     # Existing minimum; not a measured walking/turning dead zone.
    coarse_turn_slow_deg: float = 20.   # Proposed transition, not field calibrated.
    coarse_turn_stop_deg: float = 3.    # Proposed first-round stop threshold.
    coarse_turn_release_deg: float = 5. # Proposed post-settle threshold, same angular reference.
    coarse_turn_timeout_s: float = 12.  # Shared effective-input budget per STG, including settling.
    coarse_turn_attempts: int = 3       # Initial turn + corrections, proposed bounded candidate.
    # 2026-12-11 task values, uncalibrated. Only coarse walking uses these.
    walk_turn: bool = False
    walk_turn_gain: float = .8
    walk_turn_max_wz: float = .35
    walk_turn_min_wz: float = .05       # Deadzone: below this becomes zero, never a minimum floor.
    walk_turn_limit_deg: float = 25.
    walk_turn_slowdown: bool = True
    walk_lateral: bool = False           # Opt-in; normal coarse walk only.
    walk_lateral_gain: float = 1.         # 12-11 strong-trial candidate, 1/s.
    walk_lateral_max_vy: float = .15      # m/s line normal, not a constant bias.
    walk_lateral_deadband_m: float = .02
    walk_lateral_slew: float = .30        # m/s^2; stops bypass this limiter.
    walk_lateral_filter_s: float = .15
    walk_lateral_preview_s: float = .50   # Uncalibrated extra grid-path preview.
    fine_lateral_timeout_s: float = 10.   # New uncalibrated bounded lateral-only budget.
    fine_lateral_recovery_speed: float = .20 # Pure .20 moved once; closed-loop fine recovery untested.
    # 12-11 short-target task values; uncalibrated, not G1 performance claims.
    close_stg_distance: float = .8
    close_stg_angle_deg: float = 90.
    close_stg_release_deg: float = 20.
    close_stg_attempts: int = 2
    close_stg_speed: float = .15
    close_stg_step_m: float = .10
    stop_lookahead_m: float = 2.0       # Existing field forward-path distance.
    stop_rollout_max_age_s: float = 10. # Uncalibrated candidate; live map freshness unchanged.

    def __post_init__(self):
        for name,value in asdict(self).items():
            if name in ('near_stg_no_realign','coarse_turn_profile','walk_turn','walk_turn_slowdown','walk_lateral'):
                if not isinstance(value,bool):raise ValueError('Expected boolean: '+name)
            elif name in ('walk_turn_gain','walk_turn_min_wz'):
                if isinstance(value,bool) or not math.isfinite(value) or value<0:
                    raise ValueError('Invalid walk-turn parameter: '+name)
            elif isinstance(value,bool) or not math.isfinite(value) or value<=0:
                raise ValueError('Invalid motion policy parameter: '+name)
        if not 0 < self.coarse_turn_min_wz <= self.coarse_turn_near_wz <= self.coarse_turn_max_wz <= 1.:
            raise ValueError('Invalid coarse turn rate bounds')
        if not 0 < self.coarse_turn_stop_deg < self.coarse_turn_release_deg < self.coarse_turn_slow_deg < 180.:
            raise ValueError('Invalid coarse turn angular bounds')
        if (not isinstance(self.coarse_turn_attempts,int) or not 1<=self.coarse_turn_attempts<=8 or
                not .15 < self.near_stg_distance <= 1.):
            raise ValueError('Invalid coarse turn attempts or near-STG projection')
        # Current PosNav.wz_max is 1 rad/s (there is no MotionConfig in this stack).
        # Navigation.configure_motion also checks the actual controller cap at runtime.
        if not (0 <= self.walk_turn_gain <= 3 and 0 <= self.walk_turn_min_wz <= self.walk_turn_max_wz <= 1.
                and 0 < self.walk_turn_limit_deg < 90.):
            raise ValueError('Invalid walk-turn gain, deadzone, yaw-rate cap or forward-heading limit')
        if (not 0 < self.close_stg_release_deg < self.close_stg_angle_deg < 180 or
                not isinstance(self.close_stg_attempts, int) or not 1 <= self.close_stg_attempts <= 8 or
                not 0 < self.close_stg_step_m <= self.close_stg_distance <= 2 or
                not 0 < self.close_stg_speed <= .5):
            raise ValueError('Invalid close-STG bounds')
        if not 0 < self.stop_lookahead_m <= 10 or not 0 < self.stop_rollout_max_age_s <= 120:
            raise ValueError('Invalid stop-path distance or rollout age')
        if self.near_stg_lateral_limit_m > 1.:
            raise ValueError('Near-STG lateral limit must be at most one metre')
        if not (0 < self.walk_lateral_gain <= 1. and 0 < self.walk_lateral_max_vy <= .15
                and 0 < self.walk_lateral_deadband_m <= .05 and 0 < self.walk_lateral_slew <= .30
                and .05 <= self.walk_lateral_filter_s <= .5 and .1 <= self.walk_lateral_preview_s <= 1.):
            raise ValueError('Invalid walk-lateral candidate bounds')
        if self.fine_lateral_timeout_s > 30.:
            raise ValueError('Fine lateral recovery budget exceeds 30 seconds')
        if self.fine_lateral_recovery_speed > .20:
            raise ValueError('Fine lateral recovery speed exceeds .20 m/s')


def effective_planning_config(config, options):
    result=dict(config)
    for name in ('fmm_inflation_cells','fmm_step_cells'):
        if options.get(name) is not None:result[name]=options[name]
    for name in ('fmm_inflation_cells','fmm_step_cells','fmm_min_step_cells','fmm_max_stgs'):
        value=result[name]
        minimum=0 if name=='fmm_inflation_cells' else 1
        if isinstance(value,bool) or not isinstance(value,int) or not minimum<=value<=1000:
            raise ValueError('Invalid planning configuration: '+name)
    if result['fmm_min_step_cells']>result['fmm_step_cells']:
        raise ValueError('FMM step is below its minimum search radius')
    return result


def source_identity(directory):
    """Capture startup disk-source hashes once, never in the control loop."""
    names=('g1_motion_policy.py','g1_navigation_core.py','g1_walk_guard.py','g1_final_approach.py',
           'g1_navigation_options.py','g1_navigation_node.py','live_bev_node.py','g1_action_server.py',
           'posnav_fmm/planner.py','posnav_fmm/visibility.py','posnav_fmm/fmm_planner.py')
    names += ('g1_walk_lateral.py',)
    return {name:hashlib.sha256((Path(directory)/name).read_bytes().replace(b'\r\n',b'\n')).hexdigest()
            for name in names}


def grid_identity(occupied, origin, resolution):
    if occupied is None:return None
    metadata=dict(shape=list(occupied.shape),origin_xy_m=list(map(float,origin)),resolution_m=float(resolution))
    data=json.dumps(metadata,sort_keys=True,separators=(',',':')).encode()+occupied.astype('uint8').tobytes()
    return dict(metadata,sha256=hashlib.sha256(data).hexdigest())


def runtime_parameters(control, config, options, sources):
    values={key:getattr(control,key) for key in ('speed','omega','epsilon','turn_out_enabled',
        'turn_settle','turn_stop_window','turn_stop_yaw_rate','turn_stop_extra','walk_settle')}
    values.update(coarse_turn_mode='profile' if control.motion.coarse_turn_profile else 'legacy',
        effective_coarse_turn_max_wz=control.motion.coarse_turn_max_wz if control.motion.coarse_turn_profile else control.omega,
        effective_guard_realign_max_wz=(control.motion.coarse_turn_near_wz if control.motion.coarse_turn_profile else
            control.walk_guard.config.align_max_wz if control.walk_guard else None),
        small_angle_excursion_effective=control.turn_out_enabled and not control.motion.coarse_turn_profile)
    return dict(schema=1,role='navigation',
        control=values,
        motion_policy=asdict(control.motion),
        walk_guard=asdict(control.walk_guard.config) if control.walk_guard else None,
        fine=asdict(control.fine),
        planning={key:config[key] for key in ('fmm_inflation_cells','fmm_step_cells','fmm_max_stgs','fmm_min_step_cells')},
        clearance={key:options[key] for key in ('clearance_weight','clearance_safe_distance','clip_stg_goal','stg_clearance_m')},
        stop_check_inflation_m=config['fmm_inflation_cells']*.05,
        startup_source_sha256_lf=sources)
