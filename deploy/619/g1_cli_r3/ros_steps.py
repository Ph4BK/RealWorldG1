"""Container-side preparation using current LiveBEV topics/services. No goal send."""
import hashlib
import json
import math
from pathlib import Path
import sys
import time
from pathlib import PurePosixPath

STARTUP_SOURCES = ('g1_motion_policy.py','g1_navigation_core.py','g1_walk_guard.py','g1_final_approach.py',
    'g1_navigation_options.py','g1_navigation_node.py','live_bev_node.py','g1_action_server.py',
    'posnav_fmm/planner.py','posnav_fmm/visibility.py','posnav_fmm/fmm_planner.py','g1_walk_lateral.py')
REQUIRED = {'repo:tools/'+name for name in STARTUP_SOURCES} | {
    'repo:tools/g1_observation_filter.py','repo:tools/live_bev_core.py','repo:tools/g1_control_pose.py',
    'repo:tools/run_live_bev.sh','repo:posnav/deploy/env.sh'} | {
    'map:'+name for name in ('map.pcd','metadata.yaml','runtime_live_bev.yaml','bev_occupancy.npz','no_go.npz','bev_config.json')}


def hash_mode(name):
    # PCD stays byte-exact even when ASCII. Never normalize binary NPZ.
    return 'lf' if PurePosixPath(name).suffix in ('.py','.sh','.yaml') else 'raw'


def validate_profile(cfg):
    keys = {'docker','fastlio_container','nav_container','repo','action_frame','stack',
        'map_dir','config_file','expected_files','inventory_names','launch_kind',
        'live_bev_extra_args','expected_near_ground','field_verification'}
    if set(cfg) != keys:
        raise ValueError('Exact selected-profile fields required')
    stock = cfg['stack'] == 'stock'
    if cfg['launch_kind'] != ('stock' if stock else 'compat'):
        raise ValueError('Launcher and source stack must agree')
    extra = cfg['live_bev_extra_args']
    allowed = {'--near-ground-filter','--ground-filter','--speckle-filter','--walk-lateral'}
    if stock:
        allowed.add('--no-near-ground-filter')
    if (not isinstance(extra,list) or any(not isinstance(s,str) or s not in allowed for s in extra)
            or len(set(extra)) != len(extra)
            or {'--near-ground-filter','--no-near-ground-filter'}.issubset(extra)):
        raise ValueError('live_bev_extra_args must be a nonconflicting array of supported observation flags')
    near = ('--near-ground-filter' in extra or (stock and '--no-near-ground-filter' not in extra))
    if type(cfg['expected_near_ground']) is not bool or cfg['expected_near_ground'] != near:
        raise ValueError('Filter expectation must match actual parent arguments')
    files = cfg['expected_files']
    needed = REQUIRED | ({'repo:tools/run_619_navigation.sh'} if stock else {'repo:tests/test_near_ground_filter.py'})
    if not isinstance(files,dict) or not needed.issubset(files):
        raise ValueError('Required expected_files cannot be removed')
    for key, record in files.items():
        area, relative = key.split(':',1)
        path = PurePosixPath(relative)
        if area not in ('repo','map') or path.is_absolute() or '..' in path.parts or any(c in key for c in '\\\r\n\0'):
            raise ValueError('Invalid asset manifest path')
        if (not isinstance(record,dict) or set(record) != {'sha256','mode'} or record['mode'] != hash_mode(relative)
                or not isinstance(record['sha256'],str) or len(record['sha256']) != 64
                or any(c not in '0123456789abcdef' for c in record['sha256'])):
            raise ValueError('Explicit reviewed SHA256 and correct raw/LF mode required: '+key)
    inventory = cfg['inventory_names']
    expected_inventory = {k[5:] for k in files if k.startswith('repo:tools/') and k.endswith('.py')}
    if not isinstance(inventory,list) or len(set(inventory)) != len(inventory) or set(inventory) != expected_inventory:
        raise ValueError('Full Python tools inventory and expected_files must agree')
    for key in ('repo','map_dir','config_file'):
        path = PurePosixPath(cfg[key])
        if not path.is_absolute() or '..' in path.parts or any(c in cfg[key] for c in '\n\r\0'):
            raise ValueError('Absolute container paths required')
    if cfg['config_file'] != str(PurePosixPath(cfg['map_dir'])/'runtime_live_bev.yaml'):
        raise ValueError('Config must belong to selected map directory')
    if not isinstance(cfg['field_verification'],str) or not cfg['field_verification'].startswith('pending'):
        raise ValueError('r3 release retains pending field evidence explicitly')


def file_sha(path, mode=None):
    path = Path(path)
    raw = path.read_bytes()
    mode = mode or hash_mode(path.name)
    if mode not in ('lf','raw'):
        raise ValueError('Unknown hash mode')
    if mode == 'lf':
        raw = raw.replace(b'\r\n', b'\n')
    return hashlib.sha256(raw).hexdigest()


def asset_audit(cfg):
    validate_profile(cfg)
    rows = []
    for name, record in cfg['expected_files'].items():
        area, relative = name.split(':', 1)
        path = Path(cfg['repo'] if area == 'repo' else cfg['map_dir'])/relative
        row = dict(name=name, path=str(path), mode=record['mode'], expected=record['sha256'])
        try:
            raw = path.read_bytes()
            row.update(sha256_raw=hashlib.sha256(raw).hexdigest(),
                       sha256_lf=hashlib.sha256(raw.replace(b'\r\n',b'\n')).hexdigest())
            row['matched'] = row['sha256_'+('lf' if record['mode']=='lf' else 'raw')] == record['sha256']
        except OSError as exc:
            row.update(matched=False,error=str(exc))
        rows.append(row)
    tools = Path(cfg['repo'])/'tools'
    inventory = []
    for path in sorted(tools.rglob('*.py')):
        if '__pycache__' in path.parts:
            continue
        raw = path.read_bytes()
        inventory.append(dict(path=path.relative_to(Path(cfg['repo'])).as_posix(),
            sha256_raw=hashlib.sha256(raw).hexdigest(),sha256_lf=hashlib.sha256(raw.replace(b'\r\n',b'\n')).hexdigest()))
    unexpected = sorted({row['path'] for row in inventory}-set(cfg['inventory_names']))
    return dict(stack=cfg['stack'], matched_reference=all(row['matched'] for row in rows) and not unexpected,
        field_verification=cfg['field_verification'], files=rows, full_tools_inventory=inventory,
        unexpected_python_files=unexpected, no_robot_action=True, automatic_trust_update=False)


def process_map_problem(cfg, proc_root=Path('/proc')):
    # Refuse reuse of a parent running a different map/config, including goalclear versus original.
    for path in proc_root.glob('[0-9]*/cmdline'):
        try:
            parts = path.read_bytes().decode().strip('\0').split('\0')
        except (OSError, UnicodeError):
            continue
        if not any(Path(p).name == 'live_bev_node.py' for p in parts[:3]):
            continue
        for flag, key in (('--map-dir','map_dir'),('--config','config_file')):
            values = [parts[i+1] for i,p in enumerate(parts[:-1]) if p == flag]
            values += [p.split('=',1)[1] for p in parts if p.startswith(flag+'=')]
            if values != [cfg[key]]:
                return 'Running LiveBEV uses an unverified/different '+flag+'; no automatic restart'
    return ''


def assets(cfg):
    import yaml
    audit = asset_audit(cfg)
    failures = [r['name'] for r in audit['files'] if not r['matched']]+audit['unexpected_python_files']
    if failures:
        raise ValueError('Source/map differs from selected reference: '+', '.join(failures)+'; use check --report NEW.json')
    problem = process_map_problem(cfg)
    if problem:
        raise ValueError(problem)
    config = yaml.safe_load(Path(cfg['config_file']).read_text())
    if file_sha(cfg['config_file']) != cfg['expected_files']['map:runtime_live_bev.yaml']['sha256']:
        raise ValueError('Selected runtime config differs from the verified map config')
    if config['action']['coordinate_frame'] != cfg['action_frame']:
        raise ValueError('Action frame mismatch')
    if config['action']['map_from_scene_xy_yaw'] != [0, 0, 0]:
        raise ValueError('This short manual entry requires the verified 619 identity transform')
    return config


def smoke_imports(cfg, launch):
    """Import actual modules and use their real main parsers; stop at parse, before side effects."""
    import argparse
    import importlib
    import shlex
    modules = {name:importlib.import_module(name) for name in
        ('g1_motion_policy','g1_navigation_options','g1_navigation_node','live_bev_node','g1_observation_filter')}
    for name, module in modules.items():
        if Path(module.__file__).resolve() != (Path(cfg['repo'])/'tools'/(name+'.py')).resolve():
            raise ValueError('Import resolved outside selected repo: '+name)
    args = launch[2:]
    if cfg['launch_kind'] == 'stock':
        tokens = shlex.split((Path(cfg['repo'])/'tools/run_619_navigation.sh').read_text().replace('\\\n',''),comments=True)
        args = tokens[tokens.index('--map-dir'):]
        if args[-1] != '$@':
            raise ValueError('Unrecognized pinned stock launcher')
        replacements = {'$MAP_DIR':cfg['map_dir'],'$CONFIG':cfg['config_file'],'$MODE':'dynamic'}
        args = [replacements.get(s,s) for s in args[:-1]]+cfg['live_bev_extra_args']
        if any('$' in s for s in args):
            raise ValueError('Unexpanded launcher argument')
    class Parsed(Exception):
        pass
    original = argparse.ArgumentParser.parse_args
    def capture(parser, *a, **kw):
        result = original(parser,*a,**kw)
        raise Parsed(result)
    def parse_main(module, argv):
        old_argv = sys.argv
        argparse.ArgumentParser.parse_args = capture
        sys.argv = [module.__file__]+argv
        try:
            module.main()
        except Parsed as exc:
            return exc.args[0]
        finally:
            sys.argv = old_argv
            argparse.ArgumentParser.parse_args = original
        raise ValueError('Expected parser entry not reached')
    parent = parse_main(modules['live_bev_node'],args)
    child_command = modules['live_bev_node'].navigation_command(Path(cfg['repo']),parent)
    child = parse_main(modules['g1_navigation_node'],child_command[2:])
    options = modules['g1_navigation_options']
    if options.options_from_args(parent) != options.options_from_args(child):
        raise ValueError('Parent/child navigation options differ')
    for name in ('allow_goal_in_inflation','fmm_stop_inflation_cells'):
        if getattr(parent,name) != getattr(child,name):
            raise ValueError('Parent/child band flag differs: '+name)
    observed = modules['g1_observation_filter'].observation_options(parent)
    if bool(observed and observed.near_ground) != cfg['expected_near_ground']:
        raise ValueError('Parent near-ground parser differs from selected profile')
    return dict(imports_and_actual_main_parsers=True, parent_args=args, child_args=child_command[2:],
        near_ground=cfg['expected_near_ground'], ros_initialized=False, nodes_started=0, motion_sent=0)


def backend_problem(bev, nav, cfg=None):
    for value in (bev, nav):
        if value.get('obstacle_mode') != 'dynamic' or value.get('dynamic_obstacles_used') is not True:
            return 'Backend is not using dynamic obstacles'
        options = value.get('navigation_options', {})
        if any(options.get(key) is not True for key in ('walk_guard', 'near_stg_no_realign', 'coarse_turn_profile')):
            return 'Backend motion options differ from selected launch recipe'
        if options.get('stg_clearance_m') != .40:
            return 'Backend STG clearance differs from .40m candidate'
    if cfg is not None:
        expected_lateral = '--walk-lateral' in cfg['live_bev_extra_args']
        if any(v.get('navigation_options',{}).get('walk_lateral') is not expected_lateral for v in (bev,nav)):
            return 'Walk-lateral option differs from selected launch switch'
    expected = True if cfg is None else cfg['expected_near_ground']
    if bev.get('observation_filters', {}).get('near_ground') is not expected:
        return 'Near-ground option differs from selected stack/extra arguments'
    return ''


def running_source_problem(cfg, bev, nav):
    for status in (bev, nav):
        recorded = status.get('runtime_parameters', {}).get('startup_source_sha256_lf', {})
        for name in STARTUP_SOURCES:
            if recorded.get(name) != cfg['expected_files']['repo:tools/'+name]['sha256']:
                return 'Running backend differs from selected candidate: '+name
    return ''


def readiness(bev, nav, control, grid_stamp, cfg=None):
    problem = backend_problem(bev, nav, cfg)
    if problem:
        return problem
    if nav.get('active') is not False:
        return 'Navigation active or status incomplete'
    if not bev.get('running'):
        return 'Localization not running'
    if not control.get('valid'):
        return control.get('reason') or 'Control pose not valid'
    if control.get('session_id') != bev.get('control_session_id'):
        return 'Localization session mismatch'
    if grid_stamp < control.get('required_map_stamp_ns', 1):
        return 'Waiting for selected dynamic map'
    if bev.get('frames', 0) < bev.get('window_frames', 10):
        return 'Waiting for rolling-map warmup'
    if nav.get('start_free') is not True:
        return 'Current start cell is blocked or unverified'
    return ''


class Steps:
    def __init__(self, cfg, runtime):
        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from nav_msgs.msg import Odometry, OccupancyGrid
        from sensor_msgs.msg import PointCloud2, Imu
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        from g1_control_pose import LatestControlPose, odometry_matrix
        from g1_navigation_core import Navigation
        self.ros, self.cfg, self.runtime = rclpy, cfg, runtime
        self.node = rclpy.create_node('g1_619_manual_preparation')
        self.data, self.received, self.grid_stamp = {}, {}, 0
        self.control = LatestControlPose(Navigation.pose_timeout, runtime['registration_timeout_s'])
        self.pose_type, self.trigger_type = PoseWithCovarianceStamped, Trigger
        sensor = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        def remember(key, value):
            self.data[key] = value
            self.received[key] = time.monotonic()

        def odom(message):
            remember('odom', message)
            stamp = message.header.stamp.sec+message.header.stamp.nanosec/1e9
            self.control.set_odometry(stamp, odometry_matrix(message, runtime['odom_frame']), time.monotonic())

        def reference(message):
            self.control.set_reference(json.loads(message.data), time.monotonic())

        def grid(message):
            if message.header.frame_id != 'map':
                raise ValueError('Unexpected map frame')
            self.grid_stamp = message.header.stamp.sec*1000000000+message.header.stamp.nanosec
            remember('map', message)

        for key, topic, message in [('raw_cloud', '/utlidar/cloud_livox_mid360', PointCloud2),
                                    ('raw_imu', runtime['imu_topic'], Imu),
                                    ('cloud', runtime['cloud_topic'], PointCloud2)]:
            self.node.create_subscription(message, topic, lambda msg, key=key: remember(key, msg), sensor)
        self.node.create_subscription(Odometry, runtime['odom_topic'], odom, sensor)
        self.node.create_subscription(String, '/g1/live_bev/control_reference', reference, retained)
        self.node.create_subscription(OccupancyGrid, '/g1/bev/task', grid, retained)
        for key, topic in [('bev', '/g1/live_bev/status'), ('nav', '/g1/navigation/status')]:
            self.node.create_subscription(String, topic, lambda msg, key=key: remember(key, json.loads(msg.data)), retained)
        self.initial = self.node.create_publisher(PoseWithCovarianceStamped, '/g1/live_bev/initialpose_2d', 10)

    def wait(self, predicate, seconds):
        deadline = time.monotonic()+seconds
        last = 'Waiting for ROS topics'
        while time.monotonic() < deadline:
            self.ros.spin_once(self.node, timeout_sec=.05)
            last = predicate()
            if not last:
                return
        raise RuntimeError('Timed out: '+str(last))

    def sensors(self, raw=False):
        keys = {'raw_cloud': '/utlidar/cloud_livox_mid360', 'raw_imu': self.runtime['imu_topic']}
        if not raw:
            keys.update(odom=self.runtime['odom_topic'], cloud=self.runtime['cloud_topic'])
        for key, topic in keys.items():
            if self.node.count_publishers(topic) != 1:
                return 'Expected exactly one publisher on '+topic
            if time.monotonic()-self.received.get(key, -math.inf) >= self.runtime['sensor_timeout_s']:
                return 'Waiting for fresh '+topic
        return ''

    def backend(self):
        if 'bev' not in self.data or 'nav' not in self.data:
            return 'Waiting for backend statuses'
        for key, topic in [('bev', '/g1/live_bev/status'), ('nav', '/g1/navigation/status')]:
            if self.node.count_publishers(topic) != 1:
                return 'Expected exactly one status publisher on '+topic
        if self.node.count_publishers('/g1/bev/task') != 1:
            return 'Expected exactly one selected dynamic map publisher'
        for key in ('bev','nav'):
            if time.monotonic()-self.received.get(key,-math.inf) >= 1.5:
                return 'Backend status is stale: '+key
        return (backend_problem(self.data['bev'], self.data['nav'], self.cfg) or
                running_source_problem(self.cfg, self.data['bev'], self.data['nav']))

    def ready(self):
        problem = self.sensors() or self.backend()
        if problem:
            return problem
        if time.monotonic()-self.received.get('bev', -math.inf) >= 1.5:
            return 'LiveBEV status is stale'
        age_ns = self.node.get_clock().now().nanoseconds-self.grid_stamp
        if not 0 <= age_ns < 1000000000:  # Existing Navigation.map_timeout=1s.
            return 'Dynamic map source stamp is stale or in the future'
        return readiness(self.data['bev'], self.data['nav'], self.control.snapshot(time.monotonic()), self.grid_stamp, self.cfg)

    def service(self, name):
        client = self.node.create_client(self.trigger_type, name)
        try:
            if not client.wait_for_service(timeout_sec=5):
                raise RuntimeError('Service unavailable: '+name)
            future = client.call_async(self.trigger_type.Request())
            self.ros.spin_until_future_complete(self.node, future, timeout_sec=8)
            if not future.done():
                raise RuntimeError('Service response unknown; do not retry automatically: '+name)
            response = future.result()
            if not response.success:
                raise RuntimeError(response.message)
            return response.message
        finally:
            self.node.destroy_client(client)

    def localize(self, x, y, yaw):
        self.wait(lambda: self.sensors() or self.backend(), 12)
        if self.data['nav'].get('active') is not False or self.data['bev'].get('running') is not False:
            raise ValueError('Navigation/localization already active; no automatic stop/reinitialize')
        self.wait(lambda: '' if self.initial.get_subscription_count() == 1 else 'Waiting for initial-pose subscriber', 5)
        message = self.pose_type()
        message.header.frame_id = 'map'
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.pose.pose.position.x, message.pose.pose.position.y = x, y
        message.pose.pose.orientation.z, message.pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        before = time.monotonic()
        self.initial.publish(message)  # Exactly one seed; no replay/retry.

        def arrow_selected():
            bev = self.data['bev']
            pose = bev.get('pose') or {}
            if self.received.get('bev', 0) <= before:
                return 'Waiting for seed callback'
            matches = all(abs(pose.get(key, math.inf)-value) < 1e-6 for key, value in
                          (('x', x), ('y', y), ('yaw_deg', math.degrees(yaw))))
            return '' if matches and 'Arrow selected' in bev.get('message', '') else bev.get('message', 'Seed not accepted')
        self.wait(arrow_selected, 6)
        print(self.service('/g1/live_bev/start'), flush=True)
        self.wait(self.ready, 55)

    def summary(self):
        pose = self.control.snapshot(time.monotonic())
        transform = pose.pop('transform', None)
        if transform is not None:
            pose['xy_yaw_rad'] = [float(transform[0, 3]), float(transform[1, 3]),
                                  math.atan2(transform[1, 0], transform[0, 0])]
        return dict(control_pose=pose, readiness_problem=self.ready(),
                    obstacle_mode=self.data.get('bev', {}).get('obstacle_mode'),
                    active=self.data.get('nav', {}).get('active'),
                    message=self.data.get('bev', {}).get('message'),
                    physical_stop_confirmed=None, action_frame=self.cfg['action_frame'])


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    role, cfg = argv[0], json.loads(argv[1])
    if role == 'audit':
        print(json.dumps(asset_audit(cfg), ensure_ascii=False))
        return
    if role == 'stop':
        # Stop must not depend on a matching candidate/map fingerprint or ready pose.
        import rclpy
        from std_srvs.srv import Trigger
        rclpy.init()
        node = rclpy.create_node('g1_619_manual_stop_request')
        client = node.create_client(Trigger, '/g1/navigation/stop')
        try:
            if not client.wait_for_service(timeout_sec=5):
                raise RuntimeError('Navigation stop service unavailable')
            future = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=8)
            if not future.done() or not future.result().success:
                raise RuntimeError('Stop outcome not confirmed; inspect navigation')
            print('Stop requested; physical settling is not independently confirmed.')
        finally:
            node.destroy_node()
            rclpy.shutdown()
        return
    runtime = assets(cfg)
    if role == 'smoke':
        print(json.dumps(smoke_imports(cfg,json.loads(argv[2]))))
        return
    if role == 'assets':
        print(json.dumps(dict(assets_verified=True, action_frame=cfg['action_frame'])))
        return
    import rclpy
    rclpy.init()
    steps = None
    try:
        steps = Steps(cfg, runtime)
        if role in ('raw', 'sensors'):
            steps.wait(lambda: steps.sensors(raw=role == 'raw'), 15)
            print(json.dumps(dict(sensor_inputs_verified=True, role=role)))
        elif role == 'backend':
            steps.wait(steps.backend, 15)
            if steps.data['nav'].get('active') is not False:
                raise ValueError('Navigation is already active; leaving it unchanged')
            print(json.dumps(dict(backend_running=True, auto_localize=False, auto_goal=False)))
        elif role == 'localize':
            x, y, yaw = map(float, argv[2:])
            if not all(math.isfinite(v) for v in (x, y, yaw)) or abs(yaw) > math.pi:
                raise ValueError('Finite planar seed required')
            steps.localize(x, y, yaw)
            print(json.dumps(steps.summary(), allow_nan=False))
        elif role in ('status', 'ready'):
            steps.wait(steps.ready if role == 'ready' else steps.backend, 12)
            print(json.dumps(steps.summary(), allow_nan=False))
        else:
            raise ValueError('Unknown preparation step')
    finally:
        if steps:
            steps.node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
