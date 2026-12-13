"""Three manual G1 steps on PC2: up, localize, goal. No AI or automatic goal.

New local candidate, not installed. Existing reviewed scripts remain unchanged.
"""
import argparse
from datetime import datetime
import json
import math
from pathlib import Path, PurePosixPath
import shlex
import subprocess
import sys
import time
import uuid
from ros_steps import validate_profile

HERE = Path(__file__).resolve().parent
ENV = '''set -eo pipefail
R="$1"; shift
source /opt/ros/humble/setup.bash
source "$R/posnav/deploy/env.sh"
source "$R/.cache/fastlio_ws/install/setup.bash"
source "$R/.cache/nav_interfaces_ws/install/setup.bash"
export PYTHONPATH="$R/tools:${PYTHONPATH:-}"
export PYTHONDONTWRITEBYTECODE=1
exec /usr/bin/python3 - "$@"
'''
GOAL_ENV = ENV.replace('exec /usr/bin/python3 - "$@"', 'exec /usr/bin/python3 -c "$@"')
GOAL_SUPERVISOR = '''import json, os, signal, sys, threading, time
source=json.loads(sys.stdin.readline())["source"]
last=[time.monotonic()]
done=threading.Event()
def incoming():
    for line in sys.stdin:
        if line.strip() == "alive": last[0]=time.monotonic()
    last[0]=float("-inf")
def monitor():
    while not done.wait(.1):
        if time.monotonic()-last[0]>5:
            os.kill(os.getpid(),signal.SIGINT)
            return
threading.Thread(target=incoming,daemon=True).start()
threading.Thread(target=monitor,daemon=True).start()
try: exec(compile(source,"reviewed_call_nav.py","exec"),{"__name__":"__main__"})
finally: done.set()
'''


STACKS = ('stock', 'near_ground', 'near_ground_goalclear')
COMPAT_ARGS = shlex.split('''--walk-guard --clearance-weight 1 --clearance-safe-distance 1.0
--clip-stg-goal --guard-reenter-deg 30 --guard-align-deg 5 --guard-align-max-wz 0.5
--guard-far-m 0.50 --guard-align-attempts 20 --fine-lateral-max 0.14
--near-stg-no-realign --near-stg-distance 0.30 --coarse-turn-profile
--coarse-turn-max-wz 0.5 --coarse-turn-release-deg 10 --stg-clearance-m 0.40
--fmm-step-cells 20 --fmm-inflation-cells 7 --fmm-stop-inflation-cells 2
--allow-goal-in-inflation --fine-stop-layered --fine-goal-behind --fine-pre-fallback
--fine-entry-align --fine-lateral-guard --walk-turn --walk-turn-max-wz 0.2 --record-experiment''')


def load_config(path, stack=None):
    value = json.loads(Path(path).read_text(encoding='utf-8-sig'))
    expected = {'schema', 'docker', 'fastlio_container', 'nav_container', 'repo',
                'action_frame', 'default_stack', 'profiles'}
    if not isinstance(value, dict) or set(value) != expected:
        raise ValueError('Exact configuration fields required')
    if value['schema'] != 3 or set(value['profiles']) != set(STACKS):
        raise ValueError('Schema 3 and all three reviewed stack profiles required')
    selected = stack or value['default_stack']
    if selected not in STACKS or value['default_stack'] not in STACKS:
        raise ValueError('Unknown stack')
    common = {key: value[key] for key in ('docker','fastlio_container','nav_container','repo','action_frame')}
    resolved = {}
    for name in STACKS:
        profile = dict(common, stack=name, **value['profiles'][name])
        extra = profile.get('live_bev_extra_args', [])
        profile['expected_near_ground'] = ('--near-ground-filter' in extra or
            (name == 'stock' and '--no-near-ground-filter' not in extra)) if isinstance(extra,list) else None
        validate_profile(profile)
        resolved[name] = profile
    value = resolved[selected]
    if value['docker'] not in (['docker'], ['sudo', '-n', 'docker']):
        raise ValueError('Use docker or sudo -n docker; no embedded credentials')
    for key in ('repo', 'map_dir', 'config_file'):
        path = PurePosixPath(value[key])
        if not path.is_absolute() or '..' in path.parts or any(c in value[key] for c in '\n\r\0'):
            raise ValueError('Explicit absolute container paths required')
    for key in ('fastlio_container', 'nav_container'):
        if not value[key] or any(c not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_.-' for c in value[key]):
            raise ValueError('Invalid container name')
    if not isinstance(value['action_frame'], str) or not value['action_frame']:
        raise ValueError('Explicit registered Action frame required')
    if not isinstance(value['expected_files'], dict) or not value['expected_files']:
        raise ValueError('Expected source/map fingerprints required')
    return value


def mount_mapping(mounts, target):
    """Use Docker's longest destination prefix; never infer a bind from its name."""
    path = PurePosixPath(target)
    candidates = []
    for mount in mounts:
        dest = PurePosixPath(mount['Destination'])
        try:
            relative = path.relative_to(dest)
        except ValueError:
            continue
        candidates.append((len(dest.parts), dict(container_path=target,
            destination=str(dest), host_path=str(PurePosixPath(mount['Source'])/relative),
            type=mount.get('Type'), writable=mount.get('RW'))))
    if not candidates:
        raise ValueError('No inspected Docker mount covers '+target)
    return max(candidates, key=lambda row: row[0])[1]


def launch_args(cfg):
    if cfg['launch_kind'] == 'stock':
        return ['bash', cfg['repo']+'/tools/run_619_navigation.sh']+cfg['live_bev_extra_args']
    return ['bash', cfg['repo']+'/tools/run_live_bev.sh', '--map-dir', cfg['map_dir'],
            '--config', cfg['config_file'], '--obstacle-mode', 'dynamic', '--headless']+COMPAT_ARGS+cfg['live_bev_extra_args']


def number(value):
    result = float(value)
    if not math.isfinite(result):
        raise argparse.ArgumentTypeError('Finite number required')
    return result


def yaw_radians(degrees):
    if not math.isfinite(degrees) or abs(degrees) > 180:
        raise ValueError('yaw_deg must be in [-180, 180]')
    return math.radians(degrees)


class Workflow:
    def __init__(self, config, *, preview=False, runner=subprocess.run):
        self.cfg, self.preview, self.runner = config, preview, runner

    def docker(self, *args, input=None, timeout=15):
        command = self.cfg['docker']+list(args)
        if self.preview:
            display = [('<selected-profile-json: '+self.cfg['stack']+', '+str(len(self.cfg['expected_files']))+' fingerprints>')
                       if arg.startswith('{"docker":') else arg for arg in command]
            print(json.dumps(dict(preview_only=True, command=shlex.join(display),
                                  stdin_script='provided' if input else None), ensure_ascii=False))
            return ''
        result = self.runner(command, input=input, text=True, capture_output=True, timeout=timeout)
        if result.returncode:
            # Commands contain no token or password. Do not retry on uncertain delivery.
            raise RuntimeError(result.stderr.strip() or result.stdout.strip() or 'Docker command failed')
        return result.stdout.strip()

    def helper(self, role, *args, timeout=20):
        return self.docker('exec', '-i', self.cfg['nav_container'], 'bash', '-c', ENV,
                           'g1-619-env', self.cfg['repo'], role,
                           json.dumps(self.cfg, separators=(',', ':')), *map(str, args),
                           input=(HERE/'ros_steps.py').read_text(encoding='utf-8'), timeout=timeout)

    def inspect_mounts(self):
        spec = '{"running":{{json .State.Running}},"network":{{json .HostConfig.NetworkMode}},"mounts":{{json .Mounts}}}'
        result = self.docker('inspect', '-f', spec, self.cfg['nav_container'])
        if self.preview:
            return dict(preview_only=True, mount_verification='not performed')
        state = json.loads(result)
        if not state['running'] or state['network'] != 'host':
            raise ValueError('Read-only checks require the existing running host-network navigation container')
        return {key: mount_mapping(state['mounts'], self.cfg[key]) for key in ('repo','map_dir','config_file')}

    def check(self, report=None, smoke=False):
        # Audit does not source ROS or initialize any node. Even mismatches are reported in full.
        mappings = self.inspect_mounts()
        result = self.docker('exec', '-i', self.cfg['nav_container'], '/usr/bin/python3', '-B', '-',
            'audit', json.dumps(self.cfg, separators=(',', ':')),
            input=(HERE/'ros_steps.py').read_text(encoding='utf-8'), timeout=30)
        if self.preview:
            if smoke:
                self.helper('smoke', json.dumps(launch_args(self.cfg)), timeout=30)
            return
        audit = json.loads(result)
        audit['mount_mappings'] = mappings
        audit['field_verification'] = self.cfg['field_verification']
        if report:
            with Path(report).open('x', encoding='utf-8') as stream:
                json.dump(audit, stream, ensure_ascii=False, indent=2)
                stream.write('\n')
        print(json.dumps(audit, ensure_ascii=False, indent=2))
        if not audit['matched_reference']:
            raise ValueError('Selected reference does not match; evidence exported, no fingerprints changed')
        if smoke:
            print(self.helper('smoke', json.dumps(launch_args(self.cfg)), timeout=30))

    def count(self, container, pattern):
        result = self.docker('exec', container, 'bash', '-c',
                             'pgrep -f -c "$1" || test "$?" -eq 1', 'count-only', pattern)
        return 0 if self.preview else int(result or '0')

    def up(self):
        for key in ('fastlio_container', 'nav_container'):
            name = self.cfg[key]
            state = self.docker('inspect', '-f', '{{.State.Running}}|{{.HostConfig.NetworkMode}}', name)
            if not self.preview:
                running, network = state.split('|')
                if network != 'host':
                    raise ValueError('Expected existing host-network container: '+name)
                if running == 'true':
                    continue
            self.docker('start', name, timeout=30)
        print(json.dumps(dict(stack=self.cfg['stack'], near_ground=self.cfg['expected_near_ground'],
                              mount_mappings=self.inspect_mounts(), field_verification=self.cfg['field_verification'])))
        print(self.helper('assets'))
        print(self.helper('raw', timeout=18))
        fast = self.count(self.cfg['fastlio_container'], '[f]astlio_mapping')
        if fast > 1:
            raise ValueError('Multiple FAST-LIO instances; no automatic kill/restart')
        if fast == 0:
            self.docker('exec', '-d', self.cfg['fastlio_container'], 'bash', '-c',
                        'mkdir -p /work/runs/production; exec bash /work/deploy/start_live.sh > /work/runs/production/g1_619_cli.log 2>&1')
        print(self.helper('sensors', timeout=25))
        bev = self.count(self.cfg['nav_container'], '[l]ive_bev_node[.]py')
        nav = self.count(self.cfg['nav_container'], '[g]1_navigation_node[.]py')
        if bev > 1 or nav > 1 or bool(bev) != bool(nav):
            raise ValueError('Inconsistent/existing navigation processes; inspect them, no automatic kill/restart')
        if bev == 0:
            script = '''set -eo pipefail
R="$1"; export G1_MAP_DIR="$2" G1_BEV_CONFIG="$3" G1_OBSTACLE_MODE=dynamic
shift 3
source /opt/ros/humble/setup.bash
source "$R/posnav/deploy/env.sh"
export PYTHONDONTWRITEBYTECODE=1
exec "$@" > /tmp/g1_619_cli_live_bev.log 2>&1
'''
            self.docker('exec', '-d', self.cfg['nav_container'], 'bash', '-c', script,
                        'start-619', self.cfg['repo'], self.cfg['map_dir'], self.cfg['config_file'], *launch_args(self.cfg))
        print(self.helper('backend', timeout=25))
        print('Backend is running; no localization started or goal sent. Next: localize x y yaw_deg')

    def localize(self, x, y, yaw):
        self.inspect_mounts()
        print(self.helper('assets'))
        print(self.helper('localize', x, y, yaw_radians(yaw), timeout=95))

    def goal(self, x, y, yaw, *, operator_confirmed=False):
        if not operator_confirmed:
            raise ValueError('goal requires --operator-confirmed for this one motion request')
        yaw = yaw_radians(yaw)
        self.inspect_mounts()
        print(self.helper('assets'))
        print(self.helper('ready', timeout=20))
        rid = str(uuid.uuid4())
        log = self.cfg['repo']+'/.cache/619_manual_cli/'+datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+rid+'.jsonl'
        # Reuse the previously reviewed one-goal Action client without modifying it.
        self.docker('exec', self.cfg['nav_container'], 'mkdir', '-p', self.cfg['repo']+'/.cache/619_manual_cli')
        args = ['--transport', 'ros2', '--frame', self.cfg['action_frame'], '--frame-confirmed',
                '--send-one', '--operator-confirmed', '--gx', str(x), '--gy', str(y), '--gyaw', str(yaw),
                '--source-action-id', 'manual-cli/'+rid, '--request-id', rid, '--log', log]
        print('Sending one goal only; cancellation is a request, never physical stop proof.', flush=True)
        command = self.cfg['docker']+['exec', '-i', self.cfg['nav_container'], 'bash', '-c', GOAL_ENV,
                                    'g1-619-env', self.cfg['repo'], GOAL_SUPERVISOR]+args
        if self.preview:
            print(json.dumps(dict(preview_only=True, sender='reviewed_call_nav.py', command=shlex.join(command))))
            return
        # A container-side supervisor watches this invocation's input heartbeat.
        # Do not assume Docker forwards Ctrl+C to the client inside the container.
        process = subprocess.Popen(command, stdin=subprocess.PIPE, start_new_session=True)
        try:
            data = json.dumps(dict(source=(HERE/'reviewed_call_nav.py').read_text(encoding='utf-8')))+'\n'
            process.stdin.write(data.encode('utf-8'))
            process.stdin.flush()
            deadline = time.monotonic()+145
            while process.poll() is None:
                if time.monotonic() >= deadline:
                    raise subprocess.TimeoutExpired(command, 145)
                process.stdin.write(b'alive\n')
                process.stdin.flush()
                time.sleep(.5)
        except KeyboardInterrupt:
            process.stdin.close()  # Remote supervisor interrupts only its owning client.
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                print('Cancellation outcome unknown. Check /g1/navigation/status and this request log; do not resend.')
                raise RuntimeError('Client cancellation result missing')
        except subprocess.TimeoutExpired:
            process.stdin.close()
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                pass
            raise RuntimeError('Client wait expired; state unknown. Do not resend; inspect '+log)
        except BrokenPipeError:
            process.wait(timeout=15)
            if process.returncode == 0:
                return
            raise RuntimeError('Goal client input closed; inspect '+log)
        finally:
            if not process.stdin.closed:
                process.stdin.close()
        if process.returncode not in (0, None):
            raise RuntimeError('Goal client failed; inspect '+log)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=HERE/'g1_619_config.json')
    parser.add_argument('--preview', action='store_true', help='Print planned commands; no Docker/ROS calls')
    parser.add_argument('--stack', choices=STACKS, help='Override default_stack for this invocation; use the same stack for all steps')
    sub = parser.add_subparsers(dest='operation', required=True)
    sub.add_parser('up')
    sub.add_parser('status')
    sub.add_parser('stop', help='Request current navigation stop, retain localization')
    for name in ('check','smoke'):
        command = sub.add_parser(name, help='Read-only fingerprints/mounts; smoke also imports/parses in existing container, no ROS init')
        command.add_argument('--report', type=Path, help='Write a new audit JSON; existing files are never overwritten')
    for name in ('localize', 'goal'):
        command = sub.add_parser(name)
        command.add_argument('x', type=number)
        command.add_argument('y', type=number)
        command.add_argument('yaw_deg', type=number, help='Degrees in [-180, 180]')
        if name == 'goal':
            command.add_argument('--operator-confirmed', action='store_true')
    args = parser.parse_args(argv)
    flow = Workflow(load_config(args.config, args.stack), preview=args.preview)
    if args.operation == 'up':
        flow.up()
    elif args.operation == 'localize':
        flow.localize(args.x, args.y, args.yaw_deg)
    elif args.operation == 'goal':
        flow.goal(args.x, args.y, args.yaw_deg, operator_confirmed=args.operator_confirmed)
    elif args.operation in ('check','smoke'):
        flow.check(args.report, smoke=args.operation == 'smoke')
    else:
        print(flow.helper(args.operation, timeout=20))


if __name__ == '__main__':
    try:
        main()
    except (ValueError, RuntimeError, subprocess.SubprocessError) as exc:
        print('ERROR: '+str(exc), file=sys.stderr)
        raise SystemExit(1)
