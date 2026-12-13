"""Actual CLI/command composition and ROS preparation state-entry tests, no robot."""
import copy
from contextlib import redirect_stdout
import hashlib
import io
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import g1_619
import ros_steps

ROOT = Path(__file__).resolve().parent


def configured():
    return g1_619.load_config(ROOT/'g1_619_config.json', 'stock')


def statuses():
    options = dict(walk_guard=True, near_stg_no_realign=True, coarse_turn_profile=True, stg_clearance_m=.40)
    common = dict(obstacle_mode='dynamic', dynamic_obstacles_used=True, navigation_options=options)
    bev = dict(**copy.deepcopy(common), observation_filters=dict(near_ground=True),
               running=True, control_session_id='session', frames=10, window_frames=10)
    nav = dict(**copy.deepcopy(common), active=False, start_free=True)
    control = dict(valid=True, session_id='session', required_map_stamp_ns=17)
    return bev, nav, control


class WorkflowTests(unittest.TestCase):
    def test_preview_actual_cli_never_invokes_docker_all_steps(self):
        for operation in (['up'], ['localize', '0', '0', '90'],
                          ['goal', '-2.6', '.2', '90', '--operator-confirmed'], ['status'], ['stop']):
            with (self.subTest(operation=operation), patch.object(subprocess, 'run', side_effect=AssertionError('process')),
                  patch.object(subprocess, 'Popen', side_effect=AssertionError('process')), redirect_stdout(io.StringIO())):
                g1_619.main(['--preview']+operation)

    def test_goal_requires_single_action_authorization_before_any_docker(self):
        runner = Mock()
        with self.assertRaises(ValueError):
            g1_619.Workflow(configured(), runner=runner).goal(1., 0., 0.)
        runner.assert_not_called()

    def test_degree_conversion_not_passthrough(self):
        self.assertAlmostEqual(g1_619.yaw_radians(90), math.pi/2)
        for value in (181, float('inf'), float('nan')):
            with self.assertRaises(ValueError):
                g1_619.yaw_radians(value)

    def test_helper_preserves_container_paths_positional_args_and_uses_stdin(self):
        runner = Mock(return_value=SimpleNamespace(returncode=0, stdout='ok', stderr=''))
        flow = g1_619.Workflow(configured(), runner=runner)
        self.assertEqual(flow.helper('localize', 1., 2., math.pi), 'ok')
        args, kwargs = runner.call_args
        self.assertEqual(args[0][:5], ['sudo', '-n', 'docker', 'exec', '-i'])
        self.assertIn('/workspace/RealWorldG1', args[0])
        self.assertEqual(args[0][-3:], ['1.0', '2.0', str(math.pi)])
        self.assertIn('def main', kwargs['input'])
        self.assertNotIn('shell', kwargs)

    def test_up_reuses_single_existing_backend_no_kill_restart_or_goal(self):
        flow = g1_619.Workflow(configured())
        flow.docker = Mock(return_value='true|host')
        flow.helper = Mock(return_value='checked')
        flow.count = Mock(return_value=1)
        flow.inspect_mounts = Mock(return_value={})
        with redirect_stdout(io.StringIO()):
            flow.up()
        self.assertEqual([v.args[0] for v in flow.helper.call_args_list], ['assets', 'raw', 'sensors', 'backend'])
        self.assertEqual(len(flow.docker.call_args_list), 2)
        self.assertTrue(all(call.args[0] == 'inspect' for call in flow.docker.call_args_list))

    def test_up_starts_missing_nodes_once_and_never_uses_old_static_script(self):
        flow = g1_619.Workflow(configured())
        flow.docker = Mock(return_value='false|host')
        flow.helper = Mock(return_value='checked')
        flow.count = Mock(return_value=0)
        flow.inspect_mounts = Mock(return_value={})
        with redirect_stdout(io.StringIO()):
            flow.up()
        calls = flow.docker.call_args_list
        starts = [call for call in calls if call.args[0] == 'start']
        self.assertEqual(len(starts), 2)
        launch = [call for call in calls if call.args[:2] == ('exec', '-d')]
        self.assertEqual(len(launch), 2)
        content = str(launch)
        self.assertIn('run_619_navigation.sh', content)
        self.assertIn('G1_OBSTACLE_MODE=dynamic', content)
        self.assertNotIn('static_test', content)
        self.assertNotIn('pkill', content)

    def test_up_refuses_multiple_or_partial_backend_without_killing(self):
        for counts in ([2], [1, 0, 1], [1, 2, 1]):
            with self.subTest(counts=counts):
                flow = g1_619.Workflow(configured())
                flow.docker = Mock(return_value='true|host')
                flow.helper = Mock(return_value='checked')
                flow.count = Mock(side_effect=counts)
                flow.inspect_mounts = Mock(return_value={})
                with redirect_stdout(io.StringIO()), self.assertRaises(ValueError):
                    flow.up()
                self.assertNotIn('kill', str(flow.docker.call_args_list))

    def test_up_refuses_non_host_network_before_start(self):
        flow = g1_619.Workflow(configured())
        flow.docker = Mock(return_value='false|bridge')
        with self.assertRaises(ValueError):
            flow.up()
        self.assertEqual(len(flow.docker.call_args_list), 1)

    def test_failure_does_not_retry_container_command(self):
        runner = Mock(return_value=SimpleNamespace(returncode=1, stdout='', stderr='unavailable'))
        with self.assertRaises(RuntimeError):
            g1_619.Workflow(configured(), runner=runner).helper('ready')
        self.assertEqual(runner.call_count, 1)

    def test_localize_calls_seed_once_with_converted_yaw(self):
        flow = g1_619.Workflow(configured())
        flow.helper = Mock(return_value='checked')
        flow.inspect_mounts = Mock(return_value={})
        with redirect_stdout(io.StringIO()):
            flow.localize(1., 2., 90)
        self.assertEqual(flow.helper.call_args_list[1].args, ('localize', 1., 2., math.pi/2))

    def test_actual_cli_preview_subprocess_does_not_need_docker_ros_or_ai(self):
        done = subprocess.run([sys.executable, '-B', str(ROOT/'g1_619.py'), '--preview', 'up'],
                              capture_output=True, timeout=5)
        self.assertEqual(done.returncode, 0, done.stderr)
        self.assertIn(b'no localization started or goal sent', done.stdout)

    def test_invalid_config_credentials_or_relative_paths_rejected(self):
        for key, value in [('docker', ['echo', 'password']), ('repo', '../somewhere'), ('nav_container', 'bad;command')]:
            config = configured()
            config[key] = value
            with tempfile.TemporaryDirectory() as d:
                path = Path(d)/'config.json'
                path.write_text(json.dumps(config), encoding='utf-8')
                with self.assertRaises(ValueError):
                    g1_619.load_config(path)


class ReadinessTests(unittest.TestCase):
    def test_ready_uses_both_platform_statuses_and_control_map_epoch(self):
        bev, nav, control = statuses()
        self.assertEqual(ros_steps.readiness(bev, nav, control, 17), '')
        self.assertIn('map', ros_steps.readiness(bev, nav, control, 16))
        control['session_id'] = 'another-session'
        self.assertIn('session', ros_steps.readiness(bev, nav, control, 17))

    def test_static_or_missing_defaults_never_report_ready(self):
        bev, nav, control = statuses()
        for key in ('obstacle_mode', 'dynamic_obstacles_used', 'navigation_options', 'observation_filters'):
            copy_bev = copy.deepcopy(bev)
            copy_bev.pop(key)
            self.assertTrue(ros_steps.readiness(copy_bev, nav, control, 17))
        nav['obstacle_mode'] = 'static_test'
        self.assertTrue(ros_steps.readiness(bev, nav, control, 17))

    def test_waits_for_localization_warmup_free_start_and_idle(self):
        for target, key, value in [('bev', 'running', False), ('bev', 'frames', 9),
                                    ('nav', 'start_free', False), ('nav', 'active', True), ('control', 'valid', False)]:
            bev, nav, control = statuses()
            {'bev': bev, 'nav': nav, 'control': control}[target][key] = value
            self.assertTrue(ros_steps.readiness(bev, nav, control, 17))

    def test_running_source_hashes_catch_hot_replacement_without_restart(self):
        cfg = configured()
        hashes = {key.removeprefix('repo:tools/'): value['sha256'] for key, value in cfg['expected_files'].items() if key.startswith('repo:tools/')}
        bev = dict(runtime_parameters=dict(startup_source_sha256_lf=hashes))
        nav = copy.deepcopy(bev)
        self.assertEqual(ros_steps.running_source_problem(cfg, bev, nav), '')
        nav['runtime_parameters']['startup_source_sha256_lf']['g1_navigation_node.py'] = 'old-loaded-source'
        self.assertIn('g1_navigation_node.py', ros_steps.running_source_problem(cfg, bev, nav))

    def test_localize_real_entry_publishes_one_seed_then_one_start_and_waits_ready(self):
        steps = ros_steps.Steps.__new__(ros_steps.Steps)
        steps.data = dict(bev=dict(running=False), nav=dict(active=False))
        steps.received = {}
        steps.sensors = Mock(return_value='')
        steps.backend = Mock(return_value='')
        steps.ready = Mock(return_value='')
        q = SimpleNamespace(z=0., w=0.)
        position = SimpleNamespace(x=0., y=0., z=0.)
        message = SimpleNamespace(header=SimpleNamespace(frame_id=None, stamp=None),
                                  pose=SimpleNamespace(pose=SimpleNamespace(position=position, orientation=q)))
        steps.pose_type = Mock(return_value=message)
        steps.node = Mock()
        steps.node.get_clock.return_value.now.return_value.to_msg.return_value = 'stamp'
        steps.initial = Mock()
        steps.service = Mock(return_value='started')
        calls = []
        def wait(predicate, seconds):
            calls.append(seconds)
        steps.wait = wait
        with redirect_stdout(io.StringIO()):
            steps.localize(1., 2., math.pi/2)
        self.assertEqual(steps.initial.publish.call_count, 1)
        self.assertEqual(message.header.frame_id, 'map')
        self.assertAlmostEqual(q.z, math.sin(math.pi/4))
        steps.service.assert_called_once_with('/g1/live_bev/start')
        self.assertEqual(calls, [12, 5, 6, 55])

    def test_localize_refuses_active_session_before_seed_or_start(self):
        steps = ros_steps.Steps.__new__(ros_steps.Steps)
        steps.data = dict(bev=dict(running=True), nav=dict(active=False))
        steps.sensors = steps.backend = Mock(return_value='')
        steps.wait = Mock()
        steps.initial = steps.service = Mock()
        with self.assertRaises(ValueError):
            steps.localize(0., 0., 0.)
        steps.service.assert_not_called()

    def test_actual_wait_is_bounded_and_reports_reason(self):
        steps = ros_steps.Steps.__new__(ros_steps.Steps)
        steps.ros, steps.node = Mock(), Mock()
        with self.assertRaisesRegex(RuntimeError, 'missing cloud'):
            steps.wait(lambda: 'missing cloud', .001)

    def test_binary_hash_is_byte_exact_and_text_hash_accepts_crlf(self):
        with tempfile.TemporaryDirectory() as d:
            for name in ('sample.npz', 'sample.py'):
                path = Path(d)/name
                path.write_bytes(b'a\r\nb')
                raw = b'a\r\nb' if name.endswith('.npz') else b'a\nb'
                self.assertEqual(ros_steps.file_sha(path), hashlib.sha256(raw).hexdigest())

    def test_supervisor_runs_explicit_source_and_retains_cli_arguments(self):
        source = 'import sys; print("fixture-only",sys.argv[1:]);'
        process = subprocess.Popen([sys.executable, '-B', '-c', g1_619.GOAL_SUPERVISOR, '--fixture-only'],
                                   stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        process.stdin.write((json.dumps(dict(source=source))+'\n').encode())
        process.stdin.flush()
        process.wait(timeout=4)
        process.stdin.close()
        stdout, stderr = process.stdout.read(), process.stderr.read()
        process.stdout.close()
        process.stderr.close()
        self.assertEqual(process.returncode, 0, stderr)
        self.assertIn(b'fixture-only', stdout)
        self.assertIn(b'--fixture-only', stdout)

    @unittest.skipIf(os.name == 'nt', 'SIGINT owner supervision is Linux-only; manual entry runs on PC2')
    def test_supervisor_eof_interrupts_only_owning_fixture_client(self):
        source = 'import time\ntry:\n while True: time.sleep(.01)\nexcept KeyboardInterrupt:\n print("fixture-owned-cancel",flush=True)\n'
        process = subprocess.Popen([sys.executable, '-B', '-c', g1_619.GOAL_SUPERVISOR],
                                   stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        stdout, stderr = process.communicate((json.dumps(dict(source=source))+'\n').encode(), timeout=4)
        self.assertEqual(process.returncode, 0, stderr)
        self.assertIn(b'fixture-owned-cancel', stdout)


if __name__ == '__main__':
    unittest.main()
