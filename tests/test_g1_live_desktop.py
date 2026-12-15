"""Launch selection and SSH forwarding without ROS nodes or a robot connection."""
import importlib.util
import json
import os
from pathlib import Path
import shlex
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location('g1_live_desktop', ROOT/'tools/g1_live_desktop.py')
desktop = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(desktop)


class MapSelectionTest(unittest.TestCase):
    def test_default_preserves_803(self):
        command = desktop.interface_command(ROOT, desktop.parse_args([]))
        self.assertEqual(command[3], str(ROOT/'maps/full_lab_v1'))
        self.assertEqual(command[5], str(ROOT/'fastlio/config/live_bev.yaml'))
        self.assertEqual(command[7], 'dynamic')

    def test_619_uses_matching_map_and_config(self):
        command = desktop.interface_command(ROOT, desktop.parse_args([
            '--site', '619', '--obstacle-mode', 'static_test',
            '--record-stg-errors', '--record-experiment']))
        self.assertEqual(command[3], str(ROOT/'maps/619_go2base'))
        self.assertEqual(command[5], str(ROOT/'maps/619_go2base/runtime_live_bev.yaml'))
        self.assertEqual(command[7:], ['static_test', '--record-stg-errors', '--record-experiment'])

    def make_map(self, path):
        path.mkdir(parents=True)
        for name in ('map.pcd', 'bev_occupancy.npz', 'bev_config.json',
                     'metadata.yaml', 'no_go.npz', 'runtime_live_bev.yaml'):
            (path/name).touch()

    def test_original_619_layout_is_supported(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)/'RealWorldG1'
            map_dir = Path(tmp)/'maps/619_go2base'
            self.make_map(map_dir)
            command = desktop.interface_command(root, desktop.parse_args(['--site', '619']))
            self.assertEqual(command[3], str(map_dir))
            self.assertEqual(command[5], str(map_dir/'runtime_live_bev.yaml'))

    def test_explicit_paths_and_missing_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            map_dir = Path(tmp)/'custom map'
            self.make_map(map_dir)
            config = Path(tmp)/'custom config.yaml'
            config.touch()
            args = desktop.parse_args(['--site', '619', '--map-dir', str(map_dir), '--config', str(config)])
            command = desktop.interface_command(ROOT, args)
            self.assertEqual(command[3], str(map_dir))
            self.assertEqual(command[5], str(config))
            (map_dir/'no_go.npz').unlink()
            with self.assertRaisesRegex(SystemExit, 'no_go.npz'):
                desktop.interface_command(ROOT, args)

    def test_missing_619_does_not_fall_back_to_803(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaisesRegex(SystemExit, '619_go2base'):
                desktop.interface_command(Path(tmp)/'RealWorldG1', desktop.parse_args(['--site', '619']))


class SshLaunchTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.directory = Path(self.tmp.name)
        self.capture = self.directory/'ssh.json'
        self.calls = self.directory/'calls.jsonl'
        self.environment = dict(os.environ, PATH=str(self.directory)+':/usr/bin:/bin',
                                G1_CAPTURE=str(self.capture), G1_CALLS=str(self.calls))
        self.environment.pop('G1_TARGET', None)
        self.script('ssh', '''import json, os, sys
from pathlib import Path
Path(os.environ['G1_CAPTURE']).write_text(json.dumps(sys.argv))
''')
        self.script('docker', '''import json, os, sys
with open(os.environ['G1_CALLS'], 'a') as stream:
 stream.write(json.dumps(['docker', *sys.argv[1:]])+'\\n')
sys.exit(1 if sys.argv[1:]==['info'] and os.environ.get('G1_NEEDS_SUDO') else 0)
''')
        self.script('sudo', '''import json, os, sys
with open(os.environ['G1_CALLS'], 'a') as stream:
 stream.write(json.dumps(['sudo', *sys.argv[1:]])+'\\n')
if sys.argv[1:]==['-v']:
 sys.exit(int(os.environ.get('G1_SUDO_FAILURE', '0')))
os.execvp(sys.argv[1],sys.argv[1:])
''')

    def script(self, name, source):
        path = self.directory/name
        path.write_text('#!/usr/bin/python3\n'+source)
        path.chmod(0o755)

    def launch(self, *args):
        return subprocess.run(['bash', str(ROOT/'tools/run_g1_live_bev.sh'), *args],
                              env=self.environment, capture_output=True, text=True)

    def remote(self, needs_sudo=False, sudo_failure=False):
        ssh_args = json.loads(self.capture.read_text())
        environment = dict(self.environment)
        if needs_sudo:
            environment['G1_NEEDS_SUDO'] = '1'
        if sudo_failure:
            environment['G1_SUDO_FAILURE'] = '1'
        result = subprocess.run(shlex.split(ssh_args[-1]), env=environment,
                                capture_output=True, text=True)
        return result, [json.loads(line) for line in self.calls.read_text().splitlines()]

    def test_tunnel_and_619_forwarding_without_sudo(self):
        result = self.launch('--site', '619')
        self.assertEqual(result.returncode, 0, result.stderr)
        ssh_args = json.loads(self.capture.read_text())
        self.assertIn('ExitOnForwardFailure=yes', ssh_args)
        self.assertIn('127.0.0.1:6081:127.0.0.1:6081', ssh_args)
        result, calls = self.remote()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertFalse(any(call[0]=='sudo' for call in calls))
        self.assertEqual(calls[-1], ['docker', 'exec', '-it', 'g1-posnav-humble', 'bash',
                                    '/workspace/RealWorldG1/posnav/deploy/start_desktop.sh', '--site', '619'])

    def test_permission_denied_uses_sudo(self):
        self.launch('--site', '619', '--record-experiment')
        result, calls = self.remote(needs_sudo=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(calls[1], ['sudo', '-v'])
        self.assertIn(['sudo', 'docker', 'start', 'g1-posnav-humble'], calls)
        self.assertEqual(calls[-1][-3:], ['--site', '619', '--record-experiment'])

    def test_failed_sudo_does_not_start_container(self):
        self.launch('--site', '619')
        result, calls = self.remote(needs_sudo=True, sudo_failure=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(calls, [['docker', 'info'], ['sudo', '-v']])

    def test_shell_metacharacters_in_paths_are_literal(self):
        value = str(self.directory/'map $(touch SHOULD_NOT_EXIST) `false`')
        self.launch('--map-dir', value, '--config', value)
        result, calls = self.remote(needs_sudo=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(calls[-1][-4:], ['--map-dir', value, '--config', value])
        self.assertFalse((Path.cwd()/'SHOULD_NOT_EXIST').exists())

    def test_windows_ssh_is_preferred(self):
        self.script('ssh.exe', (self.directory/'ssh').read_text().split('\n', 1)[1])
        self.launch('--site', '619')
        self.assertEqual(Path(json.loads(self.capture.read_text())[0]).name, 'ssh.exe')

    def test_invalid_options_do_not_connect(self):
        for args in (['--site'], ['--site', '--record-experiment'], ['--site', '620'],
                     ['--obstacle-mode', 'none'], ['--unknown']):
            with self.subTest(args=args):
                self.assertEqual(self.launch(*args).returncode, 2)
        self.assertFalse(self.capture.exists())


if __name__ == '__main__':
    unittest.main()
