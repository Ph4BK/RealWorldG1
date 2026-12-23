"""Offline test for the frozen 619 field sources. No ROS or robot is needed."""
import hashlib
import importlib.util
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('assemble_619', ROOT/'deploy/619/assemble.py')
snapshot = importlib.util.module_from_spec(spec)
spec.loader.exec_module(snapshot)


class Snapshot619(unittest.TestCase):
    def test_reconstruct_from_checkout_only(self):
        with tempfile.TemporaryDirectory() as temp:
            out = Path(temp)/'new'
            snapshot.assemble(out)
            repo = out/'RealWorldG1'
            self.assertEqual(len(list((repo/'tools').rglob('*.py'))), 46)
            self.assertTrue((out/'g1_cli_r3/g1_619.py').is_file())
            self.assertEqual((repo/snapshot.MAP/'map.pcd').read_bytes(),
                             (ROOT/'maps/619_go2base/map.pcd').read_bytes())
            with self.assertRaises(FileExistsError):
                snapshot.assemble(out)

    def test_mismatch_refused_before_any_output(self):
        with tempfile.TemporaryDirectory() as temp:
            out = Path(temp)/'new'
            real = snapshot.checked

            def corrupt(source, digest, mode='lf'):
                if source.name == 'g1_navigation_core.py':
                    digest = '0'*64
                return real(source, digest, mode)

            with patch.object(snapshot, 'checked', side_effect=corrupt):
                with self.assertRaisesRegex(ValueError, 'SHA-256 mismatch'):
                    snapshot.assemble(out)
            self.assertFalse(out.exists())

    def test_opt_in_logging_keeps_default_profile_and_control_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            old, new = Path(tmp)/'field', Path(tmp)/'logging'
            snapshot.assemble(new, obstacle_logs=True)
            snapshot.assemble(old)
            def files(root):
                return {p.relative_to(root).as_posix(): p.read_bytes()
                        for p in root.rglob('*') if p.is_file()}
            before, after = files(old), files(new)
            self.assertEqual(after.keys() - before.keys(), {
                'RealWorldG1/tests/test_obstacle_logging.py',
                'g1_cli_r3/test_watch_obstacles.py', 'g1_cli_r3/watch_obstacles.py'})
            cfg = 'g1_cli_r3/g1_619_config.json'
            tools = ['experiment_recorder.py', 'g1_navigation_node.py']
            self.assertEqual({k for k in before if before[k] != after[k]},
                             {cfg, 'g1_cli_r3/test_r3.py', *('RealWorldG1/tools/'+f for f in tools)})
            expected = json.loads(before[cfg])
            pins = expected['profiles'][snapshot.PROFILE]['expected_files']
            for f in tools:
                digest = hashlib.sha256(after['RealWorldG1/tools/'+f]).hexdigest()
                pins['repo:tools/'+f]['sha256'] = digest
            self.assertEqual(json.loads(after[cfg]), expected)

    def test_logging_patch_mismatch_refused_before_output(self):
        real = snapshot.checked
        def corrupt(source, digest, mode='lf'):
            if source.name == 'logging.patch':
                digest = '0'*64
            return real(source, digest, mode)

        with tempfile.TemporaryDirectory() as tmp, patch.object(snapshot, 'checked', side_effect=corrupt):
            output = Path(tmp)/'new'
            with self.assertRaisesRegex(ValueError, 'SHA-256 mismatch'):
                snapshot.assemble(output, obstacle_logs=True)
            self.assertFalse(output.exists())

    def test_reject_unsafe_paths(self):
        for name in ('../tools', 'a/../b', '/etc', 'C:/tools', 'a\\b', ''):
            with self.subTest(name=name), self.assertRaises(ValueError):
                snapshot.relative(name)


if __name__ == '__main__':
    unittest.main()
