"""Offline test for the frozen 619 field sources. No ROS or robot is needed."""
import importlib.util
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

    def test_reject_unsafe_paths(self):
        for name in ('../tools', 'a/../b', '/etc', 'C:/tools', 'a\\b', ''):
            with self.subTest(name=name), self.assertRaises(ValueError):
                snapshot.relative(name)


if __name__ == '__main__':
    unittest.main()
