"""Verify the assembled CLI and both real parsers without starting ROS or Docker."""
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import g1_619
import ros_steps

HERE = Path(__file__).resolve().parent
REPO = HERE.parent/'RealWorldG1'


class DeployedProfile(unittest.TestCase):
    def setUp(self):
        self.cfg = g1_619.load_config(HERE/'g1_619_config.json')
        self.assertEqual(self.cfg['stack'], 'near_ground_goalclear')
        folder = REPO/'maps/619_go2base_goalclear_20261210'
        self.cfg.update(repo=str(REPO), map_dir=str(folder),
                        config_file=str(folder/'runtime_live_bev.yaml'))

    def test_asset_audit_uses_actual_checkout(self):
        report = ros_steps.asset_audit(self.cfg)
        self.assertTrue(report['matched_reference'])
        self.assertEqual(len(report['files']), 56)
        self.assertEqual(len(report['full_tools_inventory']), 46)
        self.assertEqual(report['unexpected_python_files'], [])

    def test_same_switches_reach_child_without_ros_init(self):
        sys.path.insert(0, str(REPO/'tools'))
        self.addCleanup(sys.path.pop, 0)
        launch = g1_619.launch_args(self.cfg)
        with patch('rclpy.init', side_effect=AssertionError('unexpected ROS init')):
            result = ros_steps.smoke_imports(self.cfg, launch)
        for flag in ('--walk-turn', '--walk-lateral', '--walk-guard'):
            self.assertIn(flag, result['parent_args'])
            self.assertIn(flag, result['child_args'])
        self.assertIn('--record-experiment', result['parent_args'])
        self.assertFalse(result['near_ground'])
