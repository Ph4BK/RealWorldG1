"""No sensor publishing. Existing numerical thresholds and windows are retained."""
from collections import deque
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock
import numpy as np

TASK=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(TASK/'tools'))
from live_bev_core import initial_map_from_odom
from live_bev_node import LiveBEV
from test_wiring import parsed_parent

def samples(gyro=0.):
    v=np.zeros((121,7));v[:,0]=np.linspace(0.,2.,121);v[:,3]=9.8;v[:,4]=gyro
    return v

class QuietDiagnostics(unittest.TestCase):
    def test_existing_gyro_threshold_prints_measured_value_and_limit(self):
        with self.assertRaisesRegex(ValueError,'gyro95=0.200000rad/s.*limit=0.15rad/s'):
            initial_map_from_odom(0,0,0,0,samples(.2),np.eye(4))

    def test_existing_gyro_boundary_and_acceleration_threshold_preserved(self):
        initial_map_from_odom(0,0,0,0,samples(.15),np.eye(4))
        v=samples();v[:,1]=np.where(np.arange(121)%2,3.,-3.)
        with self.assertRaisesRegex(ValueError,'acc_std/mean=.*limit=0.15'):
            initial_map_from_odom(0,0,0,0,v,np.eye(4))

    def test_manual_bypass_does_not_remove_gravity_window_or_finite_checks(self):
        v=samples(.2);initial_map_from_odom(0,0,0,0,v,np.eye(4),skip_quiet=True)
        for bad in (v[:20],v*np.nan):
            with self.assertRaises(ValueError):initial_map_from_odom(0,0,0,0,bad,np.eye(4),skip_quiet=True)
        short=v.copy();short[:,0]/=4
        with self.assertRaisesRegex(ValueError,'minimum=1.8s'):
            initial_map_from_odom(0,0,0,0,short,np.eye(4),skip_quiet=True)

    def node(self,skip):
        n=SimpleNamespace(require_sensors=Mock(),args=SimpleNamespace(localize_skip_quiet=skip),
            imu=samples(.2).tolist(),z=0.,experiment=Mock(),get_logger=Mock(return_value=Mock()))
        poses=[]
        for t in np.linspace(0.,2.,21):
            p=np.eye(4);p[0,3]=t*.1;poses.append((t,p))
        n.odom=deque(poses);return n

    def test_default_odom_motion_rejected_with_metric(self):
        n=self.node(False)
        with self.assertRaisesRegex(ValueError,'movement=0.200000m.*limit=0.08m'):
            LiveBEV.quiet_seed(n,0,0,0)
        n.get_logger.assert_not_called()

    def test_manual_bypass_is_explicit_logged_and_keeps_freshness(self):
        n=self.node(True);LiveBEV.quiet_seed(n,0,0,0)
        n.get_logger.return_value.warning.assert_called_once()
        self.assertEqual(n.experiment.event.call_args.args[0],'localize_skip_quiet')
        n.require_sensors.side_effect=ValueError('fresh sensor required')
        with self.assertRaisesRegex(ValueError,'fresh sensor'):LiveBEV.quiet_seed(n,0,0,0)
        self.assertEqual(n.experiment.event.call_count,1)

    def test_actual_parser_manual_bypass_default_off_and_not_child_motion_option(self):
        self.assertFalse(parsed_parent([]).localize_skip_quiet)
        self.assertTrue(parsed_parent(['--localize-skip-quiet']).localize_skip_quiet)

if __name__=='__main__':unittest.main()
