"""Deterministic source-rule checks, NOT the requested five-minute field curve."""
from pathlib import Path
import sys
import unittest
import numpy as np
TASK=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(TASK/'tools'))
from live_bev_core import RollingBEV

class BevRules(unittest.TestCase):
    def core(self):
        static=np.ones((80,80),dtype=bool);no_go=np.zeros_like(static);no_go[40,50]=True
        return RollingBEV(static,(-2.,-2.),.05,window=2,min_points=2,radius=2.5,no_go=no_go)

    def test_valid_window_can_clear_annulus_but_not_inner_or_fixed_no_go(self):
        n=self.core();p=np.array([[0.,0.,0.]])
        self.assertFalse(n.add(.1,p,(0.,0.,0.)));self.assertTrue(n.add(.2,p,(0.,0.,0.)))
        self.assertFalse(n.task[40,60]);self.assertTrue(n.task[40,40]);self.assertTrue(n.task[40,50])

    def test_new_valid_empty_obstacle_window_replaces_old_occupancy(self):
        n=self.core();hit=np.array([[1.025,.025,.5]])
        for t in (.1,.2):n.add(t,hit,(0.,0.,0.))
        self.assertTrue(n.task[40,60])
        ground=np.array([[1.025,.025,0.]])
        for t in (.3,.4):n.add(t,ground,(0.,0.,0.))
        self.assertFalse(n.task[40,60])

    def test_missing_cloud_does_not_clear_and_preserves_task(self):
        n=self.core();before=n.task.copy()
        self.assertFalse(n.add(.1,np.empty((0,3)),(0.,0.,0.)))
        self.assertTrue(np.array_equal(before,n.task));self.assertEqual(len(n.frames),0)

    def test_pause_retains_task_reset_restores_static_and_no_go(self):
        n=self.core();ground=np.array([[0.,0.,0.]])
        for t in (.1,.2):n.add(t,ground,(0.,0.,0.))
        old=n.task.copy();n.pause();self.assertTrue(np.array_equal(old,n.task))
        n.reset();self.assertTrue(np.array_equal(n.static|n.no_go,n.task))

if __name__=='__main__':unittest.main()
