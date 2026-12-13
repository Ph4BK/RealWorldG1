"""Actual RollingBEV tests for opt-in relative-height and isolated-cell admission."""
import argparse
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from g1_observation_filter import ObservationFilterConfig, add_observation_options, observation_options
from live_bev_core import RollingBEV


def floor(z=.04):
    x,y=np.meshgrid(np.arange(-1.85,1.86,.10),np.arange(-1.85,1.86,.10))
    return np.column_stack((x.ravel(),y.ravel(),np.full(x.size,z)))


def target(z,n=4):
    return np.array([[1.025,.025,z]]*n)


class NearGroundTest(unittest.TestCase):
    def core(self, **kw):
        config=dict(ground=True,speckles=True,near_ground=True)
        config.update(kw)
        return RollingBEV(np.zeros((120,120),bool),[-3,-3],.05,
                          observation_filter=ObservationFilterConfig(**config))

    def feed(self,c,points,n=20,start=0.):
        for i in range(n):c.add(start+i*.1,points,[0,0,0])

    def test_cli_one_flag_implies_ground_and_speckles(self):
        parser=argparse.ArgumentParser();add_observation_options(parser)
        cfg=observation_options(parser.parse_args(['--near-ground-filter']))
        self.assertTrue(cfg.ground and cfg.speckles and cfg.near_ground)
        self.assertIsNone(observation_options(SimpleNamespace()))

    def test_invalid_configuration_rejected(self):
        for kw in (dict(near_ground=True),dict(near_ground='yes'),dict(isolated_frames=0),
                   dict(near_ground_height_m=float('nan')),dict(isolated_frame_points=1.5)):
            with self.subTest(kw=kw),self.assertRaises(ValueError):ObservationFilterConfig(**kw)

    def test_cannot_silently_expand_approved_ignore_height(self):
        with self.assertRaisesRegex(ValueError,'3cm'):
            ObservationFilterConfig(ground=True,near_ground=True,near_ground_height_m=.05)

    def test_3cm_protrusion_is_ignored_when_ground_is_trusted(self):
        for h in (.0,.01,.02,.03):
            with self.subTest(height=h):
                c=self.core();self.feed(c,np.vstack((floor(),target(.04+h))))
                self.assertEqual(c.observation_filter.diagnostics['ground_state'],'ready')
                self.assertFalse(c.task[60,80])

    def test_4_5_10cm_flat_objects_are_not_rejected_for_small_vertical_span(self):
        for height in (.04,.05,.10):
            with self.subTest(height=height):
                c=self.core();self.feed(c,np.vstack((floor(),target(.04+height))))
                self.assertTrue(c.task[60,80])

    def test_recovers_4cm_obstacle_below_old_absolute_gate(self):
        c=self.core();self.feed(c,np.vstack((floor(0.),target(.04))))
        self.assertTrue(c.task[60,80])
        self.assertGreater(c.observation_filter.diagnostics['relative_promoted_points'],0)
        self.assertEqual(c.z_min,.05)  # Legacy fallback configuration is unchanged.

    def test_negative_floor_reference_does_not_hide_5cm_obstacle(self):
        c=self.core();self.feed(c,np.vstack((floor(-.02),target(.03))))
        self.assertTrue(c.task[60,80])

    def test_high_thin_leg_single_cell_survives(self):
        c=self.core();leg=np.column_stack((np.full(12,1.025),np.full(12,.025),np.linspace(.08,.70,12)))
        self.feed(c,np.vstack((floor(),leg)))
        self.assertTrue(c.task[60,80])

    def test_broad_10cm_platform_survives_with_surrounding_ground(self):
        p=floor();hidden=(p[:,0]>=.4)&(p[:,0]<=1.6)&(abs(p[:,1])<=.6)
        x,y=np.meshgrid(np.arange(.4,1.601,.05),np.arange(-.6,.601,.05))
        top=np.column_stack((x.ravel(),y.ravel(),np.full(x.size,.14)))
        c=self.core();self.feed(c,np.vstack((p[~hidden],top)))
        ij=np.floor((top[:,:2]-c.origin)/c.res).astype(int)
        self.assertTrue(c.task[ij[:,1],ij[:,0]].all())

    def test_weak_new_single_cell_needs_three_independent_frames(self):
        c=self.core();self.feed(c,floor())
        for i in range(3):
            c.add(2.+i*.1,np.vstack((floor(),target(.3,1))),[0,0,0])
            self.assertEqual(bool(c.task[60,80]),i==2)

    def test_duplicate_frame_cannot_satisfy_three_frame_gate(self):
        c=self.core();self.feed(c,floor())
        cloud=np.vstack((floor(),target(.3,1)))
        c.add(2.,cloud,[0,0,0]);c.add(2.1,cloud,[0,0,0])
        for _ in range(20):self.assertFalse(c.add(2.1,cloud,[0,0,0]))
        self.assertFalse(c.task[60,80])

    def test_two_frame_transient_does_not_hard_block(self):
        c=self.core();self.feed(c,floor())
        for i in range(12):
            p=np.vstack((floor(),target(.3,1))) if i<2 else floor()
            c.add(2.+i*.1,p,[0,0,0])
            self.assertFalse(c.task[60,80])

    def test_strong_single_frame_own_cell_passes_immediately(self):
        c=self.core();self.feed(c,floor())
        c.add(2.,np.vstack((floor(),target(.3,4))),[0,0,0])
        self.assertTrue(c.task[60,80])

    def test_window_sum_is_not_strong_single_frame(self):
        c=self.core();self.feed(c,floor())
        for i in range(2):c.add(2.+i*.1,np.vstack((floor(),target(.3,2))),[0,0,0])
        self.assertFalse(c.task[60,80])
        c.add(2.2,np.vstack((floor(),target(.3,1))),[0,0,0])
        self.assertTrue(c.task[60,80])

    def test_known_obstacle_keeps_old_weak_evidence_retention(self):
        c=self.core();self.feed(c,floor())
        c.add(2.,np.vstack((floor(),target(.3,4))),[0,0,0])
        for i in range(1,11):
            cloud=np.vstack((floor(),target(.3,2))) if i==9 else floor()
            c.add(2.+i*.1,cloud,[0,0,0])
        self.assertTrue(c.task[60,80])
        for i in range(11,20):c.add(2.+i*.1,floor(),[0,0,0])
        self.assertFalse(c.task[60,80])

    def test_empty_cloud_never_clears_retained_map_or_uses_old_plane(self):
        c=self.core();self.feed(c,np.vstack((floor(),target(.3))))
        before=c.task.copy();self.assertFalse(c.add(2.,np.empty((0,3)),[0,0,0]))
        np.testing.assert_array_equal(c.task,before)
        self.assertIsNone(c.observation_filter._height_context)

    def test_sparse_floor_falls_back_to_old_height_gate(self):
        c=self.core();self.feed(c,np.vstack((floor(),target(.08))))
        c.add(2.,target(.08),[0,0,0])
        self.assertFalse(c.observation_filter.active)
        self.assertIsNone(c.observation_filter._height_context)
        self.assertEqual(c.frames[-1][1][60,80],4)

    def test_outside_floor_hull_does_not_gain_relative_classification(self):
        c=self.core();p=floor();p=p[p[:,0]<.5]
        self.feed(c,np.vstack((p,target(.04))))
        self.assertTrue(c.observation_filter.active)
        self.assertFalse(c.task[60,80])  # Outside hull uses old absolute 5cm lower gate.
        self.assertEqual(c.observation_filter.diagnostics['relative_promoted_points'],0)

    def test_static_and_fixed_no_go_points_are_protected(self):
        c=self.core();c.static[60,80]=True;c.task[60,80]=True
        c.no_go.setflags(write=True);c.no_go[60,40]=True;c.task[60,40]=True
        self.feed(c,np.vstack((floor(),target(.06))))
        self.assertTrue(c.task[60,80]);self.assertEqual(c.frames[-1][1][60,80],4)
        self.assertTrue(c.task[60,40])

    def test_blind_zone_retains_observed_obstacle(self):
        c=self.core();self.feed(c,np.vstack((floor(),target(.3))))
        for i in range(20):c.add(2.+i*.1,floor(),[1.,0,0])
        self.assertTrue(c.task[60,80])


if __name__=='__main__':unittest.main()
