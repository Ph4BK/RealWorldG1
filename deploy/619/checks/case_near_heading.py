"""P1-4 actual controller/options entries; all collision inputs are local fixtures."""
import argparse
import math
from pathlib import Path
import sys
import unittest

TASK=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(TASK/'tools'))
from g1_final_approach import PosNav
from g1_motion_policy import MotionPolicy
from g1_navigation_options import add_navigation_options,options_from_args,forward_navigation_options
from g1_walk_guard import WalkGuardConfig
from test_walk_turn import controller

class NearHeading(unittest.TestCase):
    def near(self,x=1.75,y=0.,yaw=0.):
        n=controller(angle=0,near=True);n.pose=(x,y,math.radians(yaw))
        return n

    def test_document_geometry_uses_axis_not_shrinking_ray(self):
        n=PosNav(lambda a,b:(-6.226,-.735),lambda *a:True,
            lambda g:dict(pre=(-6.5,1.442),reason='fixture'),walk_guard=WalkGuardConfig())
        n.configure_motion(MotionPolicy(walk_turn=True,walk_turn_max_wz=.2,near_stg_no_realign=True,
            coarse_turn_profile=True,coarse_turn_release_deg=10))
        n.pose=(-6.266,-1.735,math.radians(80.5));n.pose_time=n.map_time=0.
        n.start((-5.5,1.342,0.),0.);n.tick(0.);n.tick(.01)
        n.pose=(-6.28,-.91,math.radians(98.6));n.pose_time=n.map_time=.1
        v,w=n.tick(.1);g=n.walk_geometry()
        self.assertTrue(n.active);self.assertEqual(n.state,'walk');self.assertGreater(v,0);self.assertEqual(w,0)
        self.assertAlmostEqual(g['point_error_deg'],-25.74873119)
        self.assertAlmostEqual(g['axis_error_deg'],-10.89061004)

    def test_true_fixed_axis_error_stops_even_when_point_bearing_matches_body(self):
        n=self.near(y=-.12,yaw=27)
        self.assertLess(abs(n.walk_geometry()['point_error_deg']),2.)
        self.assertEqual(n.tick(10.),(0.,0.));self.assertFalse(n.active)
        self.assertEqual(n.reason,'walk_turn_heading_limit_near_stg')

    def test_heading_boundary_inclusive_and_both_signs(self):
        for yaw,stop in ((25.,False),(-25.,False),(25.001,True),(-25.001,True)):
            n=self.near(yaw=yaw);out=n.tick(10.)
            self.assertEqual(not n.active,stop)
            if not stop:self.assertGreater(out[0],0);self.assertEqual(out[1],0)

    def test_user_three_decimetre_lateral_boundary_both_sides(self):
        for lateral in (.2999,.30,-.30,.300001,-.300001):
            n=self.near(y=lateral);out=n.tick(10.)
            stopped=abs(lateral)>.30
            self.assertEqual(not n.active,stopped)
            if stopped:self.assertEqual(n.reason,'walk_turn_lateral_limit_near_stg');self.assertEqual(out,(0.,0.))
            else:self.assertGreater(out[0],0);self.assertEqual(out[1],0)

    def test_configured_lateral_bound_is_effective(self):
        n=controller(angle=0,near=True,near_stg_lateral_limit_m=.2);n.pose=(1.75,.201,0.)
        self.assertEqual(n.tick(10.),(0.,0.));self.assertEqual(n.reason,'walk_turn_lateral_limit_near_stg')

    def test_lateral_is_perpendicular_distance_to_rotated_axis(self):
        n=self.near();u=(math.sqrt(.5),math.sqrt(.5));n.motion_direction=u;n.motion_origin=(2.,3.)
        n.pose=(2+u[0]*1.75-u[1]*.2,3+u[1]*1.75+u[0]*.2,math.pi/4)
        self.assertAlmostEqual(n.walk_geometry()['lateral_m'],.2)
        self.assertAlmostEqual(n.walk_geometry()['axis_error_deg'],0.)

    def test_wrapped_heading_does_not_turn_2_degrees_into_358(self):
        n=self.near();n.motion_direction=(math.cos(math.radians(179)),math.sin(math.radians(179)))
        n.pose=(0.,0.,math.radians(-179))
        self.assertAlmostEqual(n.walk_geometry()['axis_error_deg'],-2.)

    def test_missing_and_zero_axis_fail_closed_when_latched(self):
        for axis in (None,(0.,0.)):
            n=self.near();n.near_stg_latched=True;n.motion_direction=axis
            self.assertEqual(n.tick(10.),(0.,0.));self.assertFalse(n.active)
            self.assertEqual(n.reason,'walk_turn_reference_invalid_near_stg')

    def test_pause_and_same_stg_replan_preserve_locked_line(self):
        n=self.near();n.tick(10.);before=(n.motion_origin,n.motion_direction)
        n._motion_segment();self.assertEqual((n.motion_origin,n.motion_direction),before)
        n.motion_axis_pending=True;n._aligned_motion_axis()
        self.assertEqual((n.motion_origin,n.motion_direction),before)
        n.pose_time=n.map_time=11.;n.pose=(1.8,.1,0.);n.begin_walk(11.)
        self.assertEqual((n.motion_origin,n.motion_direction),before)

    def test_new_stg_and_new_task_reset_reference(self):
        n=self.near();n.tick(10.);old=n.motion_origin
        n.stg=(3.,1.);n._motion_segment();self.assertFalse(n.near_stg_latched)
        self.assertNotEqual(n.motion_origin,old)
        n.stop();n.pose_time=n.map_time=11.;n.start((5.,0.),11.)
        self.assertIsNone(n.motion_direction);self.assertIsNone(n.motion_origin)

    def test_freshness_still_takes_priority_over_new_guard(self):
        for attr,now in (('pose_time',10.31),('map_time',11.01)):
            n=self.near(y=.5,yaw=60)
            n.pose_time=n.map_time=now;setattr(n,attr,10.)
            self.assertEqual(n.tick(now),(0.,0.));self.assertTrue(n.active)
            self.assertTrue(n.paused);self.assertIsNone(n.last_near_stg_guard)

    def test_obstacle_still_stops_a_valid_near_segment(self):
        n=self.near(y=.1,yaw=10);n.clear=lambda *a:False
        self.assertEqual(n.tick(10.),(0.,0.));self.assertEqual(n.state,'obstacle')

    def test_far_correction_and_realign_remain_point_referenced(self):
        n=controller(angle=20,near=True);out=n.tick(10.)
        self.assertGreater(out[0],0);self.assertGreater(out[1],0);self.assertFalse(n.near_stg_latched)
        n=controller(angle=26,near=True);self.assertEqual(n.tick(10.),(0.,0.))
        self.assertEqual(n.state,'guard_before_align');self.assertTrue(n.active)

    def test_off_and_close_stg_do_not_use_new_lateral_guard(self):
        n=controller(enabled=False,angle=0,near=True);n.pose=(1.75,.5,0.)
        self.assertGreater(n.tick(10.)[0],0);self.assertTrue(n.active)
        n=self.near(y=.5);n.close_stg=True
        self.assertGreater(n.tick(10.)[0],0);self.assertTrue(n.active)

    def test_trigger_has_same_frame_evidence_and_logs_once(self):
        n=self.near(y=.31);n.pose_source_stamp_ns=12345;n.tick(10.)
        rows=[data for kind,data in n.walk_guard.events if kind=='near_stg_guard_triggered']
        self.assertEqual(len(rows),1);row=rows[0]
        self.assertEqual(row['pose'],n.pose);self.assertEqual(row['stg'],n.stg)
        self.assertEqual(row['axis'],n.motion_direction);self.assertEqual(row['source_stamp_ns'],12345)
        self.assertAlmostEqual(row['remaining_m'],.25);self.assertAlmostEqual(row['lateral_m'],.31)
        self.assertEqual(row['heading_limit_deg'],25.);self.assertEqual(row['lateral_limit_m'],.3)
        self.assertEqual(row['error_reference'],'locked_walk_axis')
        self.assertEqual(n.motion_status()['last_near_stg_guard'],row)
        self.assertIsNone(n.tick(10.01))

    def test_observer_records_both_errors_without_changing_original_err_key(self):
        n=self.near(y=.1);out=n.tick(10.);n.observe_walk_turn_command(10.,out)
        row=n.walk_turn_events[-1]
        self.assertAlmostEqual(math.degrees(row['err']),row['point_error_deg'])
        self.assertAlmostEqual(row['axis_error_deg'],0.);self.assertAlmostEqual(row['lateral_m'],.1)
        self.assertEqual(row['error_reference'],'locked_walk_axis')

    def test_segment_entry_exit_and_yaw_excursion_are_diagnostic_only(self):
        n=controller(angle=0,near=True);n.pose=(0.,0.,math.radians(179));n.observe_walk_turn_command(10.,(.5,0.))
        n.pose=(0.,0.,math.radians(-179));n.observe_walk_turn_command(10.1,(.5,0.))
        self.assertFalse(any(k=='walk_segment_yaw_excursion' for k,d in n.walk_guard.events))
        n.pose=(0.,0.,math.radians(-150));n.observe_walk_turn_command(10.2,(.5,0.))
        self.assertTrue(n.active);self.assertEqual(n.state,'walk')
        n.state='walk_settle';n.observe_walk_turn_command(10.3,(0.,0.))
        kinds=[k for k,d in n.walk_guard.events]
        for key in ('walk_segment_enter','walk_segment_exit','walk_segment_yaw_excursion'):self.assertEqual(kinds.count(key),1)

    def test_lateral_option_parent_child_and_invalid_values(self):
        p=argparse.ArgumentParser();add_navigation_options(p)
        a=p.parse_args(['--near-stg-lateral-limit-m','.4']);b=p.parse_args(forward_navigation_options(a))
        self.assertEqual(options_from_args(a),options_from_args(b))
        self.assertEqual(MotionPolicy().near_stg_lateral_limit_m,.3)
        for value in (0,-1,True,math.nan,math.inf,1.01):
            with self.assertRaises(ValueError):MotionPolicy(near_stg_lateral_limit_m=value)

    def test_yaw_excursion_on_exit_frame_is_not_lost(self):
        n=controller(angle=0,near=True);n.observe_walk_turn_command(10.,(.5,0.))
        n.pose=(0.,0.,math.radians(30));n.stop('local-fixture');n.observe_walk_turn_command(10.1,(0.,0.))
        rows=[data for kind,data in n.walk_guard.events if kind=='walk_segment_yaw_excursion']
        self.assertEqual(len(rows),1);self.assertAlmostEqual(rows[0]['yaw_change_deg'],30.)

if __name__=='__main__':unittest.main()
