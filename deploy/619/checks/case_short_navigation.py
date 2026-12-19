"""Actual controller entry tests; no ROS, DDS, Docker or robot IO."""
import argparse
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock

TASK = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(TASK/'tools'))
from g1_navigation_core import Navigation, velocity_xyz, result_reason, reason_message, wrap
from g1_motion_policy import MotionPolicy
from g1_walk_guard import WalkGuardConfig
from g1_final_approach import PosNav, FineApproachConfig
from g1_navigation_options import add_navigation_options, options_from_args, forward_navigation_options


def tick(n,t,pose=None,source=None,fresh=True,map_fresh=True):
    if pose is not None:n.pose=tuple(pose)
    if fresh:n.pose_time=t
    if map_fresh:n.map_time=t
    n.pose_source_stamp_ns=int((1+t)*1e9) if source is None else source
    out=n.tick(t)
    return None if out is None else velocity_xyz(out)


def core(stg=(.7,0.),angle=177.,guard=True,**policy):
    n=Navigation(Mock(return_value=stg),Mock(return_value=True),
                 walk_guard=WalkGuardConfig() if guard else None,motion=MotionPolicy(**policy))
    n.pose=(0.,0.,-math.radians(angle));n.pose_time=n.map_time=0.
    n.pose_source_stamp_ns=1_000_000_000
    n.start((5.,0.),0.);tick(n,0.)
    return n


def final(distance=.5,angle=0.,fine=None,pre=True,pose=None,goal=None):
    n=PosNav(Mock(side_effect=lambda p,g:g),Mock(return_value=True),
        Mock(side_effect=lambda g:dict(pre=(g[0]-1.,g[1]) if pre else None,reason='test route')),
        walk_guard=WalkGuardConfig(),fine=fine)
    n.pose=(0.,0.,-math.radians(angle)) if pose is None else tuple(pose)
    n.pose_time=n.map_time=0.;n.pose_source_stamp_ns=1_000_000_000
    n.start((distance,0.,0.) if goal is None else tuple(goal),0.)
    return n


class Projection(unittest.TestCase):
    def walking(self):
        n=core(stg=(2.,0.),angle=0.,near_stg_no_realign=True)
        tick(n,.1)
        return n

    def test_reverse_component_increases_remaining(self):
        n=self.walking();before=n.motion_remaining()
        tick(n,.2,(-.2,0.,0.))
        self.assertAlmostEqual(n.motion_remaining(),before+.2)
        self.assertFalse(n.near_stg_latched)

    def test_perpendicular_motion_does_not_reduce_remaining(self):
        n=self.walking();before=n.motion_remaining()
        tick(n,.2,(0.,.4,1.))
        self.assertAlmostEqual(n.motion_remaining(),before)

    def test_body_yaw_does_not_rotate_projection_axis(self):
        n=self.walking();before=n.motion_remaining()
        tick(n,.2,(0.,0.,math.pi))
        self.assertAlmostEqual(n.motion_remaining(),before)
        self.assertEqual(n.motion_direction,(1.,0.))

    def test_capture_is_after_turn_translation_not_planning_origin(self):
        n=core(stg=(2.,0.),angle=60.,coarse_turn_profile=True,near_stg_no_realign=True)
        tick(n,.1,(.2,.1,0.))
        for i in range(2,12):tick(n,i*.1)
        expected=(1.8/math.hypot(1.8,.1),-.1/math.hypot(1.8,.1))
        self.assertEqual(n.state,'walk')
        self.assertEqual(n.motion_origin,(.2,.1))
        self.assertEqual(n.motion_axis_phase,'aligned_walk_entry')
        for a,b in zip(n.motion_direction,expected):self.assertAlmostEqual(a,b)

    def test_near_latch_remains_projection_not_euclidean(self):
        n=self.walking();tick(n,.2,(1.71,.4,0.))
        self.assertTrue(n.near_stg_latched)
        self.assertAlmostEqual(n.motion_remaining(),.29)
        self.assertGreater(math.dist(n.pose[:2],n.stg),.3)

    def test_latch_survives_jitter_and_same_stg_replan(self):
        n=self.walking();tick(n,.2,(1.71,0.,0.));n.state='plan'
        tick(n,.3,(1.65,0.,0.));tick(n,.4)
        self.assertTrue(n.near_stg_latched)
        self.assertEqual(n.motion_origin,(0.,0.))


class CloseTurn(unittest.TestCase):
    def test_177_degree_case_turns_without_forward_motion(self):
        n=core()
        self.assertTrue(n.close_stg)
        for i in range(1,8):
            v=tick(n,i*.1)
            self.assertEqual(v[:2],(0.,0.));self.assertGreater(v[2],0.)

    def test_under_30cm_latch_does_not_cancel_required_large_turn(self):
        n=core(stg=(.21,0.),near_stg_no_realign=True)
        for i in range(1,5):
            v=tick(n,i*.1);self.assertEqual(v[0],0.);self.assertGreater(v[2],0.)

    def test_settle_recheck_above_20_degrees_retries_not_walk(self):
        n=core();tick(n,.1,(0.,0.,0.))
        for i in range(2,12):v=tick(n,i*.1,(0.,0.,-.4))
        self.assertEqual(v[0],0.);self.assertEqual(n.close_attempts,2)
        self.assertEqual(n.state,'turn')

    def test_aligned_and_settled_then_small_straight_step(self):
        n=core();tick(n,.1,(0.,0.,0.))
        for i in range(2,12):v=tick(n,i*.1)
        self.assertEqual(n.state,'walk');self.assertEqual(v,(.15,0.,0.))
        self.assertEqual(tick(n,1.2,(.11,0.,0.)),(0.,0.,0.))
        self.assertEqual(n.state,'close_step_settle')
        self.assertEqual(tick(n,1.6),(0.,0.,0.))
        self.assertEqual(tick(n,1.8),(.15,0.,0.))

    def test_two_attempt_limit_has_stable_reason(self):
        n=core()
        for stop in (.1,1.4):
            tick(n,stop,(0.,0.,0.))
            for i in range(1,12):tick(n,stop+i*.1,(0.,0.,-.5))
        self.assertFalse(n.active);self.assertEqual(n.reason,'close_stg_align_limit')

    def test_no_yaw_response_is_bounded_by_fresh_input_time(self):
        n=core()
        for i in range(1,140):tick(n,i*.1)
        self.assertFalse(n.active);self.assertEqual(n.reason,'close_stg_turn_timeout')

    def test_stale_pose_and_map_stop_commands(self):
        for key in ('fresh','map_fresh'):
            n=core();self.assertEqual(tick(n,2.,**{key:False}),(0.,0.,0.))
            self.assertTrue(n.active)

    def test_duplicated_source_does_not_spend_turn_budget(self):
        n=core()
        for i in range(1,150):tick(n,i*.1,source=1_000_000_000)
        self.assertTrue(n.active)

    def test_close_turn_also_works_without_optional_guard(self):
        n=core(guard=False)
        self.assertEqual(tick(n,.1)[0],0.)
        self.assertGreater(tick(n,.2)[2],0.)

    def test_far_target_keeps_legacy_turn_rate(self):
        n=core(stg=(1.,0.))
        self.assertFalse(n.close_stg)
        self.assertEqual(tick(n,.1),(0.,0.,1.))


class ShortRequest(unittest.TestCase):
    def test_six_tenths_inclusive_and_above_boundary(self):
        for d,short in ((.1,True),(.5,True),(.6,True),(.600001,False),(.8,False)):
            n=final(d)
            self.assertEqual(n.short_direct,short)
            self.assertEqual(n.pre is None,short)
            self.assertEqual(n.goal,(d,0.) if short else (d-1.,0.))

    def test_short_request_uses_existing_fine_not_arrival_radius(self):
        n=final(.6);tick(n,0.)
        self.assertTrue(n.active);self.assertEqual(n.state,'fine_approach')
        self.assertEqual(tick(n,.1),(.15,0.,0.))  # Supplied field baseline fine_speed.
        n.plan_callback.assert_not_called()

    def test_short_behind_even_ten_cm_requires_entry_rotation(self):
        n=final(.1,177.)
        tick(n,0.)
        self.assertEqual(n.state,'fine_entry_align')
        v=tick(n,.1);self.assertEqual(v[:2],(0.,0.));self.assertGreater(v[2],0.)

    def test_task_002_xy_with_correct_stg_bearing_reference(self):
        start=(-6.660581849243351,-2.138875422886349,math.radians(-115.))
        goal=(-6.536523188090788,-1.6418890460524735,1.1780972450961722)
        n=final(pose=start,goal=goal)
        self.assertTrue(n.short_direct);self.assertIsNone(n.pre)
        tick(n,0.);self.assertEqual(n.state,'fine_entry_align')
        self.assertGreater(abs(math.degrees(n.target_alpha())),160.)
        self.assertEqual(tick(n,.1)[:2],(0.,0.))

    def test_short_large_angle_releases_only_after_alignment_and_rest(self):
        n=final(.5,177.);tick(n,0.)
        tick(n,.1,(0.,0.,0.))
        for i in range(2,10):v=tick(n,i*.1)
        self.assertEqual(n.state,'fine_approach')
        self.assertEqual(tick(n,1.),(.15,0.,0.))
        self.assertEqual(tick(n,1.1,(.11,0.,0.)),(0.,0.,0.))
        self.assertEqual(n.state,'fine_short_step_settle')

    def test_blocked_short_segment_is_not_driven_through(self):
        n=final(.5,177.);n.clear.return_value=False
        for i in range(5):self.assertEqual(tick(n,i*.1)[0],0.)
        self.assertNotEqual(n.state,'fine_approach')

    def test_request_snapshot_does_not_reintroduce_pre_after_displacement(self):
        n=final(.6);n.pose=(-1.,0.,0.);tick(n,.1)
        self.assertIsNone(n.pre);self.assertEqual(n.goal,(.6,0.))

    def test_short_tiny_forward_command_still_completes_final_yaw(self):
        n=final(.02,0.)
        tick(n,0.);tick(n,.1,(.021,0.,0.))
        self.assertEqual(n.state,'fine_position_settle')
        for i in range(2,25):tick(n,i*.1)
        self.assertFalse(n.active);self.assertEqual(n.reason,n.completion_reason)

    def test_new_goal_resets_short_and_large_flags(self):
        n=final(.5,177.);n.stop();n.pose_time=n.map_time=1.
        n.start((3.,0.,0.),1.)
        self.assertFalse(n.short_direct);self.assertFalse(n.short_large_angle)

    def test_entire_short_request_ideal_kinematic_loop_including_final_yaw(self):
        # Plant is an ideal clear-floor fixture, NOT a robot accuracy prediction.
        for distance in (.02,.1,.5,.6):
            for angle in (0.,89.,177.,-177.):
                with self.subTest(distance=distance,angle=angle):
                    n=final(distance,angle);dt=.02
                    first_forward=None
                    for i in range(2500):
                        now=i*dt
                        command=tick(n,now)
                        if command is None:break
                        vx,vy,wz=command
                        x,y,yaw=n.pose
                        if vx>0 and first_forward is None:
                            first_forward=now
                            self.assertLessEqual(abs(math.degrees(n.target_alpha())),20.)
                        if n.short_large_angle and vx>0:self.assertEqual(wz,0.)
                        n.pose=(x+(vx*math.cos(yaw)-vy*math.sin(yaw))*dt,
                                y+(vx*math.sin(yaw)+vy*math.cos(yaw))*dt,wrap(yaw+wz*dt))
                        if not n.active:break
                    self.assertFalse(n.active)
                    self.assertEqual(n.reason,n.completion_reason)
                    self.assertIsNone(n.pre)
                    self.assertLess(n.final_distance(),.03)

    def test_short_alignment_failure_retains_existing_specific_reason(self):
        n=final(.5,177.);tick(n,0.)
        for i in range(1,80):tick(n,i*.1)
        self.assertFalse(n.active)
        self.assertEqual(n.reason,'fine_entry_align_timeout')


class Contract(unittest.TestCase):
    def test_unknown_reason_is_preserved_including_unicode_detail(self):
        value='Navigation stopped: 测试异常 / unique detail'
        self.assertEqual(result_reason(value),value)
        self.assertEqual(reason_message(value),value)

    def test_known_reasons_and_human_explanation(self):
        for code in ('close_stg_turn_timeout','close_stg_align_limit','walk_guard_no_progress_limit'):
            self.assertEqual(result_reason(code),code)
            self.assertIn('['+code+']',reason_message(code))
        self.assertEqual(result_reason('No valid STG; navigation stopped'),'no_stg')

    def test_parent_child_new_parameters_round_trip(self):
        p=argparse.ArgumentParser();add_navigation_options(p)
        a=p.parse_args(['--close-stg-distance','.75','--close-stg-attempts','2'])
        b=p.parse_args(forward_navigation_options(a))
        self.assertEqual(options_from_args(a),options_from_args(b))

    def test_invalid_new_bounds_rejected(self):
        for kw in (dict(close_stg_attempts=0),dict(close_stg_release_deg=100.),dict(close_stg_speed=1.),dict(close_stg_step_m=1.)):
            with self.assertRaises(ValueError):MotionPolicy(**kw)


if __name__=='__main__':unittest.main()
