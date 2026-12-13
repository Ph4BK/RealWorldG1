import importlib.util
import math
from pathlib import Path
import sys
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from g1_final_approach import PosNav,FineApproachConfig
from g1_motion_policy import MotionPolicy
from g1_walk_guard import WalkGuardConfig


def control(enabled=True,cls=PosNav):
    c=cls(lambda *_:None,lambda *_:True,lambda *_:dict(pre=None,reason='test'),
        walk_guard=WalkGuardConfig(),fine=FineApproachConfig(fine_stop_layered=True,
            fine_goal_behind=True,fine_lateral_guard=True))
    c.configure_motion(MotionPolicy(walk_lateral=enabled,walk_turn=True))
    c.final_goal=(.6,0.,0.);c.goal=c.final_goal[:2]
    c.position_origin=(0.,0.,0.);c.position_direction=(1.,0.)
    c.state='fine_approach';c.active=True
    c.stop_clear=lambda *_:True
    return c


def tick(c,t,x=.35,y=-.2,yaw=0.):
    c.pose=(x,y,yaw);c.pose_time=c.map_time=t
    c.pose_source_stamp_ns=1000000000+round(t*1e9)
    return c.tick(t)


class FineLateralTests(unittest.TestCase):
    def test_last_thirty_cm_still_corrects_right_error_left(self):
        c=control()
        for i in range(51):v=tick(c,1+i*.02)
        self.assertEqual(c.state,'fine_approach');self.assertEqual(v[0],.15)
        self.assertGreater(v[1],.14);self.assertEqual(v[2],0.)
        self.assertTrue(any(event=='fine_lateral' for event,_ in c.final_events))

    def test_left_error_corrects_right(self):
        c=control()
        for i in range(51):v=tick(c,1+i*.02,y=.2)
        self.assertLess(v[1],-.14)

    def test_longitudinal_arrival_does_not_ignore_fourteen_cm_lateral(self):
        c=control()
        for i in range(51):v=tick(c,1+i*.02,x=.57,y=-.14)
        self.assertEqual(c.state,'fine_approach')
        self.assertEqual(v[0],0.);self.assertGreater(v[1],.1)
        self.assertTrue(c.walk_lateral_diagnostics['lateral_only'])
        self.assertAlmostEqual(v[1],.2)

    def test_pure_recovery_speed_is_not_a_forward_walk_floor(self):
        c=control()
        for i in range(51):v=tick(c,1+i*.02,x=.35,y=-.14)
        self.assertLessEqual(abs(v[1]),.15)
        self.assertEqual(c.walk_lateral_diagnostics['normal_floor_mps'],0.)

    def test_lateral_only_recovery_slew_remains_bounded(self):
        c=control();previous=0.
        for i in range(51):
            v=tick(c,1+i*.02,x=.57,y=-.14)
            self.assertLessEqual(abs(v[1]-previous),.3*.02+1e-10)
            previous=v[1]
        self.assertAlmostEqual(previous,.2)

    def test_lateral_only_timeout_is_failure(self):
        c=control();tick(c,1,x=.57,y=-.14)
        v=tick(c,11.02,x=.57,y=-.14)
        self.assertEqual(v,(0.,0.,0.));self.assertEqual(c.reason,'fine_lateral_timeout')
        self.assertFalse(c.active)

    def test_turning_cannot_bypass_lateral_recovery_timeout(self):
        c=control();tick(c,1,x=.57,y=-.14)
        v=tick(c,11.02,x=.57,y=-.14,yaw=.4)
        self.assertEqual(v,(0.,0.,0.));self.assertEqual(c.reason,'fine_lateral_timeout')

    def test_rotated_recovery_has_no_forward_component_along_entry_axis(self):
        c=control()
        for i in range(51):v=tick(c,1+i*.02,x=.57,y=-.14,yaw=.05)
        self.assertAlmostEqual(v[0]*math.cos(.05)-v[1]*math.sin(.05),0.,places=12)

    def test_recovered_enters_existing_position_settle(self):
        c=control();tick(c,1,x=.57,y=-.14)
        v=tick(c,1.02,x=.57,y=-.05)
        self.assertEqual(v,(0.,0.));self.assertEqual(c.state,'fine_position_settle')

    def test_zero_on_stale_input_is_immediate(self):
        c=control();tick(c,1)
        self.assertEqual(c.tick(1.4),(0.,0.,0.))

    def test_sideways_path_checks_stop_inflation(self):
        c=control();c.stop_clear=lambda a,b:b[1]<-.17
        for i in range(51):
            v=tick(c,1+i*.02)
            if c.state!='fine_approach':break
        self.assertEqual(c.state,'fine_obstacle');self.assertEqual(v,(0.,0.))

    def test_legacy_goal_passed_does_not_claim_lateral_success(self):
        c=control();v=tick(c,1,x=.67,y=-.14)
        self.assertEqual(v,(0.,0.,0.));self.assertNotEqual(c.reason,c.completion_reason)
        self.assertFalse(c.active)

    def test_body_axis_misalignment_still_turns_before_walking(self):
        c=control();v=tick(c,1,yaw=.4)
        self.assertEqual(v[:2],(0.,0.));self.assertNotEqual(v[2],0.)

    def test_missing_source_stamp_fails_closed(self):
        c=control();tick(c,1);c.pose_source_stamp_ns=None
        self.assertEqual(c.tick(1.01),(0.,0.,0.))
        self.assertEqual(c.reason,'fine_lateral_invalid_input')

    def test_heading_phase_gets_no_lateral(self):
        c=control();c.state='heading_align';v=tick(c,1,yaw=.2)
        self.assertEqual(v[:2],(0.,0.))

    def test_disabled_matches_original_actual_fine_tick(self):
        spec=importlib.util.spec_from_file_location('original_fine',ROOT/'tests/baselines/619_pre_lateral/g1_final_approach.py')
        module=importlib.util.module_from_spec(spec);sys.modules[spec.name]=module;spec.loader.exec_module(module)
        for x,y,yaw in [(.35,-.2,0.),(.45,-.03,0.),(.57,-.14,0.),(.59,-.02,0.)]:
            old,new=control(False,module.PosNav),control(False)
            self.assertEqual(tick(old,1,x,y,yaw),tick(new,1,x,y,yaw))
            self.assertEqual((old.state,old.reason),(new.state,new.reason))


if __name__=='__main__':unittest.main()
