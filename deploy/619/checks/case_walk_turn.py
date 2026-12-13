"""Real coarse controller/options/guard entry tests; all motion publishers absent."""
import argparse
import json
import math
from pathlib import Path
import struct
import sys
import unittest

TASK=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(TASK/'tools'))
from g1_navigation_core import Navigation
from g1_motion_policy import MotionPolicy
from g1_walk_guard import WalkGuard,WalkGuardConfig
from g1_navigation_options import add_navigation_options,options_from_args,forward_navigation_options,motion_config
from g1_final_approach import PosNav,FineApproachConfig

def parser():
    result=argparse.ArgumentParser()
    add_navigation_options(result)
    return result

def controller(enabled=True,angle=10.,near=False,**policy):
    result=Navigation(lambda a,b:(2.,0.),lambda a,b,r:True,walk_guard=WalkGuardConfig(),
        motion=MotionPolicy(walk_turn=enabled,near_stg_no_realign=near,**policy))
    result.pose=(0.,0.,-math.radians(angle))
    result.pose_time=result.map_time=10.
    result.start((10.,0.),10.)
    result.stg=(2.,0.)
    result._motion_segment()
    result.origin=result.pose[:2]
    result.direction=(1.,0.)
    result.state='walk'
    return result

class Options(unittest.TestCase):
    def test_six_defaults_and_single_flag_rollback(self):
        opts=options_from_args(parser().parse_args([]))
        self.assertEqual({k:v for k,v in opts.items() if k.startswith('walk_turn')},dict(
            walk_turn=False,walk_turn_gain=.8,walk_turn_max_wz=.35,walk_turn_min_wz=.05,
            walk_turn_limit_deg=25.,walk_turn_slowdown=True))
        self.assertFalse(options_from_args(parser().parse_args(['--no-walk-turn']))['walk_turn'])
        self.assertEqual(forward_navigation_options(parser().parse_args([])),[])

    def test_all_parameters_parent_child_roundtrip(self):
        args=parser().parse_args(['--walk-guard','--walk-turn','--walk-turn-gain','1.2','--walk-turn-max-wz','.2',
            '--walk-turn-min-wz','.03','--walk-turn-limit-deg','20','--no-walk-turn-slowdown'])
        child=parser().parse_args(forward_navigation_options(args))
        self.assertEqual(options_from_args(args),options_from_args(child))
        self.assertTrue(motion_config(options_from_args(child)).walk_turn)

    def test_requires_guard_and_alignment_below_limit(self):
        for argv in (['--walk-turn'],['--walk-turn','--walk-guard','--walk-turn-limit-deg','4']):
            with self.assertRaises(ValueError):options_from_args(parser().parse_args(argv))

    def test_parameter_validation_finite_ranges_and_booleans(self):
        for values in (dict(walk_turn_gain=-.1),dict(walk_turn_gain=3.1),dict(walk_turn_gain=float('nan')),
            dict(walk_turn_max_wz=1.1),dict(walk_turn_max_wz=0),dict(walk_turn_max_wz=float('inf')),
            dict(walk_turn_min_wz=-1),dict(walk_turn_min_wz=.4),dict(walk_turn_limit_deg=0),
            dict(walk_turn_limit_deg=90),dict(walk_turn='false'),dict(walk_turn_slowdown=1),dict(walk_turn_gain=True)):
            with self.subTest(values=values),self.assertRaises(ValueError):MotionPolicy(**values)
        MotionPolicy(walk_turn_gain=0,walk_turn_min_wz=0)

    def test_actual_controller_wz_cap_enforced(self):
        nav=controller(False)
        nav.active=False
        nav.wz_max=.2
        with self.assertRaises(ValueError):nav.configure_motion(MotionPolicy(walk_turn=True))
        nav.configure_motion(MotionPolicy(walk_turn=True,walk_turn_max_wz=.2))

class Behavior(unittest.TestCase):
    def test_T1_disabled_keeps_exact_zero_angular_output_for_many_angles(self):
        for angle in (-14,-2,0,2,14):
            nav=controller(False,angle=angle)
            command=nav.tick(10.)
            self.assertEqual(struct.pack('!dd',*command),struct.pack('!dd',.5,0.))

    def test_proportional_sign_slowdown_and_no_lateral_motion(self):
        for angle in (-10,10):
            nav=controller(angle=angle)
            v,w=nav.tick(10.)
            self.assertAlmostEqual(w,.8*math.radians(angle))
            self.assertAlmostEqual(v,.5*(1.-abs(angle)/25.))
            self.assertEqual(len((v,w)),2)

    def test_deadzone_is_zero_instead_of_minimum_floor(self):
        nav=controller(angle=2)
        self.assertEqual(nav.tick(10.)[1],0.)
        nav=controller(angle=math.degrees(.05/.8))
        self.assertAlmostEqual(nav.tick(10.)[1],.05)

    def test_yaw_rate_cap_and_slowdown_floor(self):
        nav=controller(angle=24,walk_turn_gain=3.,walk_turn_max_wz=.2)
        self.assertEqual(nav.tick(10.),(.2,.2))
        nav=controller(angle=-24,walk_turn_gain=3.,walk_turn_max_wz=.2)
        self.assertEqual(nav.tick(10.),(.2,-.2))

    def test_slowdown_can_be_disabled(self):
        nav=controller(angle=20,walk_turn_slowdown=False)
        self.assertEqual(nav.tick(10.)[0],.5)

    def test_heading_inside_limit_does_not_fight_old_15_degree_guard(self):
        nav=controller(angle=20)
        for i in range(50):
            now=10+i*.02
            nav.pose_time=nav.map_time=now
            command=nav.tick(now)
            self.assertGreater(command[0],0)
            self.assertEqual(nav.state,'walk')
        self.assertEqual(nav.walk_guard.align_count,0)

    def test_T3_excess_heading_immediately_zero_without_waiting_for_persistence(self):
        for angle in (25.01,60,-60,179.9):
            nav=controller(angle=angle)
            self.assertEqual(nav.tick(10.),(0.,0.))
            self.assertEqual(nav.state,'guard_before_align')
            self.assertEqual(nav.walk_guard.align_count,1)

    def test_exact_limit_is_included(self):
        nav=controller(angle=25)
        self.assertGreater(nav.tick(10.)[0],0)
        self.assertEqual(nav.state,'walk')

    def test_last_30cm_latches_straight_until_next_segment(self):
        nav=controller(angle=20,near=True)
        nav.pose=(1.75,0.,-math.radians(20))
        self.assertEqual(nav.tick(10.),(.5,0.))
        self.assertTrue(nav.near_stg_latched)
        nav.pose=(1.60,0.,-math.radians(20))
        self.assertEqual(nav.tick(10.),(.5,0.))

    def test_near_heading_limit_stops_instead_of_violating_no_turn_contract(self):
        nav=controller(angle=60,near=True)
        nav.pose=(1.75,0.,-math.radians(60))
        self.assertEqual(nav.tick(10.),(0.,0.))
        self.assertFalse(nav.active)
        self.assertEqual(nav.reason,'walk_turn_heading_limit_near_stg')

    def test_T4_pose_interrupt_same_reason_and_zero_at_existing_300ms_limit(self):
        for enabled in (False,True):
            nav=controller(enabled)
            self.assertEqual(nav.tick(10.5),(0.,0.))
            self.assertEqual(nav.paused,'Waiting for pose')

    def test_map_stale_zero_not_relaxed(self):
        nav=controller()
        nav.pose_time=11.1
        self.assertEqual(nav.tick(11.1),(0.,0.))
        self.assertEqual(nav.paused,'Waiting for map update')

    def test_passage_blocked_still_stops(self):
        nav=controller()
        nav.clear=lambda *a:False
        self.assertEqual(nav.tick(10.),(0.,0.))
        self.assertEqual(nav.state,'obstacle')
        self.assertEqual(nav.until,12.)

    def test_progress_deadline_not_relaxed(self):
        nav=controller()
        nav.tick(10.)
        nav.pose_time=nav.map_time=18.
        self.assertEqual(nav.tick(18.),(0.,0.))
        self.assertEqual(nav.state,'guard_replan_settle')
        self.assertEqual(nav.walk_guard.replan_count,1)

    def test_T5_ideal_kinematic_convergence_without_deadzone(self):
        nav=controller(walk_turn_min_wz=0)
        errors=[]
        for i in range(80):
            now=10+i*.02
            nav.pose_time=nav.map_time=now
            errors.append(abs(nav.walk_guard.error(nav.pose,nav.stg)[1]))
            v,w=nav.tick(now)
            self.assertLessEqual(abs(w),.35)
            x,y,yaw=nav.pose
            nav.pose=(x+v*math.cos(yaw)*.02,y+v*math.sin(yaw)*.02,yaw+w*.02)
        self.assertTrue(all(b<=a+1e-10 for a,b in zip(errors,errors[1:])))
        self.assertLess(errors[-1],errors[0])

    def test_disabled_emits_no_walk_turn_events(self):
        nav=controller(False)
        nav.observe_walk_turn_command(10.,nav.tick(10.))
        self.assertFalse(nav.walk_turn_events)

    def test_recording_10hz_has_actual_command_pose_stg_and_state(self):
        nav=controller()
        for i in range(50):
            now=10+i*.02
            nav.pose_time=nav.map_time=now
            nav.observe_walk_turn_command(now,nav.tick(now))
        self.assertEqual(len(nav.walk_turn_events),10)
        for event in nav.walk_turn_events:
            self.assertEqual(event['state'],'walk')
            self.assertEqual(event['pose'],nav.pose)
            self.assertEqual(event['stg'],nav.stg)
            self.assertAlmostEqual(event['w'],.8*math.radians(10))
        self.assertAlmostEqual(nav.walk_turn_status()['last_err_deg'],10.)

    def test_state_transition_logs_zero_even_inside_100ms(self):
        nav=controller()
        nav.observe_walk_turn_command(10.,nav.tick(10.))
        nav.stop('test')
        nav.observe_walk_turn_command(10.01,(0.,0.))
        self.assertEqual(len(nav.walk_turn_events),2)
        self.assertEqual(nav.walk_turn_events[-1]['state'],'idle')
        self.assertEqual(nav.walk_turn_events[-1]['w'],0.)

    def test_same_state_stop_command_is_logged_without_waiting_100ms(self):
        nav=controller()
        nav.observe_walk_turn_command(10.,nav.tick(10.))
        nav.observe_walk_turn_command(10.01,(0.,0.))
        self.assertEqual(len(nav.walk_turn_events),2)
        self.assertEqual(nav.walk_turn_events[-1]['v'],0.)
        self.assertEqual(nav.walk_turn_events[-1]['w'],0.)

    def test_logging_queue_bounded_and_loss_visible(self):
        nav=controller()
        for i in range(80):nav.observe_walk_turn_command(10.+i*.11,(.2,.1))
        self.assertEqual(len(nav.walk_turn_events),64)
        self.assertEqual(nav.walk_turn_status()['walk_turn_events_dropped'],16)

    def test_T6_fine_commands_independent_of_walk_turn(self):
        commands=[]
        for enabled in (False,True):
            nav=PosNav(lambda a,b:None,lambda *a:True,lambda g:dict(pre=None),walk_guard=WalkGuardConfig())
            nav.configure_motion(MotionPolicy(walk_turn=enabled))
            nav.pose=(0.,0.,.04)
            nav.pose_time=nav.map_time=10.
            nav.active=True
            nav.state='fine_approach'
            nav.final_goal=(.8,0.,0.)
            nav.goal=(.8,0.)
            nav.position_direction=(1.,0.)
            nav.position_origin=(0.,0.)
            nav.position_passed=False
            commands.append(nav.tick(10.))
        self.assertEqual(struct.pack('!ddd',*commands[0]),struct.pack('!ddd',*commands[1]))

if __name__=='__main__':unittest.main()
