import argparse
import importlib.util
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from g1_navigation_core import Navigation, velocity_xyz
from g1_walk_guard import WalkGuardConfig
from g1_motion_policy import MotionPolicy
from g1_navigation_options import add_navigation_options, options_from_args, forward_navigation_options
from g1_walk_lateral import trajectory


def controller(enabled=True, cls=Navigation):
    c=cls(lambda *_:(3.,0.),lambda *_:True,walk_guard=WalkGuardConfig())
    c.configure_motion(MotionPolicy(walk_turn=True,near_stg_no_realign=True,walk_lateral=enabled))
    c.pose=(0.,0.,0.);c.pose_time=c.map_time=1.
    c.start((10.,0.),1.);c.stg=(3.,0.);c._motion_segment();c._aligned_motion_axis()
    c.origin=(0.,0.);c.direction=(1.,0.);c.state='walk'
    return c


def sample(c,t,y=-.2,yaw=0.):
    c.pose=((t-1)*.4,y,yaw);c.pose_time=c.map_time=t
    c.pose_source_stamp_ns=1000000000+round(t*1e9)


class IntegrationTests(unittest.TestCase):
    def test_flag_default_off_and_forwarded(self):
        parser=argparse.ArgumentParser();add_navigation_options(parser)
        self.assertFalse(options_from_args(parser.parse_args([]))['walk_lateral'])
        args=parser.parse_args(['--walk-guard','--walk-lateral'])
        self.assertTrue(options_from_args(args)['walk_lateral'])
        self.assertIn('--walk-lateral',forward_navigation_options(args))
        self.assertFalse(parser.parse_args(['--walk-lateral','--no-walk-lateral']) if False else
                         parser.parse_args(['--no-walk-lateral']).walk_lateral)

    def test_switch_off_matches_actual_robot_baseline(self):
        spec=importlib.util.spec_from_file_location('robot_baseline_core',ROOT/'tests/baselines/619_pre_lateral/g1_navigation_core.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        old,new=controller(False,module.Navigation),controller(False)
        for i in range(60):
            t=1+i*.02
            sample(old,t,y=-.08);sample(new,t,y=-.08)
            self.assertEqual(old.walk(t),new.walk(t))

    def test_right_error_corrects_left_and_keeps_navigation_wz(self):
        old,new=controller(False),controller(True)
        for i in range(51):
            t=1+i*.02;sample(old,t);sample(new,t)
            a,b=velocity_xyz(old.walk(t)),velocity_xyz(new.walk(t))
            self.assertEqual(a[2],b[2])
            self.assertLessEqual(math.hypot(*b[:2]),.5+1e-12)
            self.assertLessEqual(abs(b[1]),.15+1e-12)
        self.assertGreater(b[1],.14)

    def test_left_error_corrects_right(self):
        c=controller()
        for i in range(51):
            t=1+i*.02;sample(c,t,y=.2);v=velocity_xyz(c.walk(t))
        self.assertLess(v[1],-.14)

    def test_stale_input_stops_without_slew(self):
        c=controller();sample(c,1);c.walk(1)
        self.assertEqual(velocity_xyz(c.walk(1.4)),(0.,0.,0.))

    def test_last_thirty_cm_and_fine_do_not_add_lateral(self):
        for state,x in [('walk',2.8),('fine_position',1.)]:
            c=controller();sample(c,1);c.pose=(x,-.1,0.);c.state=state
            self.assertEqual(c._walk_lateral_command(1,(.2,.1)),(.2,.1))

    def test_large_heading_and_short_step_do_not_add_lateral(self):
        for close,yaw in [(True,0.),(False,math.pi/2)]:
            c=controller();sample(c,1,yaw=yaw);c.close_stg=close
            self.assertEqual(c._walk_lateral_command(1,(.2,.1)),(.2,.1))

    def test_combined_sideways_trajectory_is_checked(self):
        c=controller();c.stop_clear=lambda *_:True
        c.clear=lambda a,b,limit:b[1]<-.17
        for i in range(51):
            t=1+i*.02;sample(c,t)
            v=c.walk(t)
            if c.state=='obstacle':break
        self.assertEqual(c.state,'obstacle')
        self.assertEqual(velocity_xyz(v),(0.,0.,0.))
        self.assertTrue(c.walk_lateral_diagnostics['blocked'])

    def test_new_stg_resets_feedback(self):
        c=controller();sample(c,1);c.walk(1)
        c.stg=(4.,1.);c._motion_segment()
        self.assertIsNone(c.walk_lateral_feedback.key)

    def test_clock_regression_and_missing_stamp_stop(self):
        for stamp in [None,1]:
            c=controller();sample(c,1);c.walk(1)
            sample(c,1.02);c.pose_source_stamp_ns=stamp
            self.assertEqual(velocity_xyz(c.walk(1.02)),(0.,0.,0.))
            self.assertEqual(c.reason,'walk_lateral_invalid_input')

    def test_actual_twist_curve_includes_vy(self):
        end=list(trajectory((0.,0.,0.),(.5,.15,.2),.5))[-1][1]
        self.assertAlmostEqual(end[0],.5*math.sin(.1)/.2-.15*(1-math.cos(.1))/.2)
        self.assertAlmostEqual(end[1],.5*(1-math.cos(.1))/.2+.15*math.sin(.1)/.2)

    def test_invalid_parameters_refused(self):
        for values in [dict(walk_lateral_max_vy=.151),dict(walk_lateral_gain=2.),dict(walk_lateral_slew=.31)]:
            with self.assertRaises(ValueError):MotionPolicy(**values)

    def test_all_cli_profiles_accept_complete_inventory(self):
        sys.path.insert(0,str(ROOT.parent/'g1_cli_r3'))
        from g1_619 import load_config, launch_args
        for stack in ('stock','near_ground','near_ground_goalclear'):
            config=load_config(ROOT.parent/'g1_cli_r3/g1_619_config.json',stack)
            self.assertIn('repo:tools/g1_walk_lateral.py',config['expected_files'])
        config=load_config(ROOT.parent/'g1_cli_r3/g1_619_config.json')
        config['live_bev_extra_args']=[s for s in config['live_bev_extra_args'] if s!='--walk-lateral']
        self.assertNotIn('--walk-lateral',launch_args(config))
        config['live_bev_extra_args'].append('--walk-lateral')
        self.assertIn('--walk-lateral',launch_args(config))


if __name__=='__main__':unittest.main()
