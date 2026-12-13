"""Actual PosNav planning/collision entries, not a stand-alone geometry imitation."""
import argparse
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

TASK=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(TASK/'tools'))
from g1_final_approach import PosNav,forward_rollout
from g1_motion_policy import MotionPolicy
from g1_navigation_options import add_navigation_options,options_from_args,forward_navigation_options
from g1_walk_guard import WalkGuardConfig


def controller(points=None,lookahead=2.,age_limit=10.,now=0.):
    n=PosNav(Mock(return_value=SimpleNamespace(stg_xy=(4.,0.),final_stg=False,
        rollout_xy=points if points is not None else [(0.,0.),(1.,0.),(2.,0.),(4.,0.)])),
        Mock(return_value=True),lambda g:dict(pre=None,reason='test'),walk_guard=WalkGuardConfig())
    n.configure_motion(MotionPolicy(stop_lookahead_m=lookahead,stop_rollout_max_age_s=age_limit))
    n.pose=(0.,0.,0.);n.pose_time=n.map_time=now;n.start((5.,0.,0.),now)
    n.fine_now=now;n.stg=tuple(n._plan_stg(n.pose[:2],n.goal));n._motion_segment()
    return n


class StopPath(unittest.TestCase):
    def test_return_path_does_not_consume_forward_budget(self):
        for points in ([(0.,0.),(1.,0.),(2.,0.),(4.,0.)],[(1.,0.),(0.,0.),(1.,0.),(2.,0.)]):
            n=controller(points);calls=[]
            n.stop_clear=lambda a,b:calls.append((a,b)) or not(min(a[0],b[0])<=2.<=max(a[0],b[0]))
            self.assertFalse(n.passage_clear((1.,0.),n.stg))
            self.assertTrue(all(b[0]>a[0] for a,b in calls))
            self.assertEqual(n.stop_path_status()['mode'],'forward_rollout')

    def test_parameter_changes_the_checked_forward_distance(self):
        for limit,clear in ((.5,True),(1.,False),(2.,False)):
            n=controller(lookahead=limit)
            n.stop_clear=lambda a,b:not(min(a[0],b[0])<=2.<=max(a[0],b[0]))
            self.assertEqual(n.passage_clear((1.,0.),n.stg),clear)

    def test_endpoint_included_and_no_short_segment_skipped(self):
        n=controller([(0.,0.),(1.,0.),(1.,0.),(1.2,0.),(3.,0.)],lookahead=.2)
        calls=[];n.stop_clear=lambda a,b:calls.append((a,b)) or False
        self.assertFalse(n.passage_clear((1.,0.),n.stg))
        self.assertAlmostEqual(calls[-1][1][0],1.2)

    def test_expired_path_falls_back_to_full_stg_not_lookahead_prefix(self):
        n=controller(lookahead=.1);n.fine_now=10.01
        n.stop_clear=Mock(return_value=False)
        self.assertFalse(n.passage_clear((1.,0.),n.stg))
        n.stop_clear.assert_called_once_with((1.,0.),(4.,0.))
        self.assertEqual(n.stop_path_status()['reason'],'rollout_expired')

    def test_expiry_boundary_is_inclusive(self):
        n=controller();n.fine_now=10.;n.stop_clear=Mock(return_value=True)
        n.passage_clear((1.,0.),n.stg)
        self.assertEqual(n.stop_path_status()['mode'],'forward_rollout')

    def test_stg_change_falls_back_and_logs_once_not_at_50hz(self):
        n=controller();n.stg=(3.,1.);n.stop_clear=Mock(return_value=True)
        for _ in range(50):n.passage_clear((1.,0.),n.stg)
        events=[d for e,d in n.final_events if e=='stop_rollout_fallback']
        self.assertEqual(len(events),1);self.assertEqual(events[0]['reason'],'stg_changed')
        n.stop_clear.assert_called_with((1.,0.),(3.,1.))

    def test_new_goal_invalidates_previous_snapshot(self):
        n=controller();n.goal=(6.,0.);n.stop_clear=Mock(return_value=True)
        n.passage_clear((1.,0.),n.stg)
        self.assertEqual(n.stop_path_status()['reason'],'goal_changed')

    def test_failed_plan_does_not_leave_old_geometry_usable(self):
        n=controller();n.plan_callback.side_effect=ValueError('synthetic planning failure')
        with self.assertRaises(ValueError):n._plan_stg((1.,0.),n.goal)
        n.stop_clear=Mock(return_value=True);n.passage_clear((1.,0.),n.stg)
        self.assertEqual(n.stop_path_status()['reason'],'missing_rollout')

    def test_plan_refresh_replaces_time_and_rollout(self):
        n=controller();n.fine_now=50.
        n.plan_callback.return_value=SimpleNamespace(stg_xy=(5.,0.),final_stg=True,rollout_xy=[(1.,0.),(5.,0.)])
        n.stg=tuple(n._plan_stg((1.,0.),n.goal));n._motion_segment()
        n.stop_clear=Mock(return_value=True);n.passage_clear((1.,0.),n.stg)
        self.assertEqual(n.stop_path_status()['mode'],'forward_rollout')
        self.assertEqual(n.stop_path_status()['rollout_age_s'],0.)

    def test_missing_time_or_backward_clock_has_explainable_full_fallback(self):
        for value,reason in ((None,'missing_rollout_time'),(-1.,'invalid_rollout_time')):
            n=controller();n.fine_now=value;n.stop_clear=Mock(return_value=True)
            n.passage_clear((1.,0.),n.stg)
            self.assertEqual(n.stop_path_status()['reason'],reason)

    def test_loop_behind_or_nonmonotonic_forward_rollout_does_not_shortcut(self):
        for points in ([(0.,0.),(2.,0.),(0.,1.),(4.,0.)],[(0.,0.),(3.,0.),(2.,0.),(4.,0.)]):
            n=controller(points);n.stop_clear=Mock(return_value=False)
            self.assertFalse(n.passage_clear((1.,0.),n.stg))
            n.stop_clear.assert_called_once_with((1.,0.),(4.,0.))

    def test_invalid_and_empty_forward_geometry_uses_full_line(self):
        for points in ([],[(math.nan,0.),(4.,0.)],[(0.,0.),(.5,0.)]):
            n=controller(points);n.stop_clear=Mock(return_value=False)
            self.assertFalse(n.passage_clear((1.,0.),n.stg))
            n.stop_clear.assert_called_once_with((1.,0.),(4.,0.))

    def test_current_map_callback_is_used_for_each_call(self):
        n=controller();state=[True];n.stop_clear=lambda a,b:state[0]
        self.assertTrue(n.passage_clear((1.,0.),n.stg));state[0]=False
        self.assertFalse(n.passage_clear((1.,0.),n.stg))

    def test_fallback_without_stop_callback_checks_infinite_full_line(self):
        n=controller();n.fine_now=20.;n.clear=Mock(return_value=False)
        self.assertFalse(n.passage_clear((1.,0.),n.stg))
        n.clear.assert_called_once_with((1.,0.),(4.,0.),math.inf)

    def test_final_approach_still_checks_full_pose_to_final_goal(self):
        n=controller();n._start_fine('fixture');n.stop_clear=Mock(return_value=False)
        n.allow_goal_in_inflation=True
        self.assertFalse(n._goal_clear())
        n.stop_clear.assert_called_once_with((0.,0.),(5.,0.))

    def test_lookahead_and_age_parent_child_roundtrip(self):
        p=argparse.ArgumentParser();add_navigation_options(p)
        a=p.parse_args(['--stop-lookahead-m','1.25','--stop-rollout-max-age-s','5'])
        b=p.parse_args(forward_navigation_options(a))
        self.assertEqual(options_from_args(a),options_from_args(b))

    def test_new_parameter_invalid_values_fail_closed(self):
        for values in (dict(stop_lookahead_m=0),dict(stop_rollout_max_age_s=-1),
                       dict(stop_lookahead_m=math.nan),dict(stop_rollout_max_age_s=math.inf)):
            with self.assertRaises(ValueError):MotionPolicy(**values)


if __name__=='__main__':unittest.main()
