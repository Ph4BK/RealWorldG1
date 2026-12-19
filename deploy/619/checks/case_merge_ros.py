"""Actual field route/recorder/node methods, with no ROS initialization or DDS."""
import json
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import Mock
import numpy as np

TASK=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(TASK/'tools'))
from g1_navigation_node import NavigationNode
from experiment_recorder import TrialRecorder
from test_short_navigation import final


class FieldWiring(unittest.TestCase):
    def route_node(self):
        n=NavigationNode.__new__(NavigationNode);n.control=final(2.)
        n.free=n.stop_free=np.ones((120,120),dtype=bool)
        n.origin=(-2.,-2.);n.resolution=.05;n.require_start_free=Mock()
        return n

    def test_field_left_offset_and_fallback_three_levels_and_none(self):
        n=self.route_node();n.DEMO_PRE_LATERAL_M=.1;goal=(2.,0.,0.)
        for distance in (1.,.6,.4):
            route=n.navigation_route(goal)
            self.assertEqual(route['pre'],(2.-distance,.1))
            n.stop_free[tuple(n.cell(route['pre']))]=False
        route=n.navigation_route(goal)
        self.assertIsNone(route['pre']);self.assertIn('No usable pre',route['reason'])

    def test_pre_left_is_relative_to_goal_yaw(self):
        n=self.route_node()
        self.assertEqual(n.DEMO_PRE_LATERAL_M, 0.)
        n.DEMO_PRE_LATERAL_M=.1
        pre=n.navigation_route((2.,1.,np.pi/2))['pre']
        self.assertAlmostEqual(pre[0],1.9);self.assertAlmostEqual(pre[1],0.)

    def test_short_request_bypasses_all_pre_candidates_but_checks_goal_and_start(self):
        n=self.route_node();n.control.active=False
        # Would be occupied pre; short request must not select a fallback either.
        for d in (1.,.6,.4):n.stop_free[tuple(n.cell((.6-d,.1)))]=False
        out=n.navigation_route((.6,0.,0.))
        self.assertIsNone(out['pre']);self.assertIn('Short-distance',out['reason'])
        n.require_start_free.assert_called_once()

    def test_field_recorder_duplicate_session_keyword_does_not_crash(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            (root/'session.json').write_text(json.dumps(dict(session_id='local-merge-fixture',monotonic_origin=time.monotonic())),encoding='utf-8')
            recorder=TrialRecorder(root,{})
            try:recorder.event('duplicate_metadata_fixture',session_id='from-existing-payload',seq=12)
            finally:self.assertTrue(recorder.close())
            rows=[json.loads(line) for line in (root/'events.jsonl').read_text(encoding='utf-8').splitlines()]
            row=next(r for r in rows if r['event']=='duplicate_metadata_fixture')
            self.assertEqual(row['session_id'],'from-existing-payload')


if __name__=='__main__':unittest.main()
