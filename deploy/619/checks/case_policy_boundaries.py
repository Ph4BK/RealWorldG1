"""Actual route, FMM and fine entries. Freeze existing exemption semantics."""
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock
import numpy as np
from skimage.morphology import binary_dilation,disk

TASK=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(TASK/'tools'))
from g1_navigation_node import NavigationNode
from posnav_fmm.planner import plan_snapshot
from posnav_fmm.visibility import line_is_collision_free
from g1_motion_policy import PLANNING_INFLATION_KEY,STOP_INFLATION_KEY,GOAL_EXEMPTION_ATTR,GOAL_CARVE_RADIUS_CELLS
from test_short_navigation import final


class PolicyBoundaries(unittest.TestCase):
    def fixture(self,offset=None):
        n=NavigationNode.__new__(NavigationNode);n.origin=(0.,0.);n.resolution=.05
        n.occupancy=np.zeros((80,80),dtype=bool)
        self.start=(1.025,1.025);self.goal=(2.025,1.025,0.)
        if offset is not None:n.occupancy[20+offset,40]=True
        n.free=~binary_dilation(n.occupancy,disk(7));n.stop_free=~binary_dilation(n.occupancy,disk(2))
        n.require_start_free=Mock();n.control=final(1.,pose=(*self.start,0.),goal=self.goal)
        n.control.stop_clear=lambda a,b:line_is_collision_free(n.cell(a),n.cell(b),n.stop_free)
        setattr(n.control,GOAL_EXEMPTION_ATTR,True)
        return n

    def plan(self,n,allow):
        return plan_snapshot(n.occupancy,n.origin,n.resolution,self.start,self.goal[:2],
            inflation_cells=2,allow_goal_in_inflation=allow,direct_goal_range=2.)

    def test_free_goal_agrees_at_three_entries(self):
        n=self.fixture();self.assertIsNotNone(n.navigation_route(self.goal)['pre'])
        p=self.plan(n,True);self.assertTrue(p.traversible[p.goal_rc]);self.assertTrue(n.control._goal_clear())

    def test_planning_only_inflation_does_not_veto_stop_free_final_goal(self):
        n=self.fixture(6);cell=tuple(n.cell(self.goal[:2]))
        self.assertFalse(n.free[cell]);self.assertTrue(n.stop_free[cell])
        self.assertIsNotNone(n.navigation_route(self.goal)['pre'])
        self.assertTrue(self.plan(n,True).traversible[cell]);self.assertTrue(n.control._goal_clear())

    def test_occupied_goal_remains_a_documented_disagreement_with_exemption(self):
        n=self.fixture(0);route=n.navigation_route(self.goal)
        self.assertIn('occupied',route['reason']);self.assertIsNone(route['pre'])
        self.assertTrue(self.plan(n,True).traversible[20,40])
        self.assertFalse(n.control._goal_clear())
        self.assertTrue(n.occupancy[20,40]);self.assertFalse(n.stop_free[20,40])

    def test_stop_inflation_boundary_remains_documented_disagreement(self):
        n=self.fixture(2);self.assertFalse(n.occupancy[20,40]);self.assertFalse(n.stop_free[20,40])
        self.assertIn('occupied',n.navigation_route(self.goal)['reason'])
        self.assertTrue(self.plan(n,True).traversible[20,40]);self.assertFalse(n.control._goal_clear())

    def test_no_exemption_still_rejects_stop_occupied_goal(self):
        for offset in (0,2):
            n=self.fixture(offset)
            with self.assertRaisesRegex(ValueError,'Goal is occupied'):self.plan(n,False)

    def test_goal_carve_radius_is_unchanged_and_does_not_mutate_input(self):
        n=self.fixture(0);old=n.occupancy.copy();p=self.plan(n,True)
        self.assertEqual(GOAL_CARVE_RADIUS_CELLS,3)
        self.assertTrue(np.array_equal(old,n.occupancy))
        self.assertTrue(p.traversible[20,40])

    def test_names_match_existing_runtime_keys(self):
        self.assertEqual((PLANNING_INFLATION_KEY,STOP_INFLATION_KEY,GOAL_EXEMPTION_ATTR),
            ('fmm_inflation_cells','fmm_stop_inflation_cells','allow_goal_in_inflation'))

    def test_snapshot_preserves_reviewed_runtime_radius(self):
        import json
        path = TASK/'maps/619_go2base_goalclear_20261210/runtime_live_bev.yaml'
        self.assertEqual(json.loads(path.read_text(encoding='utf-8'))['update_radius_m'],2.0)


if __name__=='__main__':unittest.main()
