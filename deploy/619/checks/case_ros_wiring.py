"""Real ROS message types and entry methods; publishers/handles are local fakes."""
import argparse
from collections import deque
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
TASK=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(TASK/'tools'))
from g1_navigation_node import NavigationNode
from g1_action_server import NavigationAction, Run
from g1_navigation_options import options_from_args
from g1_navigation_core import REASON_TEXT, REASON_ALIASES, reason_message
from test_short_navigation import final, tick


class Wiring(unittest.TestCase):
    def node(self,reason,pose_fresh=True):
        n=SimpleNamespace(control=final(),experiment=None,pose_source_stamp=None)
        n.control.active=False;n.control.reason=reason
        n.control.pose_time=time.monotonic() if pose_fresh else -100.
        return n

    def result(self,reason,run_reason='',fresh=True,cancel=False):
        a=NavigationAction.__new__(NavigationAction)
        a.node=self.node(reason,fresh);a.transform=(0.,0.,0.)
        handle=Mock();handle.is_cancel_requested=cancel
        future=Mock();future.done.return_value=False
        a.current=Run(handle,future,time.monotonic(),(.5,0.,0.),reason=run_reason)
        a.update()
        return future.set_result.call_args.args[0],handle

    def test_action_unknown_reason_raw_string_reaches_real_result(self):
        msg='Navigation stopped: 测试异常 / unique detail'
        out,handle=self.result(msg)
        self.assertEqual(out.reason,msg);self.assertFalse(out.success)
        handle.abort.assert_called_once()

    def test_action_all_enumerated_failures_and_aliases_survive(self):
        for value in set(REASON_TEXT)|set(REASON_ALIASES):
            if value in ('no_pose','pose_stale'):continue
            out,_=self.result(value)
            self.assertEqual(out.reason,REASON_ALIASES.get(value,value))
            self.assertFalse(out.success)

    def test_result_arrival_timeout_cancel_and_stale_precedence_preserved(self):
        out,handle=self.result('Final approach completed')
        self.assertTrue(out.success);self.assertEqual(out.reason,'arrived');handle.succeed.assert_called_once()
        for reason in ('cancelled','timeout'):
            out,_=self.result('Unknown detail',run_reason=reason)
            self.assertEqual(out.reason,reason);self.assertFalse(out.success)
        out,_=self.result('unknown failure',fresh=False)
        self.assertEqual(out.reason,'pose_stale')

    def test_real_route_checks_start_then_skips_pre_on_six_tenths_boundary(self):
        n=NavigationNode.__new__(NavigationNode)
        n.control=final(.6);n.free=n.stop_free=np.ones((80,80),dtype=bool)
        n.control.active=False
        n.origin=(-2.,-2.);n.resolution=.05
        n.require_start_free=Mock()
        for d,short in ((.6,True),(.600001,False)):
            out=n.navigation_route((d,0.,0.))
            self.assertEqual(out['pre'] is None,short)
        self.assertEqual(n.require_start_free.call_count,2)

    def test_long_request_refresh_does_not_switch_at_six_tenths(self):
        n=NavigationNode.__new__(NavigationNode);n.control=final(2.)
        n.control.pose=(1.45,0.,0.)
        n.free=n.stop_free=np.ones((100,100),dtype=bool)
        n.origin=(-2.,-2.);n.resolution=.05;n.require_start_free=Mock()
        out=n.navigation_route((2.,0.,0.))
        self.assertEqual(out['pre'],(1.,0.))  # The deployed preset disables the lateral pre offset.

    def test_occupied_goal_is_not_excused_by_short_request(self):
        n=NavigationNode.__new__(NavigationNode)
        n.control=final(.5);n.free=n.stop_free=np.ones((80,80),dtype=bool)
        n.origin=(-2.,-2.);n.resolution=.05;n.require_start_free=Mock()
        n.free[tuple(n.cell((.5,0.)))]=False
        out=n.navigation_route((.5,0.,0.))
        self.assertIsNone(out['pre']);self.assertIn('occupied',out['reason'])

    def test_start_rejection_is_not_bypassed(self):
        n=NavigationNode.__new__(NavigationNode);n.control=final(.5)
        n.require_start_free=Mock(side_effect=ValueError('start_in_obstacle'))
        with self.assertRaisesRegex(ValueError,'start_in_obstacle'):n.navigation_route((.5,0.,0.))

    def test_actual_status_has_human_text_and_raw_failure(self):
        n=NavigationNode.__new__(NavigationNode);n.control=final(.5)
        n.control.reason='close_stg_turn_timeout'
        n.obstacle_mode='dynamic';n.navigation_map_topic='/local_map';n.navigation_options={}
        n.runtime_parameters=Mock(return_value={});n.task_map_identity=None;n.last_stg_selection=None
        n.control_pose_status={};n.start_status=Mock(return_value={});n.last_status=None
        n.experiment=None;n.status=Mock()
        n.publish_status()
        value=json.loads(n.status.publish.call_args.args[0].data)
        self.assertEqual(value['reason'],'close_stg_turn_timeout')
        self.assertEqual(value['controller_reason'],'close_stg_turn_timeout')
        self.assertEqual(value['message'],reason_message('close_stg_turn_timeout'))
        self.assertEqual(value['short_direct_range_m'],.6)

    def test_actual_send_short_turn_and_walk_7105(self):
        n=NavigationNode.__new__(NavigationNode);n.control=final(.5,177.)
        n.experiment=None;n.commands=Mock()
        tick(n.control,0.)
        n.send(tick(n.control,.1))
        tick(n.control,.2,(0.,0.,0.))
        for i in range(3,14):tick(n.control,i*.1)
        n.send(tick(n.control,1.4))
        first,last=[c.args[0] for c in n.commands.publish.call_args_list]
        self.assertEqual(first.header.identity.api_id,7105)
        turn=json.loads(first.parameter)['velocity'];walk=json.loads(last.parameter)['velocity']
        self.assertEqual(turn[:2],[0.,0.]);self.assertGreater(turn[2],0.)
        self.assertEqual(walk,[.15,0.,0.])

    def test_real_parent_child_cli_new_fields(self):
        import live_bev_node
        import g1_navigation_node
        original=argparse.ArgumentParser.parse_args
        class Parsed(Exception):pass
        def capture(parser,*a,**kw):raise Parsed(original(parser,*a,**kw))
        with patch.object(argparse.ArgumentParser,'parse_args',capture),patch.object(sys,'argv',
            ['live_bev_node.py','--close-stg-distance','.75','--close-stg-attempts','2']):
            try:live_bev_node.main()
            except Parsed as exc:parent=exc.args[0]
        command=live_bev_node.navigation_command(TASK,parent)
        with patch.object(argparse.ArgumentParser,'parse_args',capture),patch.object(sys,'argv',command[1:]), \
             patch('rclpy.init',side_effect=AssertionError('No ROS initialization')):
            try:g1_navigation_node.main()
            except Parsed as exc:child=exc.args[0]
        self.assertEqual(options_from_args(parent),options_from_args(child))


if __name__=='__main__':unittest.main()
