"""WSL ROS message/import/recorder wiring; no ROS init, node constructor or DDS."""
import argparse
from collections import deque
from contextlib import redirect_stderr
import io
import json
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch

TASK=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(TASK/'tools'))
from test_walk_turn import controller
from g1_navigation_options import options_from_args
from g1_navigation_node import NavigationNode
from g1_final_approach import PosNav
from g1_motion_policy import MotionPolicy
from g1_walk_guard import WalkGuardConfig
from experiment_recorder import TrialRecorder
import live_bev_node

def parsed_parent(argv):
    original=argparse.ArgumentParser.parse_args
    class Parsed(Exception):pass
    def capture(p,*a,**kw):raise Parsed(original(p,*a,**kw))
    with patch.object(argparse.ArgumentParser,'parse_args',capture),patch.object(sys,'argv',['live_bev_node.py']+argv):
        try:live_bev_node.main()
        except Parsed as exc:return exc.args[0]
    raise AssertionError('Actual parent parser not reached')

class Wiring(unittest.TestCase):
    def test_real_parent_to_child_command_has_all_six_options(self):
        args=parsed_parent(['--walk-guard','--walk-turn','--record-experiment','--walk-turn-gain','1.1',
            '--walk-turn-max-wz','.2','--walk-turn-min-wz','.01','--walk-turn-limit-deg','20',
            '--no-walk-turn-slowdown'])
        command=live_bev_node.navigation_command(TASK,args)
        original=argparse.ArgumentParser.parse_args
        class Parsed(Exception):pass
        def capture(p,*a,**kw):raise Parsed(original(p,*a,**kw))
        import g1_navigation_node
        with patch.object(argparse.ArgumentParser,'parse_args',capture),patch.object(sys,'argv',command[1:]), \
             patch('rclpy.init',side_effect=AssertionError('No ROS initialization')):
            try:g1_navigation_node.main()
            except Parsed as exc:child=exc.args[0]
        self.assertEqual(options_from_args(args),options_from_args(child))

    def test_parent_refuses_enabled_without_recorder_before_side_effects(self):
        with patch.object(sys,'argv',['live_bev_node.py','--walk-guard','--walk-turn']),redirect_stderr(io.StringIO()), \
             patch('rclpy.init') as init,patch.object(Path,'mkdir') as mkdir:
            with self.assertRaises(SystemExit) as exc:live_bev_node.main()
        self.assertEqual(exc.exception.code,2)
        init.assert_not_called()
        mkdir.assert_not_called()

    def test_direct_node_refuses_unrecorded_feature_before_ros_node_creation(self):
        with patch('rclpy.node.Node.__init__',side_effect=AssertionError('Must fail earlier')):
            with self.assertRaisesRegex(ValueError,'requires experiment recording'):
                NavigationNode('unused.yaml',walk_guard=True,walk_turn=True)

    def test_actual_7105_publication_then_real_async_recorder_10hz(self):
        with tempfile.TemporaryDirectory() as d:
            start=time.monotonic()
            root=Path(d)
            (root/'session.json').write_text(json.dumps(dict(session_id='local-synthetic-only',monotonic_origin=start)))
            recorder=TrialRecorder(root,{})
            try:
                nav=controller()
                nav.final_events=deque()
                nav.recorder=SimpleNamespace(completed=deque())
                node=NavigationNode.__new__(NavigationNode)
                node.control=nav
                node.experiment=recorder
                node.recording_error=node.error_log=None
                node.record_grid=node.record_grid_metadata=None
                order=[]
                node.commands=Mock()
                node.commands.publish.side_effect=lambda message:order.append(('publish',message))
                original=recorder.event
                def event(name,**data):
                    order.append(('event',name))
                    return original(name,**data)
                recorder.event=event
                for i in range(50):
                    now=start+i*.02
                    nav.pose_time=nav.map_time=now
                    command=nav.tick(now)
                    with patch('g1_navigation_node.time.monotonic',return_value=now):
                        node.send(command)
                    node.flush_recordings()
                self.assertEqual(node.commands.publish.call_count,50)
                for call in node.commands.publish.call_args_list:
                    request=call.args[0]
                    self.assertEqual(request.header.identity.api_id,7105)
                    v=json.loads(request.parameter)['velocity']
                    self.assertEqual(v[1],0.)
                    self.assertLessEqual(abs(v[2]),.35)
                self.assertEqual(order[0][0],'publish')
                self.assertEqual(sum(row==('event','walk_turn') for row in order),10)
            finally:
                self.assertTrue(recorder.close())
            events=[json.loads(line) for line in (root/'events.jsonl').read_text().splitlines()]
            walking=[e for e in events if e['event']=='walk_turn']
            self.assertEqual(len(walking),10)
            self.assertEqual(walking[0]['state'],'walk')
            self.assertTrue(walking[0]['applied'])
            self.assertEqual(walking[0]['vy'],0.)

    def test_real_status_contains_enabled_err_and_actual_wz(self):
        nav=PosNav(lambda *a:None,lambda *a:True,lambda g:dict(pre=None,reason='test'),walk_guard=WalkGuardConfig())
        nav.configure_motion(MotionPolicy(walk_turn=True))
        node=NavigationNode.__new__(NavigationNode)
        node.control=nav
        node.obstacle_mode='dynamic'
        node.navigation_map_topic='/g1/bev/task'
        node.navigation_options={}
        node.runtime_parameters=lambda:{}
        node.task_map_identity=node.last_stg_selection=None
        node.control_pose_status=dict(valid=False)
        node.start_status=lambda:{}
        node.last_status=None
        node.experiment=None
        node.status=Mock()
        node.publish_status()
        status=json.loads(node.status.publish.call_args.args[0].data)
        self.assertTrue(status['walk_turn_enabled'])
        self.assertIn('last_err_deg',status)
        self.assertIn('last_wz',status)

if __name__=='__main__':unittest.main()
