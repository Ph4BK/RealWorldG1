"""Real ROS message types, recorder and publish->flush order; no ROS initialization."""
from collections import deque
import json
from pathlib import Path
import sys,tempfile,time,unittest
from types import SimpleNamespace
from unittest.mock import Mock,patch
TASK=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(TASK/'tools'))
from g1_navigation_node import NavigationNode
from experiment_recorder import TrialRecorder
import test_near_heading
from test_wiring import parsed_parent
import live_bev_node
from g1_navigation_options import options_from_args

class NearWiring(unittest.TestCase):
    def test_published_zero_precedes_same_frame_guard_recording(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);start=time.monotonic()
            (root/'session.json').write_text(json.dumps(dict(session_id='local-p1-4',monotonic_origin=start)),encoding='utf-8')
            recorder=TrialRecorder(root,{})
            n=NavigationNode.__new__(NavigationNode);nav=test_near_heading.NearHeading().near(y=.31)
            nav.pose_time=nav.map_time=start;nav.pose_source_stamp_ns=45678
            nav.final_events=deque();nav.recorder=SimpleNamespace(completed=deque(),abort=Mock())
            n.control=nav;n.experiment=recorder;n.recording_error=n.error_log=None
            n.record_grid=n.record_grid_metadata=None;n.commands=Mock();order=[]
            n.commands.publish.side_effect=lambda m:order.append(('publish',json.loads(m.parameter)['velocity']))
            original=recorder.event
            def event(name,**data):order.append(('event',name));return original(name,**data)
            recorder.event=event
            try:
                out=nav.tick(start)
                with patch('g1_navigation_node.time.monotonic',return_value=start):n.send(out)
                n.flush_recordings()
            finally:self.assertTrue(recorder.close())
            self.assertEqual(order[0],('publish',[0.,0.,0.]))
            rows=[json.loads(s) for s in (root/'events.jsonl').read_text(encoding='utf-8').splitlines()]
            row=next(r for r in rows if r['event']=='near_stg_guard_triggered')
            self.assertEqual(row['source_stamp_ns'],45678);self.assertEqual(row['pose'],list(nav.pose))
            self.assertEqual(row['axis'],[1.,0.]);self.assertEqual(row['lateral_limit_m'],.3)
            self.assertAlmostEqual(row['lateral_m'],.31)

    def test_actual_parent_forwards_nondefault_lateral_limit_to_child(self):
        args=parsed_parent(['--walk-guard','--walk-turn','--record-experiment','--near-stg-lateral-limit-m','.4'])
        command=live_bev_node.navigation_command(TASK,args)
        import g1_navigation_node,argparse
        original=argparse.ArgumentParser.parse_args
        class Parsed(Exception):pass
        def capture(p,*a,**kw):raise Parsed(original(p,*a,**kw))
        with patch.object(argparse.ArgumentParser,'parse_args',capture),patch.object(sys,'argv',command[1:]),patch('rclpy.init',side_effect=AssertionError('No ROS initialization')):
            try:g1_navigation_node.main()
            except Parsed as exc:child=exc.args[0]
        self.assertEqual(options_from_args(args),options_from_args(child))
        self.assertEqual(child.near_stg_lateral_limit_m,.4)

    def test_actual_status_has_two_references_and_saved_trigger(self):
        from test_short_navigation import final
        n=NavigationNode.__new__(NavigationNode);n.control=final(.5)
        n.obstacle_mode='dynamic';n.navigation_map_topic='/g1/bev/task';n.navigation_options={}
        n.runtime_parameters=lambda:{};n.task_map_identity=n.last_stg_selection=None
        n.control_pose_status={};n.start_status=lambda:{};n.last_status=None
        n.experiment=None;n.status=Mock();n.publish_status()
        value=json.loads(n.status.publish.call_args.args[0].data)
        geometry=value['motion_diagnostics']['walk_geometry']
        self.assertIn('point_error_deg',geometry);self.assertIn('axis_error_deg',geometry)
        self.assertEqual(geometry['lateral_limit_m'],.3)
        self.assertIn('last_near_stg_guard',value['motion_diagnostics'])

if __name__=='__main__':unittest.main()
