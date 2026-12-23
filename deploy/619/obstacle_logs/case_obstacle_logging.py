"""Exercise the navigation node with actual messages, a local writer and fake publishers. No DDS."""
import json
import math
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest.mock import Mock, patch

import numpy as np
import pytest

from experiment_recorder import ExperimentSTGRecorder, TrialRecorder
from g1_final_approach import PosNav, FineApproachConfig
from g1_navigation_node import NavigationNode
from g1_navigation_options import checked_options, guard_config, motion_config
from nav_msgs.msg import OccupancyGrid
from posnav_fmm.errors import PlanningRetry


def records(path):
    return [json.loads(row) for row in path.read_text().splitlines()]


def selected(x, y):
    return Obj(stg_xy=(x, y), final_stg=False, reason='fixture', rollout_rc=[
        (20, 20), (int(y/.05), int(x/.05))])


class Trial:
    def __init__(self, root, recording, yaw):
        self.path = root
        root.mkdir()
        (root/'session.json').write_text(json.dumps(dict(session_id='example', monotonic_origin=100.)))
        self.now = 100.
        self.outputs = []
        self.states = []
        self.console = []
        self.order = []
        self.planner = Mock(side_effect=[selected(2.025, 1.025), selected(1.025, 2.025)])
        self.node = n = NavigationNode.__new__(NavigationNode)
        n.cfg = dict(fmm_inflation_cells=7, fmm_stop_inflation_cells=2, fmm_max_stgs=4,
                     fmm_min_step_cells=4, fmm_step_cells=20)
        opts = n.navigation_options = checked_options(walk_guard=True, walk_turn=True,
            walk_lateral=True, fine_entry_align=True, fine_lateral_guard=True)
        n.experiment = TrialRecorder(root, {}) if recording else None
        n.control = PosNav(n.plan, n.clear, n.navigation_route,
            recorder=ExperimentSTGRecorder(n.experiment) if recording else None,
            walk_guard=guard_config(opts),
            fine=FineApproachConfig(fine_entry_align=True, fine_lateral_guard=True))
        n.control.configure_motion(motion_config(opts))
        n.control.pose = (1.025, 1.025, yaw)
        n.error_log = n.recording_error = n.map_stamp = n.start_status_cache = None
        n.last_status = n.control_pose_status = n.post_fine = None
        n.allow_goal_in_inflation = True
        n.action = Mock()
        n.obstacle_mode = 'dynamic'
        n.navigation_map_topic = '/g1/bev/task'
        n.status = Mock()
        n.commands = Obj(publish=self.send)
        n.get_logger = lambda: Obj(info=self.log)
        n.stg_display = Mock()
        n.get_clock = lambda: Obj(now=lambda:Obj(nanoseconds=int(self.now*1e9)))
        n.refresh_control_pose = n.publish_goal = n.record_post_fine = Mock()
        n.runtime_parameters = lambda: {}
        self.update()

    def log(self, line):
        self.console.append(line)
        self.order.append('log')

    def send(self, request):
        self.outputs.append(request.parameter)
        self.order.append('command')

    def update(self, col=None):
        n = self.node
        n.control.pose_time = self.now
        n.control.pose_source_stamp_ns = n.pose_source_stamp = int(self.now*1e9)
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(n.pose_source_stamp, 10**9)
        msg.info.width, msg.info.height, msg.info.resolution = 140, 80, .05
        grid = np.zeros((80, 140), dtype=np.int8)
        if col is not None:
            grid[20, col] = 100
        msg.data = grid.ravel().tolist()
        with patch('time.monotonic', lambda:self.now):
            n.on_map(msg)
        assert math.isfinite(n.control.map_time)

    def start(self, distance=4.):
        with patch('time.monotonic', lambda:self.now):
            self.node.begin_navigation((1.025+distance, 1.025, 0.))

    def tick(self, t, col=None):
        self.now = 100. + t
        self.update(col)
        self.order.clear()
        with patch('time.monotonic', lambda:self.now), patch('g1_navigation_node.plan_snapshot', self.planner):
            self.node.tick()
        self.states.append(self.node.control.state)
        assert 'log' not in self.order or self.order[0] == 'command'

    def cancel(self):
        with patch('time.monotonic', lambda:self.now):
            self.node.cancel('Stopped by user')

    def finish(self):
        if self.node.control.active:
            self.cancel()
        rec = self.node.experiment
        if rec:
            assert rec.close()
            self.events = records(self.path/'events.jsonl')
            self.trial(1)

    def trial(self, index):
        self.folder = self.path/'trials'/f'trial_{index:04d}'
        self.summary = json.loads((self.folder/'result.json').read_text())
        self.plans = records(self.folder/'planning.jsonl')

    def rows(self, name):
        return [r for r in self.events if r['event'] == name]


@pytest.fixture
def run(tmp_path, request):
    def make(recording=True, yaw=0.):
        case = Trial(tmp_path/str(int(recording)), recording, yaw)
        if case.node.experiment:
            request.addfinalizer(case.node.experiment.close)
        return case
    return make


def coarse(x):
    x.start()
    x.tick(0.)
    x.tick(.02)
    x.tick(.04, 35)
    assert x.states == ['walk_start', 'walk', 'obstacle']
    assert json.loads(x.outputs[-1])['velocity'] == [0., 0., 0.]


@pytest.mark.parametrize('persistent', [False, True])
def test_coarse_replan_vs_resume_and_output_parity(run, persistent):
    x, silent = run(), run(False)
    for case in (x, silent):
        coarse(case)
        case.tick(2.05, 35 if persistent else None)
        if persistent:
            case.tick(2.07, 35)
        case.finish()
    assert x.outputs == silent.outputs and x.states == silent.states
    assert x.summary['obstacle_checks_failed_by_layer'] == dict(planning=0, stop=1+int(persistent))
    assert x.summary['obstacle_checks_failed'] == 1+int(persistent)
    assert x.summary['obstacle_waits'] == 1
    assert x.summary['obstacle_replans'] == int(persistent)
    assert x.summary['planning_attempts'] == x.planner.call_count == 1+int(persistent)
    first = x.rows('passage_blocked')[0]
    assert first['layer'] == 'stop' and first['blocked_rc'] == [20, 33]
    assert first['blocked_xy'] == pytest.approx([1.675, 1.025])
    assert first['cell_kind'] == 'inflated' and first['distance_m'] == pytest.approx(.65)
    with np.load(x.path/first['map_ref']) as snapshot:
        assert snapshot['data'][20, 35] == 100
    end, = x.rows('obstacle_wait_finished')
    assert end['wait_s'] == pytest.approx(2.01)
    assert end['outcome'] == ('replan_requested' if persistent else 'continued')
    assert x.plans[0]['trigger'] == 'initial'
    if persistent:
        r, = x.rows('obstacle_replan_result')
        assert r['outcome'] == 'selected'
        assert x.plans[1]['trigger'] == 'obstacle_persisted'
        assert x.plans[1]['wait_id'] == r['wait_id'] == end['wait_id'] == 1
        assert x.rows('planning_started')[1]['attempt_id'] == r['attempt_id'] == 2
        assert x.plans[1]['selected_stg'] == [1.025, 2.025]
    else:
        assert not x.rows('obstacle_replan_result')
    for case in (x, silent):
        assert any('[OBSTACLE]' in line for line in case.console)
        assert any(('[REPLAN]' if persistent else '[RESUME]') in line for line in case.console)


@pytest.mark.parametrize('entry', [False, True])
def test_fine_wait_is_bounded_and_does_not_replan_or_log_every_tick(run, entry):
    case = run(yaw=math.radians(70) if entry else 0.)
    case.start(.5)
    case.tick(0.)
    for t in (.02, .04, .06, .08, .10, .12, 2.1, 4.2, 6.3):
        case.tick(t, 26)
    case.finish()
    assert case.summary['reason'] == 'fine_passage_blocked'
    assert case.summary['planning_attempts'] == case.summary['obstacle_replans'] == 0
    assert case.summary['obstacle_checks_failed'] == (9 if entry else 4)
    assert case.summary['obstacle_waits'] == 1
    assert len(case.rows('passage_blocked')) == 4
    assert len(case.rows('obstacle_wait_recheck')) == 2
    assert case.rows('obstacle_wait_finished')[0]['outcome'] == 'blocked'
    assert not case.plans and not case.rows('obstacle_replan_result')


@pytest.mark.parametrize('requested', [False, True])
def test_cancel_wait_or_cancel_after_request_does_not_count_an_attempt(run, requested):
    x = run()
    coarse(x)
    if requested:
        x.tick(2.05, 35)
    x.cancel()
    x.now += .1
    x.update()
    x.start()
    x.tick(2.4)
    x.finish()
    end, = x.rows('obstacle_wait_finished')
    assert end['outcome'] == ('replan_requested' if requested else 'interrupted')
    assert x.summary['obstacle_replans'] == 0
    x.trial(2)
    assert x.summary['obstacle_waits'] == x.summary['obstacle_checks_failed'] == 0
    assert x.summary['planning_by_trigger'] == {'initial':1}


def test_planning_layer_rejected_segment_and_retry_separate_from_walk(run):
    x = run()
    x.start()
    x.tick(.01, 35)
    assert x.states[-1] == 'plan_wait'
    x.tick(2.)
    x.finish()
    assert x.summary['obstacle_checks_failed_by_layer'] == dict(planning=1, stop=0)
    assert x.summary['planning_by_trigger'] == {'initial':1, 'stg_blocked':1}
    assert x.summary['obstacle_waits'] == x.summary['obstacle_replans'] == 0
    assert x.rows('passage_blocked')[0]['wait_id'] is None


def test_planner_error_does_not_duplicate_obstacle_trigger(run):
    x = run()
    coarse(x)
    x.tick(2.05, 35)
    x.planner.side_effect = [PlanningRetry('test'), selected(1.025, 2.025)]
    x.tick(2.1, 35)
    x.tick(5.)
    x.finish()
    assert x.summary['obstacle_replans'] == 1
    assert [r['trigger'] for r in x.plans] == ['initial', 'obstacle_persisted', 'planning_retry']
    assert x.rows('obstacle_replan_result')[0]['outcome'] == 'retry'


def test_direct_probe_precedes_first_attempt(run):
    x = run()
    x.start(.5)
    x.tick(.01, 26)
    x.finish()
    probe = x.rows('passage_blocked')[0]
    assert probe['check_source'] == 'direct_probe' and probe['attempt_id'] is None
    assert x.plans[0]['trigger'] == 'initial' and x.summary['obstacle_waits'] == 0
    assert x.summary['obstacle_checks_failed_by_layer'] == {'stop':1, 'planning':1}


def test_repeated_direct_probe_never_belongs_to_previous_attempt(run):
    x = run()
    x.start(.5)
    x.tick(.01, 26)
    x.tick(2., 26)
    x.finish()
    hits = x.rows('passage_blocked')
    probes = [h['attempt_id'] for h in hits if h['check_source'] == 'direct_probe']
    assert probes == [None, None]
    assert [p['attempt_id'] for p in x.plans] == [1, 2]
    assert hits[1]['check_source'] == 'stg_validation' and hits[1]['attempt_id'] == 1


def test_next_segment_is_not_a_replan(run):
    x = run()
    x.start()
    x.tick(0.)
    x.tick(.02)
    x.node.control.pose = (2.025, 1.025, 0.)
    x.tick(.1)
    x.tick(2.6)
    x.tick(2.62)
    x.finish()
    assert x.summary['planning_by_trigger'] == {'initial':1, 'next_stg':1}
    assert x.summary['obstacle_replans'] == 0
    assert not x.rows('passage_blocked')


def test_observation_error_preserves_stop_and_trial_end(run):
    x = run()
    x.start()
    x.tick(0.)
    x.tick(.02)
    with patch.object(x.node.passage_log, '_location', side_effect=RuntimeError('diagnostic error')):
        x.tick(.04, 35)
    assert x.states[-1] == 'obstacle' and json.loads(x.outputs[-1])['velocity'] == [0.,0.,0.]
    x.finish()
    assert x.summary['obstacle_log_error'] == 'diagnostic error'
    assert x.summary['outcome'] == 'cancelled'


def test_real_fmm_replanning(run):
    from g1_navigation_node import plan_snapshot
    x = run()
    x.planner = Mock(wraps=plan_snapshot)
    coarse(x)
    x.tick(2.05, 35)
    x.tick(2.07, 35)
    x.finish()
    assert x.planner.call_count == 2
    assert x.summary['obstacle_replans'] == 1
    assert x.plans[-1]['trigger'] == 'obstacle_persisted'
    assert x.plans[-1]['outcome'] == 'selected'
    assert x.plans[-1]['selected_stg'] != x.plans[0]['selected_stg']


def test_paused_input_keeps_same_wait(run):
    x = run()
    coarse(x)
    x.now = 103.
    with patch('time.monotonic', lambda:x.now):
        x.node.tick()  # stale pose and grid
    assert x.node.control.paused and x.node.control.state == 'obstacle'
    x.tick(3.1)
    x.finish()
    assert x.summary['obstacle_waits'] == 1
    assert x.summary['obstacle_replans'] == 0
    assert x.rows('obstacle_wait_finished')[0]['outcome'] == 'continued'


def test_unstarted_recovery_does_not_count_as_performed(run):
    from posnav_fmm.errors import GoalUnreachable
    x = run()
    x.node.control.recovery = Mock(side_effect=[dict(near_count=1), dict(near_count=0)])
    x.planner.side_effect = [GoalUnreachable('fixture'), selected(2.025, 1.025)]
    x.start()
    x.tick(0.)
    assert x.states[-1] == 'recovery_prepare'
    x.tick(.02)
    x.tick(.04)
    x.finish()
    assert x.summary['planning_by_trigger'] == {'initial':1, 'planning_retry':1}
    assert not x.rows('recovery_started')
