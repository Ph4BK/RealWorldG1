"""r3 profile selection, fail-closed mismatches, readonly audit and real CLI preview."""
import copy
from contextlib import redirect_stdout
import hashlib
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from unittest import TestCase
from unittest.mock import Mock, patch

import g1_619
import ros_steps

HERE = Path(__file__).resolve().parent

def cfg(stack='near_ground'):
    return g1_619.load_config(HERE/'g1_619_config.json', stack)

class ProfileTests(TestCase):
    def test_three_distinct_profiles_and_explicit_pending(self):
        stock, near, clear = [cfg(s) for s in g1_619.STACKS]
        self.assertTrue(stock['expected_near_ground'])
        self.assertFalse(near['expected_near_ground'])
        self.assertFalse(clear['expected_near_ground'])
        self.assertEqual(g1_619.load_config(HERE/'g1_619_config.json')['stack'],'near_ground_goalclear')
        for value in (stock,near,clear):
            self.assertTrue(value['field_verification'].startswith('pending'))
            self.assertIn('repo:tools/g1_motion_policy.py',value['expected_files'])
        self.assertNotEqual(stock['expected_files']['repo:tools/g1_observation_filter.py'],near['expected_files']['repo:tools/g1_observation_filter.py'])
        changed = [key for key in near['expected_files'] if near['expected_files'][key] != clear['expected_files'][key]]
        self.assertEqual(set(changed), {
            'map:bev_occupancy.npz', 'repo:tools/g1_final_approach.py',
            'repo:tools/g1_motion_policy.py', 'repo:tools/g1_navigation_core.py',
            'repo:tools/g1_navigation_options.py'})
        self.assertIn('--walk-lateral',g1_619.launch_args(clear))
        self.assertIn('--walk-turn',g1_619.launch_args(clear))
        self.assertIn('619_go2base_goalclear_20261210',clear['map_dir'])

    def test_required_hashes_cannot_be_deleted_or_empty(self):
        for name in ('repo:tools/g1_motion_policy.py','map:map.pcd','repo:tools/posnav_fmm/planner.py',None):
            value = cfg()
            if name is None:
                value['expected_files'] = {}
            else:
                value['expected_files'].pop(name)
            with self.subTest(name=name),self.assertRaises(ValueError):
                ros_steps.validate_profile(value)

    def test_map_binary_raw_and_text_lf_contract(self):
        value = cfg()
        self.assertEqual(value['expected_files']['map:map.pcd']['mode'],'raw')
        self.assertEqual(value['expected_files']['map:bev_occupancy.npz']['mode'],'raw')
        for name in ('map:map.pcd','map:bev_occupancy.npz','repo:tools/g1_motion_policy.py'):
            other = copy.deepcopy(value)
            other['expected_files'][name]['mode'] = 'lf' if other['expected_files'][name]['mode']=='raw' else 'raw'
            with self.assertRaises(ValueError):
                ros_steps.validate_profile(other)
        with tempfile.TemporaryDirectory() as d:
            for name in ('map.pcd','grid.npz','source.py'):
                p = Path(d)/name
                p.write_bytes(b'a\r\nb')
                expected = b'a\nb' if name.endswith('.py') else b'a\r\nb'
                self.assertEqual(ros_steps.file_sha(p),hashlib.sha256(expected).hexdigest())

    def test_parent_filter_extra_array_and_stock_negative_flag(self):
        for stack, extra, expected in (('near_ground',['--near-ground-filter'],True),
                ('near_ground_goalclear',['--near-ground-filter'],True),('stock',['--no-near-ground-filter'],False)):
            value = cfg(stack)
            value.update(live_bev_extra_args=extra,expected_near_ground=expected)
            ros_steps.validate_profile(value)
            self.assertEqual(g1_619.launch_args(value)[-1],extra[0])
            bev = dict(obstacle_mode='dynamic',dynamic_obstacles_used=True,
                navigation_options=dict(walk_lateral=False,walk_guard=True,near_stg_no_realign=True,coarse_turn_profile=True,stg_clearance_m=.4),
                observation_filters=dict(near_ground=expected))
            self.assertEqual(ros_steps.backend_problem(bev,bev,value),'')
            bev['observation_filters']['near_ground'] = not expected
            self.assertTrue(ros_steps.backend_problem(bev,bev,value))

    def test_extra_string_shell_mode_or_conflicting_flags_rejected(self):
        for extra in ('--near-ground-filter',['--obstacle-mode','static_test'],[';echo bad'],
                      ['--no-near-ground-filter'],['--near-ground-filter','--near-ground-filter']):
            value = cfg()
            value['live_bev_extra_args'] = extra
            with self.subTest(extra=extra),self.assertRaises(ValueError):
                ros_steps.validate_profile(value)

    def test_compat_launcher_uses_old_modules_and_explicit_original_v3_flags(self):
        args = g1_619.launch_args(cfg())
        self.assertTrue(args[1].endswith('/tools/run_live_bev.sh'))
        for flag in ('--walk-guard','--near-stg-no-realign','--coarse-turn-profile','--fmm-stop-inflation-cells','--allow-goal-in-inflation'):
            self.assertIn(flag,args)
        self.assertEqual(args[args.index('--obstacle-mode')+1],'dynamic')
        self.assertNotIn('repo:tools/run_619_navigation.sh',cfg()['expected_files'])

    def test_mount_longest_prefix_original_and_repo_clear_map(self):
        mounts = [dict(Source='/home/unitree/g1_posnav',Destination='/workspace',Type='bind',RW=True),
                  dict(Source='/srv/619maps',Destination='/workspace/maps',Type='bind',RW=False)]
        self.assertEqual(g1_619.mount_mapping(mounts,cfg()['map_dir'])['host_path'],'/srv/619maps/619_go2base')
        self.assertEqual(g1_619.mount_mapping(mounts,cfg('near_ground_goalclear')['map_dir'])['host_path'],
            '/home/unitree/g1_posnav/RealWorldG1/maps/619_go2base_goalclear_20261210')
        with self.assertRaises(ValueError):
            g1_619.mount_mapping(mounts,'/unmounted/map')

    def test_readonly_check_never_starts_or_sources_ros_even_on_hash_mismatch(self):
        flow = g1_619.Workflow(cfg())
        mounts = dict(running=True,network='host',mounts=[dict(Source='/host',Destination='/workspace',Type='bind',RW=True)])
        flow.docker = Mock(side_effect=[json.dumps(mounts),json.dumps(dict(matched_reference=False,files=[dict(name='g1_motion_policy',matched=False)]))])
        with tempfile.TemporaryDirectory() as d,redirect_stdout(io.StringIO()):
            report = Path(d)/'audit.json'
            with self.assertRaisesRegex(ValueError,'does not match'):
                flow.check(report)
            self.assertFalse(json.loads(report.read_text())['matched_reference'])
        self.assertEqual(flow.docker.call_count,2)
        self.assertEqual(flow.docker.call_args_list[1].args[:2],('exec','-i'))
        self.assertNotIn('bash',flow.docker.call_args_list[1].args)
        self.assertTrue(all(call.args[0] in ('inspect','exec') for call in flow.docker.call_args_list))

    def test_readonly_check_never_overwrites_report(self):
        flow = g1_619.Workflow(cfg())
        flow.inspect_mounts = Mock(return_value={})
        flow.docker = Mock(return_value=json.dumps(dict(matched_reference=True)))
        with tempfile.TemporaryDirectory() as d,redirect_stdout(io.StringIO()):
            report = Path(d)/'audit.json'
            report.write_bytes(b'old')
            with self.assertRaises(FileExistsError):
                flow.check(report)
            self.assertEqual(report.read_bytes(),b'old')

    def test_tools_audit_collects_actual_raw_lf_and_refuses_missing_or_added(self):
        value = cfg()
        with tempfile.TemporaryDirectory() as d:
            repo = Path(d)/'repo'
            (repo/'tools').mkdir(parents=True)
            policy = repo/'tools/g1_motion_policy.py'
            policy.write_bytes(b'policy\r\n')
            (repo/'tools/unknown.py').write_bytes(b'unknown')
            value.update(repo=str(repo),map_dir=str(Path(d)/'map'),config_file=str(Path(d)/'map/runtime_live_bev.yaml'))
            with patch.object(ros_steps,'validate_profile'):
                audit = ros_steps.asset_audit(value)
            self.assertFalse(audit['matched_reference'])
            self.assertEqual(audit['unexpected_python_files'],['tools/unknown.py'])
            row = next(r for r in audit['full_tools_inventory'] if r['path'].endswith('g1_motion_policy.py'))
            self.assertNotEqual(row['sha256_raw'],row['sha256_lf'])
            self.assertFalse(audit['automatic_trust_update'])
            self.assertEqual(policy.read_bytes(),b'policy\r\n')

    def test_running_source_checks_include_motion_policy_and_all_three_fmm_files(self):
        value = cfg()
        hashes = {name:value['expected_files']['repo:tools/'+name]['sha256'] for name in ros_steps.STARTUP_SOURCES}
        status = dict(runtime_parameters=dict(startup_source_sha256_lf=hashes))
        self.assertEqual(ros_steps.running_source_problem(value,status,status),'')
        for name in ('g1_motion_policy.py','posnav_fmm/planner.py','posnav_fmm/visibility.py','posnav_fmm/fmm_planner.py'):
            other = copy.deepcopy(status)
            del other['runtime_parameters']['startup_source_sha256_lf'][name]
            self.assertIn(name,ros_steps.running_source_problem(value,status,other))

    def test_different_running_map_never_reused(self):
        with tempfile.TemporaryDirectory() as d:
            proc = Path(d)/'123'
            proc.mkdir()
            args = ['python3','/repo/tools/live_bev_node.py','--map-dir',cfg()['map_dir'],'--config',cfg()['config_file']]
            (proc/'cmdline').write_bytes(('\0'.join(args)+'\0').encode())
            self.assertEqual(ros_steps.process_map_problem(cfg(),Path(d)),'')
            self.assertIn('--map-dir',ros_steps.process_map_problem(cfg('near_ground_goalclear'),Path(d)))

    def test_all_stacks_actual_preview_and_audits_without_docker(self):
        for stack in g1_619.STACKS:
            for operation in (['up'],['check'],['smoke'],['localize','0','0','0'],['goal','1','0','90','--operator-confirmed']):
                with self.subTest(stack=stack,operation=operation),redirect_stdout(io.StringIO()), \
                        patch.object(subprocess,'run',side_effect=AssertionError('process')), \
                        patch.object(subprocess,'Popen',side_effect=AssertionError('process')):
                    g1_619.main(['--stack',stack,'--preview']+operation)

    def test_stop_remains_independent_of_asset_audit(self):
        from types import SimpleNamespace
        ros = Mock()
        trigger = SimpleNamespace(Request=Mock())
        client = ros.create_node.return_value.create_client.return_value
        future = client.call_async.return_value
        future.done.return_value = True
        future.result.return_value = SimpleNamespace(success=True)
        modules = {'rclpy':ros,'std_srvs':Mock(),'std_srvs.srv':SimpleNamespace(Trigger=trigger)}
        with patch.dict(sys.modules,modules),redirect_stdout(io.StringIO()), \
             patch.object(ros_steps,'assets',side_effect=AssertionError('must not verify map to stop')):
            ros_steps.main(['stop',json.dumps(cfg())])
        ros.init.assert_called_once_with()
        client.call_async.assert_called_once_with(trigger.Request.return_value)
        ros.shutdown.assert_called_once_with()
