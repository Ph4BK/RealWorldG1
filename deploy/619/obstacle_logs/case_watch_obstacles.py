from pathlib import Path
import json
import sys
from unittest.mock import patch

import watch_obstacles


def session(root, name):
    folder = root/'g1_posnav'/'RealWorldG1'/'posnav_experiments'/name
    (folder/'component_logs').mkdir(parents=True)
    (folder/'session.json').write_text('{}')
    (folder/'component_logs'/'navigation.log').write_text('[OBSTACLE] trace ready\n[REPLAN] selected\n')
    return folder


def test_report_older_and_rotated_logs(tmp_path, capsys):
    folder = session(tmp_path, '20261211T091038Z')
    (folder/'component_logs'/'navigation.log.1').write_text('[RESUME] older\n')
    trial = folder/'trials'/'trial_0001'
    trial.mkdir(parents=True)
    (trial/'result.json').write_text(json.dumps(dict(reason='fine_passage_blocked')))
    with patch.object(sys, 'argv', ['watch_obstacles.py', str(folder)]):
        assert watch_obstacles.main() == 0
    text = capsys.readouterr().out
    assert 'fine_passage_blocked' in text and '"obstacle_replans": null' in text
    assert text.index('[RESUME]') < text.index('[OBSTACLE]') < text.index('[REPLAN]')


def test_watch_latest_record_only(tmp_path):
    session(tmp_path, '20261210T091038Z')
    folder = session(tmp_path, '20261211T091038Z')
    with patch.object(Path, 'home', return_value=tmp_path), patch.object(
            sys, 'argv', ['watch_obstacles.py', '--follow']), patch(
            'watch_obstacles.subprocess.call', return_value=0) as called:
        assert watch_obstacles.main() == 0
    called.assert_called_once_with(['tail','-n','50','-F','--',str(folder/'component_logs'/'navigation.log')])
