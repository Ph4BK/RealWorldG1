"""Read the 619 navigation logs on the host. Does not initialize ROS or contact Docker."""
import argparse
import json
from pathlib import Path
import subprocess


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session', type=Path, nargs='?', help='path to one UTC session directory')
    parser.add_argument('-f', '--follow', action='store_true', help='follow navigation.log on Linux')
    args = parser.parse_args()
    folder = args.session
    if folder is None:
        root = Path.home()/'g1_posnav/RealWorldG1/posnav_experiments'
        folder = max((d for d in root.glob('????????T??????Z') if (d/'session.json').is_file()),
                     key=lambda d:d.name, default=None)
        if folder is None:
            parser.error(f'No recorded sessions under {root}. Check --record-experiment or specify a directory.')
        print('Latest recorded session; not proof that the process is running.')
    print('Session:', folder.resolve(), flush=True)
    for result in sorted(folder.glob('trials/trial_*/result.json')):
        data = json.loads(result.read_text(encoding='utf-8-sig'))
        counts = {k:data.get(k) for k in ('outcome', 'reason', 'obstacle_waits', 'obstacle_replans',
                  'obstacle_checks_failed_by_layer', 'planning_by_trigger', 'obstacle_log_error')}
        print(result.parent.name, json.dumps(counts, ensure_ascii=False), flush=True)
    log = folder/'component_logs/navigation.log'
    if not log.is_file():
        parser.error(f'No navigation log at {log}. Check the session or experiment recording.')
    if args.follow:
        print('Following this session only. Reopen after a LiveBEV restart. Ctrl+C stops viewing.', flush=True)
        try:
            return subprocess.call(['tail', '-n', '50', '-F', '--', str(log)])
        except KeyboardInterrupt:
            return 0
    seen = False
    for path in (log.with_suffix('.log.1'), log):
        if path.is_file():
            with path.open(encoding='utf-8', errors='replace') as stream:
                for line in stream:
                    if any(tag in line for tag in ('[OBSTACLE]', '[REPLAN]', '[RESUME]', 'Obstacle mode:')):
                        seen |= '[OBSTACLE]' in line
                        print(line.rstrip())
    if not seen:
        print('No obstacle trace found. Older builds, log rotation or incomplete records can cause this.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
