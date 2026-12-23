"""Materialize the isolated 619 source profile locally. Never contact a robot."""
import argparse
import hashlib
import json
from pathlib import Path, PurePosixPath
import tempfile

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
PROFILE = 'near_ground_goalclear'
MAP = 'maps/619_go2base_goalclear_20261210'


def relative(name):
    path = PurePosixPath(name)
    if (not path.parts or path.is_absolute() or '..' in path.parts
            or '\\' in name or ':' in name or str(path) != name):
        raise ValueError(f'Unsafe input path: {name}')
    return path


def checked(source, digest, mode='lf'):
    data = source.read_bytes()
    if mode == 'lf':
        data = data.replace(b'\r\n', b'\n')
    elif mode != 'raw':
        raise ValueError(f'Unknown digest mode: {mode}')
    if hashlib.sha256(data).hexdigest() != digest:
        raise ValueError(f'SHA-256 mismatch: {source}')
    return data


def inputs():
    """Only take reviewed files. Do not copy caches, logs or arbitrary local tools."""
    pins = json.loads((HERE/'sources.json').read_text(encoding='utf-8'))
    cli = {relative(k): checked(HERE/'g1_cli_r3'/relative(k), v)
           for k, v in pins['cli'].items()}
    cfg = json.loads(cli[PurePosixPath('g1_619_config.json')])
    profile = cfg['profiles'][PROFILE]
    if cfg['default_stack'] != PROFILE or profile['map_dir'] != cfg['repo']+'/'+MAP:
        raise ValueError('Unexpected default profile or map')
    files = {}

    def add(name, source, digest, mode='lf'):
        target = relative(name)
        if target in files:
            raise ValueError(f'Duplicate path: {target}')
        files[target] = checked(source, digest, mode)

    for name, spec in profile['expected_files'].items():
        area, key = name.split(':', 1)
        path = relative(key)
        dest = {'repo': key, 'map': MAP+'/'+key}[area]
        source = HERE/'overrides'/relative(dest)
        if dest == 'tests/test_near_ground_filter.py':
            source = HERE/'checks/case_near_ground_filter.py'
        elif not source.is_file():
            source = (REPO if area == 'repo' else REPO/'maps/619_go2base')/path
        add(dest, source, spec['sha256'], spec['mode'])

    inventory = {str(f) for f in files if f.parts[0] == 'tools' and f.suffix == '.py'}
    if len(files) != 56 or inventory != set(profile['inventory_names']):
        raise ValueError('Incomplete 619 profile')
    for key, digest in pins['support'].items():
        source = HERE/'overrides'/relative(key)
        add(key, source if source.is_file() else REPO/relative(key), digest)
    for key, digest in pins['checks'].items():
        add('tests/test_'+key[5:], HERE/'checks'/relative(key), digest)
    for key, digest in pins['baselines'].items():
        add('tests/baselines/619_pre_lateral/'+key, HERE/'checks/baselines'/relative(key), digest)
    for key, digest in pins['cli_checks'].items():
        cli[relative('test_'+key[5:])] = checked(HERE/'checks/cli'/relative(key), digest)
    return {'RealWorldG1': files, 'g1_cli_r3': cli}


def add_obstacle_logs(parts):
    """Patch only a disposable copy of the four pinned inputs, before creating output."""
    import subprocess

    folder = HERE/'obstacle_logs'
    pins = json.loads((folder/'sources.json').read_text(encoding='utf-8'))
    patch = checked(folder/'logging.patch', pins['logging.patch'])
    edits = ('RealWorldG1/tools/experiment_recorder.py', 'RealWorldG1/tools/g1_navigation_node.py',
             'g1_cli_r3/g1_619_config.json', 'g1_cli_r3/test_r3.py')
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        for name in edits:
            area, key = name.split('/', 1)
            path = work/name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(parts[area][relative(key)])
        subprocess.run(['git', 'apply', '--whitespace=error', '-'], input=patch, cwd=work, check=True)
        for name in edits:
            area, key = name.split('/', 1)
            parts[area][relative(key)] = checked(work/name, pins[name])

    for name, source in (
        ('RealWorldG1/tests/test_obstacle_logging.py', 'case_obstacle_logging.py'),
        ('g1_cli_r3/test_watch_obstacles.py', 'case_watch_obstacles.py'),
        ('g1_cli_r3/watch_obstacles.py', 'watch_obstacles.py'),
    ):
        area, key = name.split('/', 1)
        if relative(key) in parts[area]:
            raise ValueError(f'Duplicate path: {name}')
        parts[area][relative(key)] = checked(folder/source, pins[name])

    cfg = json.loads(parts['g1_cli_r3'][relative('g1_619_config.json')])
    entries = cfg['profiles'][PROFILE]['expected_files']
    for key, spec in entries.items():
        area, path = key.split(':', 1)
        if area == 'map':
            path = MAP+'/'+path
        if hashlib.sha256(parts['RealWorldG1'][relative(path)]).hexdigest() != spec['sha256']:
            raise ValueError(f'Logging profile SHA-256 mismatch: {key}')


def assemble(destination, *, obstacle_logs=False):
    parts = inputs()
    if obstacle_logs:
        add_obstacle_logs(parts)
    destination.mkdir(parents=True, exist_ok=False)
    for folder, files in parts.items():
        for key, data in files.items():
            output = destination/folder/key
            output.parent.mkdir(exist_ok=True, parents=True)
            with output.open('xb') as stream:
                stream.write(data)
            if output.suffix == '.sh':
                output.chmod(0o755)
            if output.read_bytes() != data:
                raise IOError(f'Write verification failed: {output}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, help='New directory only. Default: temporary verification.')
    parser.add_argument('--obstacle-logs', action='store_true',
                        help='Build the 619 logging variant from the verified snapshot (requires Git).')
    args = parser.parse_args()
    if args.output is None:
        with tempfile.TemporaryDirectory() as tmp:
            assemble(Path(tmp)/'snapshot', obstacle_logs=args.obstacle_logs)
    else:
        assemble(args.output, obstacle_logs=args.obstacle_logs)
    variant = 'obstacle logs' if args.obstacle_logs else 'field'
    print(f'{PROFILE}: 56/56 {variant} fingerprints verified, offline only')
