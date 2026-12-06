"""x:=/y:=/yaw:= reach the Isaac runner's --spawn intact, for every evaluation start pose; no Kit.

The runner command is taken from the real backend launch description, its substitutions are
performed as launch performs them, and the resulting argv is parsed by isaac_runner.parse_args.
Pilot 2026-12-06 (final-eval-isaac-pilots-r2): '--spawn' followed by a separate '-0.2098,...'
made argparse read the value as an option, the runner exited with code 2 and the stack never
started; every start pose with a negative x was affected.
"""
import csv
import importlib.util
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
LAUNCH = ROOT / 'src/ridgeback_autonomy_isaac/launch/backend.launch.py'
RUNNER = ROOT / 'src/ridgeback_autonomy_isaac/sim/isaac/isaac_runner.py'
START_POSES = [ROOT / 'tools/final_evaluation/protocol/start_poses_isaac_room_a.csv',
               ROOT / 'tools/final_evaluation/protocol/start_poses_isaac_room_b.csv']


def _load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _evaluation_poses():
    poses = []
    for path in START_POSES:
        for row in csv.DictReader(open(path)):
            if row['accepted'] == '1':
                poses.append((f'{path.stem}[{row["start_index"]}]', row['x'], row['y'], row['yaw_rad']))
    return poses


EDGE_POSES = [  # sign and zero combinations, as strings exactly as run_eval_mission.sh forwards them
    ('zeros', '0.0', '0.0', '0.0'),
    ('integer zeros', '0', '0', '0'),
    ('negative zero', '-0.0', '-0.0', '-0.0'),
    ('all negative', '-0.2146', '-0.1605', '-1.1396'),
    ('negative x only', '-0.0485', '0.0037', '2.7195'),
    ('negative y only', '0.2113', '-0.0967', '1.9862'),
    ('negative yaw only', '0.2254', '0.0194', '-0.9224'),
    ('-pi', '-3.141592653589793', '-1e-3', '-3.141592653589793'),
    ('large', '-13.5', '-7.25', '3.141592653589793'),
]


def _walk(entity):
    yield entity
    for sub in entity.describe_sub_entities():
        yield from _walk(sub)
    for _, subs in entity.describe_conditional_sub_entities():
        for sub in subs:
            yield from _walk(sub)


@pytest.fixture(scope='module')
def runner_argv():
    launch = pytest.importorskip('launch')
    from launch.actions import DeclareLaunchArgument, ExecuteProcess
    from launch.utilities import perform_substitutions
    pytest.importorskip('ridgeback_common')
    try:
        description = _load(LAUNCH, 'isaac_backend_launch').generate_launch_description()
    except Exception as exc:  # package share directories need a sourced workspace
        pytest.skip(f'backend launch description unavailable: {exc}')
    entities = list(_walk(description))
    declared = [e for e in entities if isinstance(e, DeclareLaunchArgument)]
    process = [e for e in entities if isinstance(e, ExecuteProcess) and e.name is not None
               and perform_substitutions(launch.LaunchContext(), e.name) == 'isaac_runner']
    assert len(process) == 1, 'exactly one isaac_runner process in the backend launch'

    def argv(x, y, yaw):
        context = launch.LaunchContext()
        for arg in declared:
            if arg.default_value is not None:
                context.launch_configurations[arg.name] = perform_substitutions(context, arg.default_value)
        context.launch_configurations.update({'x': x, 'y': y, 'yaw': yaw})
        cmd = [perform_substitutions(context, part) for part in process[0].cmd]
        assert cmd[1].endswith('isaac_runner.py')
        return cmd[2:]
    return argv


@pytest.fixture(scope='module')
def parse():
    pytest.importorskip('ridgeback_common')
    runner = _load(RUNNER, 'isaac_runner_under_test')

    def parse(argv):
        saved = sys.argv
        sys.argv = ['isaac_runner.py', *argv]
        try:
            return runner.parse_args()
        finally:
            sys.argv = saved
    return parse


@pytest.mark.parametrize('label,x,y,yaw', _evaluation_poses() + EDGE_POSES,
                         ids=[p[0] for p in _evaluation_poses() + EDGE_POSES])
def test_start_pose_reaches_the_runner(runner_argv, parse, label, x, y, yaw):
    argv = runner_argv(x, y, yaw)
    assert f'--spawn={x},{y},{yaw}' in argv, 'one --spawn=... token, never a separate value'
    args = parse(argv)
    # the runner's own conversion (isaac_runner.run)
    got = tuple(float(v) for v in args.spawn.split(','))
    assert got == (float(x), float(y), float(yaw))
    assert all(math.isfinite(v) for v in got)


def test_evaluation_poses_cover_negative_values():
    poses = _evaluation_poses()
    assert len(poses) == 10
    assert any(p[1].startswith('-') for p in poses), 'the defect needs a negative x to show'
    assert any(p[3].startswith('-') for p in poses)


def test_separate_value_form_is_what_failed(parse):
    """Documents the defect: argparse refuses '--spawn' '-0.2098,...' (SystemExit 2)."""
    with pytest.raises(SystemExit):
        parse(['--spawn', '-0.2098,-0.0908,1.5552'])
    assert parse(['--spawn=-0.2098,-0.0908,1.5552']).spawn == '-0.2098,-0.0908,1.5552'


def test_spawn_launch_arguments_default_to_zero():
    text = LAUNCH.read_text()
    for name in ('x', 'y', 'yaw'):
        assert f"DeclareLaunchArgument('{name}', default_value='0.0'" in text
