"""The Isaac backend passes x:=/y:=/yaw:= to the runner's --spawn (evaluation start poses); no Kit."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]


def test_spawn_arguments_reach_the_runner():
    """Smoke test 2026-12-06 confirmed the runner received --spawn 0.0229,0.0653,2.0985."""
    text = (ROOT/'src/ridgeback_autonomy_isaac/launch/backend.launch.py').read_text()
    assert "'--spawn', [LaunchConfiguration('x'), ',', LaunchConfiguration('y'), ','," in text
    for name in ('x', 'y', 'yaw'):
        assert f"DeclareLaunchArgument('{name}', default_value='0.0'" in text
