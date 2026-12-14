import json

import pytest

from ridgeback_leader_follow.crowd_runner import main
from ridgeback_leader_follow.simulation_performance import DriveOptions


def test_realistic_noise_turns_on_d455_depth_and_odometry_drift():
    assert (DriveOptions().depth_fidelity, DriveOptions().odom_noise) == ('ideal', 0.)
    noisy = DriveOptions(real_time_factor=1., sensor_noise='realistic')
    assert (noisy.depth_fidelity, noisy.odom_noise) == ('d455', 1.)
    with pytest.raises(ValueError):
        DriveOptions(sensor_noise='loud')


@pytest.mark.parametrize('argv', [
    ['--backend', 'isaac', '--sensor-noise', 'realistic'],                 # not driving
    ['--backend', 'gz', '--drive', '--sensor-noise', 'realistic'],        # Isaac only
])
def test_sensor_noise_needs_a_driving_isaac_run(argv):
    with pytest.raises(SystemExit):
        main(argv)


def test_pacing_records_the_speed_a_run_achieved(tmp_path):
    from ridgeback_leader_follow.crowd_isaac import write_pacing
    record = write_pacing(tmp_path, 40., 50., DriveOptions(real_time_factor=1., sensor_noise='realistic'))
    assert record == json.loads((tmp_path / 'pacing.json').read_text())
    assert record['requested_real_time_factor'] == 1.
    assert record['achieved_real_time_factor'] == .8          # the render could not keep up
    assert record['sensor_noise'] == 'realistic'
