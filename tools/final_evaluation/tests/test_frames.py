import math

import pytest

import frames as fr
from frames import Series, compose, inverse, wrap


def test_wrap_and_compose_inverse_round_trip():
    assert wrap(math.pi) == pytest.approx(-math.pi)
    assert wrap(3 * math.pi + 0.1) == pytest.approx(-math.pi + 0.1)
    a, b = (3.04, -3.58, -2.7925), (0.4, -0.2, 2.9)
    assert compose(inverse(a), compose(a, b)) == pytest.approx(b)
    # wrapping across +-pi: yaw 3.1 + 0.1 must come out near -3.083
    assert compose((0, 0, 3.1), (0, 0, 0.1))[2] == pytest.approx(wrap(3.2))


def test_circular_median_handles_the_pi_seam():
    assert abs(wrap(fr.circular_median([math.pi - 0.01, -math.pi + 0.01, math.pi - 0.02]) - math.pi)) < 0.03


def _scene(T, drift, *, tf_start_ms=500):
    """Robot still 0-2 s at map origin, then drives 1 m along map x; estimate drifts after motion."""
    true = lambda t: (0.0, 0.0, 0.0) if t <= 2000 else (min(1.0, (t - 2000) / 3000), 0.0, 0.0)
    truth = Series([(t * 1_000_000,) + compose(T, true(t)) for t in range(0, 9001, 10)])
    rows = []
    for t in range(tf_start_ms, 9001, 20):
        f = 0.0 if t <= 2000 else min(1.0, (t - 2000) / 3000)
        rows.append((t * 1_000_000, 'map', 'odom', drift[0] * f, drift[1] * f, drift[2] * f))
        rows.append((t * 1_000_000, 'odom', 'base_link') + true(t))
    return truth, fr.map_pose_series(rows)


@pytest.mark.parametrize('T', [(3.04, -3.58, -2.7925), (0.0, 0.0, 0.0), (-1.2, 7.5, 3.1), (2.0, 1.0, -3.13)])
def test_initial_alignment_recovers_nonzero_spawn_and_rotated_frames(T):
    truth, mp = _scene(T, drift=(0.05, -0.03, 0.02))
    a = fr.initial_alignment(truth, mp)
    assert a.status == 'ok' and a.pairs >= 5
    assert a.T_world_map[:2] == pytest.approx(T[:2], abs=1e-9)
    assert wrap(a.T_world_map[2] - T[2]) == pytest.approx(0.0, abs=1e-9)
    # after motion the mission estimate drifted: the drift diagnostic sees it, the primary transform does not
    a.drift = fr.drift_diagnostics(a, truth, mp)
    assert a.drift and a.drift[-1]['delta_xy_m'] == pytest.approx(math.hypot(0.05, 0.03), abs=2e-3)
    assert abs(a.drift[-1]['delta_yaw_rad']) == pytest.approx(0.02, abs=1e-3)


def test_a_median_over_all_stationary_intervals_would_absorb_drift():
    # why the primary transform must not use later intervals: it would partially cancel the drift under test
    T = (3.04, -3.58, -2.7925)
    truth, mp = _scene(T, drift=(0.05, 0.0, 0.0))
    late = mp.at(8_500_000_000)
    T_late = compose(truth.at(8_500_000_000), inverse(late))
    assert math.hypot(T_late[0] - T[0], T_late[1] - T[1]) == pytest.approx(0.05, abs=1e-3)
    a = fr.initial_alignment(truth, mp)
    est_world = a.to_world(late)
    err = math.hypot(est_world[0] - truth.at(8_500_000_000)[0], est_world[1] - truth.at(8_500_000_000)[1])
    assert err == pytest.approx(0.05, abs=1e-3)   # the localization drift stays visible as an error


def test_alignment_unavailable_without_tf_or_pre_motion_pairs():
    truth, _ = _scene((1, 2, 0.3), (0, 0, 0))
    assert fr.initial_alignment(truth, Series([])).status.startswith('unavailable')
    truth2, mp2 = _scene((1, 2, 0.3), (0, 0, 0), tf_start_ms=1990)   # TF begins only as motion starts
    assert fr.initial_alignment(truth2, mp2).status.startswith('unavailable')
    assert fr.initial_alignment(Series([]), mp2).status == 'unavailable: no ground truth'


def test_series_interpolates_yaw_across_the_seam_and_refuses_gaps():
    s = Series([(0, 0, 0, math.pi - 0.05), (100, 1, 0, -math.pi + 0.05)])
    assert abs(wrap(s.at(50)[2] - math.pi)) < 1e-9
    assert s.at(150) is None
    assert Series([(0, 0, 0, 0), (10**9, 1, 0, 0)]).at(5 * 10**8, max_gap_ns=10**8) is None


def test_cross_track():
    assert fr.cross_track([(0, 0), (1, 0)], (0.5, 0.2)) == pytest.approx(0.2)
    assert fr.cross_track([(0, 0), (1, 0)], (1.5, 0.0)) == pytest.approx(0.5)


# ---- Phase 3, finding 8 ---------------------------------------------------------------------

def test_stale_map_odom_is_not_composed():
    rows = [(0, 'map', 'odom', 0.0, 0.0, 0.0)] + [(t * 10_000_000, 'odom', 'base_link', 0.0, 0.0, 0.0) for t in range(200)]
    s = fr.map_pose_series(rows, max_map_odom_age_ns=500_000_000)
    assert len(s) == 51 and s.stale_map_odom == 149          # only the first 0.5 s is fresh


def test_rotational_spread_is_checked():
    truth = Series([(t * 10_000_000, 1.0, 2.0, 0.3) for t in range(300)])
    rows = []
    for t in range(0, 300, 2):
        rows.append((t * 10_000_000, 'map', 'odom', 0.0, 0.0, 0.0))
        rows.append((t * 10_000_000, 'odom', 'base_link', 0.0, 0.0, 0.02 * math.sin(t / 7)))   # yaw jitter only
    a = fr.initial_alignment(truth, fr.map_pose_series(rows))
    assert a.status.startswith('unavailable') and 'rotational spread' in a.status and a.T_world_map is None


def test_timestamp_resets_and_nonfinite_samples_are_detected():
    reset = Series([(t, 0, 0, 0) for t in (0, 10, 20, 5, 15)])
    assert reset.resets == 1
    a = fr.initial_alignment(reset, fr.map_pose_series([(0, 'map', 'odom', 0, 0, 0), (0, 'odom', 'base_link', 0, 0, 0)]))
    assert 'reset' in a.status
    nf = Series([(0, 0, 0, 0), (10, math.nan, 0, 0), (20, 0, math.inf, 0)])
    assert len(nf) == 1 and nf.dropped_nonfinite == 2


def test_drift_intervals_exclude_in_place_rotation():
    rows = [(t * 10_000_000, 0.0, 0.0, 0.0 if t < 200 else min(1.0, (t - 200) / 300)) for t in range(800)]
    intervals = fr.stationary_intervals(Series(rows))
    assert all(t1 <= 2_000_000_000 or t0 >= 5_000_000_000 for t0, t1 in intervals)   # never inside the rotation


def test_a_model_origin_offset_is_absorbed_at_the_start_and_shows_only_after_turning():
    """Low alignment spread does not prove that the model origin is base_link."""
    offset = (0.10, 0.0, 0.0)                       # true base_link sits 0.10 m ahead of the model frame
    T = (2.0, 1.0, 0.4)
    base = lambda t: (0.0, 0.0, 0.0) if t <= 2000 else (0.0, 0.0, min(math.pi / 2, (t - 2000) / 1000))
    model = lambda t: compose(compose(T, base(t)), inverse(offset))       # what the simulator reports
    truth = Series([(t * 1_000_000,) + model(t) for t in range(0, 6001, 10)])
    rows = []
    for t in range(0, 6001, 20):
        rows.append((t * 1_000_000, 'map', 'odom', 0.0, 0.0, 0.0))
        rows.append((t * 1_000_000, 'odom', 'base_link') + base(t))
    mp = fr.map_pose_series(rows)
    wrong = fr.initial_alignment(truth, mp)        # identity offset assumed
    assert wrong.status == 'ok' and wrong.spread_xy_m < 1e-9            # perfect spread ...
    p = wrong.to_world(mp.at(5_000_000_000))
    q = truth.at(5_000_000_000)
    assert math.hypot(p[0] - q[0], p[1] - q[1]) > 0.1                   # ... yet wrong after the turn
    right = fr.initial_alignment(fr.base_from_model(truth, offset), mp)
    p2 = right.to_world(mp.at(5_000_000_000))
    q2 = fr.base_from_model(truth, offset).at(5_000_000_000)
    assert math.hypot(p2[0] - q2[0], p2[1] - q2[1]) < 1e-6
    assert 'not verified' in wrong.model_origin


def test_isaac_configured_g1_pose_is_never_used_as_measured_truth(tmp_path):
    import csv as csv_
    import evaluate as ev
    import synthetic
    run, ext, _ = synthetic.build(tmp_path / 'runs')
    gz = [r for r in csv_.DictReader(open(run / 'gz_truth.csv')) if r['name'] == 'r100_0001/robot']
    (run / 'gz_truth.csv').unlink()
    # Isaac layout: the same robot truth from the bag topic, G1 only configured
    with open(ext / 'isaac_truth.csv', 'w', newline='') as f:
        w = csv_.writer(f)
        w.writerow(['recv_wall_ns', 'stamp_ns', 'frame', 'x', 'y', 'yaw'])
        for r in gz:
            w.writerow([r['wall_ns'], r['sim_ns'], 'world', r['x'], r['y'], r['yaw']])
    r = ev.Run(run)
    assert r.truth_source.startswith('isaac') and not r.g1_measured and r.g1[3].startswith('configured')
    loc = ev.localization_rows(r)
    assert loc and loc[0]['position_error_m'] is None and 'not measured' in loc[0]['unavailable_reason']
