from __future__ import annotations

from collections import OrderedDict
import json
import os
from pathlib import Path
import subprocess
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from ridgeback_autonomy.benchmarking.layered_replay import (
    evaluate_sensor_capture,
    write_layered_results,
)
from ridgeback_autonomy.benchmarking.replay import replay_scan_points
from ridgeback_common.miss_reason import MissReason
from ridgeback_localization.core.polar_profiling import (
    scan_points_optical,
)
from ridgeback_autonomy.benchmarking.replay_artifacts import (
    MASK_STATUS_EMPTY_SEGMENTATION,
    MASK_STATUS_OK,
    SCAN_GEOMETRY_KEYS,
    CachedMaskOutcome,
    MaskCacheWriter,
    SensorCaptureWriter,
    _artifact_identity,
    load_artifact,
    load_mask_trial,
    load_replay_input,
    load_sensor_trial,
    producer_signature,
    sha256_file,
)
from ridgeback_autonomy.benchmarking.replay_jobs import parse_job
from ridgeback_autonomy.benchmarking.replay import (
    REPLAY_SCHEMA_VERSION,
    ReplayDatasetWriter,
)
from ridgeback_autonomy.benchmarking.replay_materialization import (
    materialize_masks,
    materializer_producer_document,
)
from ridgeback_autonomy.benchmarking.replay_profiles import (
    PROFILE_MASK_OUTPUT,
    ProfileValidationError,
    describe_capabilities,
    validate_profile_axes,
)
from ridgeback_autonomy.benchmarking.target_replay_benchmark import (
    _materialization_kwargs,
    main as replay_main,
)
from ridgeback_localization.core.mask import (
    MaskPrecision,
    empty_region,
    region_from_blob,
)


HEIGHT, WIDTH = 60, 80


def _trial(trial_id='trial'):
    return {
        'trial_id': trial_id,
        'repeat_index': 1,
        'scene_id': 'single',
        'ground_truth': [{
            'index': 0,
            'model_name': 'target',
            'world_x': 2.0,
            'world_y': 0.0,
            'forward_m': 1.75,
            'lateral_m': 0.0,
            'distance_m': 1.75,
            'spawn_yaw_rad': 0.0,
        }],
    }


# Scan frame (x forward, y left, z up) into the camera optical frame
# (X right, Y down, Z forward), with the two origins coincident.
SCAN_TO_OPTICAL = [
    [0.0, -1.0, 0.0],
    [0.0, 0.0, -1.0],
    [1.0, 0.0, 0.0],
]


def _scan(stamp_ns=120):
    """A scan carrying a target at 2 m against a wall, across the detection box.

    Under SCAN_TO_OPTICAL a beam at bearing t lands on image column
    ``40 - 100*tan(t)`` and row 30, so bearings within +-0.09 rad fall inside the
    [30, 50) x [20, 40) box and everything else is background. The 2.0 m / 6.0 m
    split is the separation ``range_jump_m`` and ``range_band_m`` act on; without
    one there is nothing for the segmentation to do and the test would pass on
    an estimator that never ran it.
    """

    bearings = -0.2 + np.arange(21) * 0.02
    return {
        'ranges': np.where(np.abs(bearings) <= 0.09, 2.0, 6.0).astype(np.float32),
        'angle_min': -0.2,
        'angle_max': 0.2,
        'angle_increment': 0.02,
        'range_min': 0.15,
        'range_max': 12.0,
        'frame_id': 'lidar2d_0',
        'stamp_ns': stamp_ns,
    }


def _event(*, rgb=True, depth=True, detected=True, scan=False):
    depth_m = np.full((HEIGHT, WIDTH), 4.0, dtype=np.float32)
    depth_m[20:40, 30:50] = 2.0
    event = {
        'stamp_ns': 123,
        'frame_id': 'camera',
        'detected': detected,
        'count': 1 if detected else 0,
        'image_width': WIDTH,
        'image_height': HEIGHT,
        'intrinsics': {
            'fx': 100.0, 'fy': 100.0, 'cx': 40.0, 'cy': 30.0,
            'width': WIDTH, 'height': HEIGHT,
        },
        'camera_rotation': [
            [0.0, 0.0, 1.0],
            [-1.0, 0.0, 0.0],
            [0.0, -1.0, 0.0],
        ],
        'camera_translation': [0.0, 0.0, 0.0],
        'front_offset_m': 0.25,
        'base_above_floor_m': 0.026,
        'depth_usable_max_m': None,
        'rgb': np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8) if rgb else None,
        'depth_m': depth_m if depth else None,
        'detections': ([] if not detected else [{
            'bbox_xyxy': [30, 20, 50, 40],
            'label': 'target',
            'score': 0.9,
        }]),
    }
    if scan:
        event['scan'] = _scan()
        event['scan_rotation'] = SCAN_TO_OPTICAL
        event['scan_translation'] = [0.0, 0.0, 0.0]
    return event


def _sensor(tmp_path: Path, name='sensor', events=None):
    writer = SensorCaptureWriter(
        tmp_path / name,
        producer={
            'commit': 'abc', 'dirty_count': 0, 'model': 'capture',
            'model_revision': None, 'dependencies': {'numpy': 'test'},
            'parameters': {'capture_batches': 1},
        },
        metadata={'scenario_path': '/frozen/scenario.yaml'},
    )
    writer.write_trial(_trial(), events or [_event()])
    return writer.finalize(trials_included=1, trials_skipped=0)


class _FakeSegmenter:
    def __init__(self, _model, _logger, **_kwargs):
        self._model = SimpleNamespace(config=SimpleNamespace(_commit_hash='resolved-revision'))

    def load(self):
        pass

    def segment_boxes(self, rgb, boxes, **_kwargs):
        assert rgb.shape == (HEIGHT, WIDTH, 3)
        blob = np.zeros((HEIGHT, WIDTH), dtype=bool)
        # Deliberately outside the prompt box on each side.
        blob[19:41, 29:51] = True
        return [blob.copy() for _box in boxes]


def _variant(name='baseline', estimators='projective_ranging', **arguments):
    return SimpleNamespace(name=name, arguments={
        'estimators': estimators,
        'isolation_2d': 'nearest_mode_histogram',
        'isolation_3d': 'height_crop_nearest_mode_band',
        **arguments,
    })


def test_capability_contract_owns_four_profiles_and_structured_frozen_error():
    contract = describe_capabilities()
    assert [profile['id'] for profile in contract['profiles']] == [
        'measurement', 'mask-output', 'mask-model', 'live-system']
    axes = {axis['name']: axis for axis in contract['axes']}
    assert all(axis['type'] != 'launch-value' for axis in axes.values())
    live = next(profile for profile in contract['profiles'] if profile['id'] == 'live-system')
    assert live['axis_defaults']['estimators'] == 'all'
    assert live['axis_defaults']['repeats'] == 5
    assert set(live['axis_defaults']) <= set(live['allowed_axes'])

    with pytest.raises(ProfileValidationError) as caught:
        validate_profile_axes(PROFILE_MASK_OUTPUT, {'segmentation_model'})
    assert caught.value.as_dict() == {
        'field': 'segmentation_model',
        'code': 'upstream_stage_frozen',
        'message': (
            'segmentation_model is frozen by profile "mask-output"; '
            'choose profile "mask-model" to vary it.'),
        'profile': 'mask-output',
        'suggested_profile': 'mask-model',
    }

    with pytest.raises(ProfileValidationError, match='at most 1.0'):
        parse_job({
            'job_version': 1,
            'profile': 'mask-model',
            'inputs': {'sensor_capture': '/sensor'},
            'sweep': {
                'sweep': {'name': 'one'},
                'configs': [{'name': 'one', 'estimators': 'projective_ranging'}],
            },
            'materializations': [{
                'name': 'bad', 'mask_producer': 'slimsam',
                'segmentation_min_iou': 1.5,
            }],
        })


def test_sensor_capture_round_trips_exact_rgb_depth_and_explicit_absence(tmp_path):
    events = [_event(), _event(rgb=False, depth=False, detected=False)]
    sensor = _sensor(tmp_path, events=events)

    trial, loaded = load_sensor_trial(sensor, sensor.trial_entries[0])

    assert trial == _trial()
    assert np.array_equal(loaded[0]['rgb'], events[0]['rgb'])
    assert loaded[0]['rgb'].tobytes() == events[0]['rgb'].tobytes()
    assert np.array_equal(loaded[0]['depth_m'], events[0]['depth_m'], equal_nan=True)
    assert loaded[1]['rgb'] is None
    assert loaded[1]['depth_m'] is None
    assert loaded[1]['detections'] == []


def test_sensor_capture_round_trips_the_scan_and_reports_where_none_landed(tmp_path):
    events = [_event(scan=True), _event()]
    sensor = _sensor(tmp_path, events=events)

    # Re-loaded from disk rather than trusting the writer's own return, so the
    # payload hash and artifact identity are verified over the scan arrays too.
    reloaded = load_artifact(sensor.root, require_parent=False)
    trial, loaded = load_sensor_trial(reloaded, reloaded.trial_entries[0])

    assert reloaded.payload_version == 2
    assert loaded[0]['scan']['ranges'].tobytes() == events[0]['scan']['ranges'].tobytes()
    assert {
        key: loaded[0]['scan'][key] for key in SCAN_GEOMETRY_KEYS
    } == {key: events[0]['scan'][key] for key in SCAN_GEOMETRY_KEYS}
    assert loaded[0]['scan']['frame_id'] == 'lidar2d_0'
    assert loaded[0]['scan']['stamp_ns'] == 120
    assert loaded[0]['scan_rotation'] == events[0]['scan_rotation']
    assert loaded[0]['scan_translation'] == events[0]['scan_translation']
    # An event whose scan never landed says so, instead of inheriting another
    # event's beams or failing the capture the depth path can still use.
    assert loaded[1]['scan'] is None


@pytest.mark.parametrize(
    ('mutation', 'message'),
    [
        ({'ranges': np.zeros((2, 4), dtype=np.float32)}, 'non-empty 1-D'),
        ({'ranges': np.zeros(0, dtype=np.float32)}, 'non-empty 1-D'),
        ({'angle_increment': None}, 'missing angle_increment'),
        ({'range_max': None}, 'missing range_max'),
    ],
)
def test_scan_record_is_shape_checked_like_rgb_and_depth(tmp_path, mutation, message):
    event = _event(scan=True)
    event['scan'].update(mutation)
    writer = SensorCaptureWriter(
        tmp_path / 'sensor', producer={'commit': 'abc', 'parameters': {}})

    with pytest.raises(ValueError, match=message):
        writer.write_trial(_trial(), [event])


def _downgrade_to_payload_v1(artifact):
    """Rewrite a capture as the scan-less evidence written before payload v2.

    The writer only emits v2 now, so the guarantee that existing captures stay
    loadable has to be tested against a payload that genuinely lacks the scan
    keys -- not one that merely carries them empty.
    """

    manifest = json.loads(json.dumps(artifact.manifest))
    manifest['artifact']['payload_version'] = 1
    for entry in manifest['trials']:
        path = artifact.root / entry['payload']
        with np.load(path, allow_pickle=False) as payload:
            arrays = {
                key: payload[key] for key in payload.files
                if not key.startswith('scan_')
            }
        metadata = json.loads(str(arrays.pop('metadata_json').item()))
        metadata['payload_version'] = 1
        for event in metadata['events']:
            event.pop('scan', None)
            event.pop('scan_key', None)
        arrays['metadata_json'] = np.asarray(json.dumps(metadata, sort_keys=True))
        np.savez_compressed(path, **arrays)
        entry['sha256'] = sha256_file(path)
    manifest['artifact']['id'] = _artifact_identity(manifest)
    (artifact.root / 'manifest.json').write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + '\n', encoding='utf-8')


def test_payload_version_1_capture_still_loads_and_runs_the_depth_path(tmp_path):
    _downgrade_to_payload_v1(_sensor(tmp_path, events=[_event(scan=True)]))

    legacy = load_artifact(tmp_path / 'sensor', require_parent=False)
    _trial_data, loaded = load_sensor_trial(legacy, legacy.trial_entries[0])
    box = materialize_masks(
        legacy, tmp_path / 'box', producer='box',
        code_provenance={'commit': 'abc', 'dirty_count': 0})
    _expanded, result = evaluate_sensor_capture(legacy, (box,), (_variant(),))

    assert legacy.payload_version == 1
    assert loaded[0]['scan'] is None
    assert result['baseline']['rows']['projective_ranging'][0]['outcome'] == 'scored'


def _box_cache(sensor, root):
    return materialize_masks(
        sensor, root, producer='box',
        code_provenance={'commit': 'abc', 'dirty_count': 0})


def test_stored_scan_reprojects_bit_identically_to_the_live_message(tmp_path):
    """The capture is lossless for polar's inputs, which is what replay adds.

    The estimator math is shared with the live node, so the only thing offline
    polar can get wrong that live polar cannot is the evidence it starts from.
    """

    live = SimpleNamespace(**_scan())
    expected_points, expected_valid = scan_points_optical(
        live,
        np.array(SCAN_TO_OPTICAL, dtype=np.float64),
        np.zeros(3, dtype=np.float64),
    )
    sensor = _sensor(tmp_path, events=[_event(scan=True)])

    _trial_data, loaded = load_sensor_trial(sensor, sensor.trial_entries[0])
    replayed, reason = replay_scan_points(loaded[0])

    assert reason is MissReason.OK
    assert replayed[0].tobytes() == expected_points.tobytes()
    assert np.array_equal(replayed[1], expected_valid)


def test_polar_profiling_is_measured_from_the_captured_scan(tmp_path):
    sensor = _sensor(tmp_path, events=[_event(scan=True)])
    box = _box_cache(sensor, tmp_path / 'box')

    _expanded, result = evaluate_sensor_capture(
        sensor, (box,),
        (_variant('polar', 'projective_ranging,polar_profiling'),))

    polar = result['polar']
    assert polar['selected_estimators'] == ('projective_ranging', 'polar_profiling')
    assert polar['dropped_estimators'] == {}
    row = polar['rows']['polar_profiling'][0]
    assert row['outcome'] == 'scored'
    # The target beams sit at 2.0 m and the robot front is 0.25 m ahead of the
    # camera, so polar and the depth rows converge on the same 1.75 m truth.
    assert row['trial_estimate_m'] == pytest.approx(1.75, abs=0.05)
    assert polar['rows']['projective_ranging'][0]['outcome'] == 'scored'


def test_one_event_without_a_scan_is_a_miss_reason_not_a_missing_row(tmp_path):
    sensor = _sensor(tmp_path, events=[_event(scan=True), _event()])
    box = _box_cache(sensor, tmp_path / 'box')

    _expanded, result = evaluate_sensor_capture(
        sensor, (box,), (_variant('polar', 'polar_profiling'),))

    histogram = result['polar']['status_histogram']['polar_profiling']
    assert histogram[int(MissReason.NO_SCAN)] == 1
    assert histogram[int(MissReason.OK)] == 1
    # The estimator still has a row: it measured what it could, and said why it
    # could not measure the rest.
    assert result['polar']['dropped_estimators'] == {}
    assert result['polar']['rows']['polar_profiling'][0]['outcome'] == 'scored'


def test_evidence_that_cannot_feed_an_estimator_drops_it_with_a_reason(tmp_path):
    _downgrade_to_payload_v1(_sensor(tmp_path, events=[_event(scan=True)]))
    legacy = load_artifact(tmp_path / 'sensor', require_parent=False)
    box = _box_cache(legacy, tmp_path / 'box')

    _expanded, result = evaluate_sensor_capture(
        legacy, (box,),
        (_variant('mixed', 'pointcloud,projective_ranging,polar_profiling'),))

    dropped = result['mixed']['dropped_estimators']
    assert result['mixed']['selected_estimators'] == ('projective_ranging',)
    assert 'payload version 1' in dropped['polar_profiling']
    assert 'point cloud' in dropped['pointcloud']
    assert result['mixed']['rows']['projective_ranging'][0]['outcome'] == 'scored'

    # Nothing left to run is refused rather than written as a clean empty run.
    with pytest.raises(ValueError, match='can evaluate none of the requested'):
        evaluate_sensor_capture(
            legacy, (box,), (_variant('only', 'polar_profiling'),))


def test_dropped_estimators_are_written_into_run_json_and_the_summary(tmp_path):
    sensor = _sensor(tmp_path, events=[_event(scan=True)])
    box = _box_cache(sensor, tmp_path / 'box')
    variants = (_variant('mixed', 'pointcloud,polar_profiling'),)
    expanded, results = evaluate_sensor_capture(sensor, (box,), variants)

    write_layered_results(
        tmp_path / 'results', sensor, (box,), expanded, results,
        baseline_name='mixed',
        profile={
            'id': 'mask-output', 'supported_claims': ['accuracy'],
            'limitations': ['offline'],
        },
        evaluation_provenance={'commit': 'abc', 'branch': 'main', 'dirty_count': 0},
        worker_count=1,
        evaluation_wall_time_sec=0.5,
        sweep_name='paired',
        sweep_description='',
    )

    document = json.loads((tmp_path / 'results/mixed/run.json').read_text())
    summary = (tmp_path / 'results/mixed/summary.md').read_text()
    assert document['replay']['sensor_capture']['payload_version'] == 2
    assert 'point cloud' in document['replay']['dropped_estimators']['pointcloud']
    assert 'Point Cloud' in summary
    assert 'Estimators not run' in summary


def test_manifest_dispatcher_keeps_legacy_measurement_inputs_loadable(tmp_path):
    writer = ReplayDatasetWriter(tmp_path / 'legacy', {'dataset_id': 'legacy'})
    writer.write_trial(_trial(), [{
        'stamp_ns': 1, 'detected': False, 'count': 0,
        'image_width': 1, 'image_height': 1, 'detections': [],
    }])
    writer.finalize(trials_included=1, trials_skipped=0)

    loaded = load_replay_input(tmp_path / 'legacy')

    # Dispatched on the format -- a bare schema_version and no typed envelope --
    # rather than on one readable version of it, so the legacy format can take a
    # version without the dispatcher reporting it as an unknown kind.
    assert loaded.manifest['schema_version'] == REPLAY_SCHEMA_VERSION


def test_the_runner_attaches_a_scan_whichever_capture_format_is_writing():
    """Both writers subscribe, so the scan is attached on the shared path.

    The attach and extrinsic backfill are format-agnostic already; what would
    silently make the legacy dataset scan-less is the buffer never being built,
    or the event carrying no scan keys to fill.
    """

    from ridgeback_autonomy.benchmarking.target_distance_benchmark_runner_node import (
        TargetDistanceBenchmarkRunner,
    )

    scan_msg = SimpleNamespace(
        ranges=[2.0, 2.0, 2.0],
        angle_min=-0.1, angle_max=0.1, angle_increment=0.1,
        range_min=0.15, range_max=12.0,
        header=SimpleNamespace(
            frame_id='lidar2d_0', stamp=SimpleNamespace(sec=0, nanosec=123)),
    )
    event = {'stamp_ns': 123, 'scan': None,
             'scan_rotation': None, 'scan_translation': None}
    runner = SimpleNamespace(
        # The legacy writer, which before schema 2 never built a scan buffer.
        sensor_writer=None,
        replay_writer=object(),
        sensor_scan_buffer=SimpleNamespace(
            lookup_nearest=lambda _stamp, _tolerance: scan_msg),
        scan_match_tolerance_s=0.05,
        replay_tf_buffer=None,
    )
    runner.backfill_replay_scan_extrinsic = (
        lambda event: TargetDistanceBenchmarkRunner.backfill_replay_scan_extrinsic(
            runner, event))

    TargetDistanceBenchmarkRunner.attach_replay_scan(runner, event)

    assert event['scan']['frame_id'] == 'lidar2d_0'
    assert list(event['scan']['ranges']) == [2.0, 2.0, 2.0]


def test_runner_sensor_mode_keeps_full_depth_and_waits_for_exact_rgb():
    from ridgeback_autonomy.benchmarking.target_distance_benchmark_runner_node import (
        TargetDistanceBenchmarkRunner,
    )

    event = _event(rgb=False, depth=False)
    event['intrinsics'] = None
    event['intrinsics_stamp_ns'] = None
    runner = SimpleNamespace(
        sensor_writer=object(),
        capture_batches=1,
        replay_capture_events={123: event},
        capture_events={('camera', 123): SimpleNamespace(stamp_ns=123)},
        get_logger=lambda: SimpleNamespace(warning=lambda _message: None),
    )
    depth = np.full((HEIGHT, WIDTH), 2.0, dtype=np.float32)
    TargetDistanceBenchmarkRunner.store_replay_depth(
        runner, event, depth[:, :-1])
    TargetDistanceBenchmarkRunner.store_replay_rgb(
        runner, event, np.zeros((HEIGHT, WIDTH - 1, 3), dtype=np.uint8))
    TargetDistanceBenchmarkRunner.store_replay_intrinsics(
        runner,
        event,
        SimpleNamespace(
            width=WIDTH - 1, height=HEIGHT,
            k=[100.0, 0.0, 40.0, 0.0, 100.0, 30.0, 0.0, 0.0, 1.0],
        ),
        stamp_ns=123,
    )
    assert event['depth_m'] is None
    assert event['rgb'] is None
    assert event['intrinsics'] is None

    TargetDistanceBenchmarkRunner.store_replay_depth(runner, event, depth)
    TargetDistanceBenchmarkRunner.store_replay_intrinsics(
        runner,
        event,
        SimpleNamespace(
            width=WIDTH, height=HEIGHT,
            k=[100.0, 0.0, 40.0, 0.0, 100.0, 30.0, 0.0, 0.0, 1.0],
        ),
        stamp_ns=123,
    )

    assert np.array_equal(event['depth_m'], depth)
    assert event['depth_m'] is not depth
    assert event['intrinsics_stamp_ns'] == 123
    assert not TargetDistanceBenchmarkRunner.replay_capture_is_complete(runner)

    rgb = np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8)
    TargetDistanceBenchmarkRunner.store_replay_rgb(runner, event, rgb)
    assert event['rgb'] is not rgb
    assert TargetDistanceBenchmarkRunner.replay_capture_is_complete(runner)


def _scan_message(stamp_ns, first_range):
    ranges = np.linspace(1.5, 3.5, 9, dtype=np.float32)
    ranges[0] = first_range
    return SimpleNamespace(
        header=SimpleNamespace(
            stamp=SimpleNamespace(
                sec=stamp_ns // 1_000_000_000, nanosec=stamp_ns % 1_000_000_000),
            frame_id='lidar2d_0'),
        ranges=ranges,
        angle_min=-0.8, angle_max=0.8, angle_increment=0.2,
        range_min=0.15, range_max=12.0,
    )


def test_runner_keeps_the_closest_scan_and_refuses_one_outside_the_tolerance(monkeypatch):
    from ridgeback_autonomy.benchmarking import (
        target_distance_benchmark_runner_node as runner_module,
    )
    from ridgeback_localization.synchronization import (
        SCAN_MATCH_BUFFER_DEPTH,
        StampedMessageBuffer,
    )

    event = _event(rgb=False, depth=False)
    event.update({
        'stamp_ns': 1_000_000_000, 'scan': None,
        'scan_rotation': None, 'scan_translation': None,
    })
    runner = SimpleNamespace(
        sensor_scan_buffer=StampedMessageBuffer(SCAN_MATCH_BUFFER_DEPTH),
        scan_match_tolerance_s=0.05,
        replay_tf_buffer=object(),
        replay_last_scan_fallback_frame=None,
        replay_capture_events={1_000_000_000: event},
        get_logger=lambda: SimpleNamespace(warn=lambda _m: None, warning=lambda _m: None),
    )
    runner.backfill_replay_scan_extrinsic = lambda target: (
        runner_module.TargetDistanceBenchmarkRunner.backfill_replay_scan_extrinsic(
            runner, target))

    def attach():
        runner_module.TargetDistanceBenchmarkRunner.attach_replay_scan(runner, event)

    monkeypatch.setattr(
        runner_module,
        'lookup_transform_components',
        lambda *_args: (np.eye(3), np.array([0.0, -0.12, 0.34]), None),
    )

    runner.sensor_scan_buffer.store(_scan_message(1_040_000_000, 9.0))
    attach()
    assert event['scan']['stamp_ns'] == 1_040_000_000
    assert event['scan_rotation'] == np.eye(3).tolist()
    assert event['scan_translation'] == [0.0, -0.12, 0.34]

    # A closer scan arriving later wins: the buffer only ever gains newer
    # messages, so the first one within tolerance is not yet the nearest.
    runner.sensor_scan_buffer.store(_scan_message(1_010_000_000, 2.0))
    attach()
    assert event['scan']['stamp_ns'] == 1_010_000_000
    assert event['scan']['ranges'][0] == np.float32(2.0)

    runner.sensor_scan_buffer.store(_scan_message(1_030_000_000, 7.0))
    attach()
    assert event['scan']['stamp_ns'] == 1_010_000_000
    assert runner_module.TargetDistanceBenchmarkRunner.replay_scan_capture_is_complete(
        runner)

    # Past the tolerance the event keeps no scan at all, rather than the least
    # stale one available: polar would then measure a different instant.
    stale = _event(rgb=False, depth=False)
    stale.update({
        'stamp_ns': 2_000_000_000, 'scan': None,
        'scan_rotation': None, 'scan_translation': None,
    })
    runner.replay_capture_events = {2_000_000_000: stale}
    runner_module.TargetDistanceBenchmarkRunner.attach_replay_scan(runner, stale)
    assert stale['scan'] is None
    assert not runner_module.TargetDistanceBenchmarkRunner.replay_scan_capture_is_complete(
        runner)


def _ros_stamp(stamp_ns):
    from builtin_interfaces.msg import Time as TimeMsg

    return TimeMsg(sec=stamp_ns // 1_000_000_000, nanosec=stamp_ns % 1_000_000_000)


def _color_msg(stamp_ns, fill):
    from sensor_msgs.msg import Image

    msg = Image(height=HEIGHT, width=WIDTH, encoding='rgb8', step=WIDTH * 3)
    msg.header.stamp = _ros_stamp(stamp_ns)
    msg.data = bytes([fill]) * (HEIGHT * WIDTH * 3)
    return msg


def _camera_info_msg(stamp_ns):
    from sensor_msgs.msg import CameraInfo

    msg = CameraInfo(
        width=WIDTH, height=HEIGHT,
        k=[100.0, 0.0, 40.0, 0.0, 100.0, 30.0, 0.0, 0.0, 1.0])
    msg.header.stamp = _ros_stamp(stamp_ns)
    return msg


def _laser_scan_msg(stamp_ns):
    from sensor_msgs.msg import LaserScan

    msg = LaserScan(
        angle_min=-0.8, angle_max=0.8, angle_increment=0.2,
        range_min=0.15, range_max=12.0, ranges=[2.0] * 9)
    msg.header.stamp = _ros_stamp(stamp_ns)
    msg.header.frame_id = 'lidar2d_0'
    return msg


def _raw_detections_msg(stamp_ns):
    from ridgeback_interfaces.msg import TargetDetections

    msg = TargetDetections(
        detected=True, count=1, bbox_xyxy=[30.0, 20.0, 50.0, 40.0],
        labels=['target'], scores=[0.9], image_width=WIDTH, image_height=HEIGHT)
    msg.header.stamp = _ros_stamp(stamp_ns)
    msg.header.frame_id = 'camera'
    return msg


def _aligned_depth_msg(stamp_ns):
    from sensor_msgs.msg import Image

    msg = Image(height=HEIGHT, width=WIDTH, encoding='32FC1', step=WIDTH * 4)
    msg.header.stamp = _ros_stamp(stamp_ns)
    msg.data = np.full((HEIGHT, WIDTH), 2.0, dtype=np.float32).tobytes()
    return msg


def _mask_measurement_msg(stamp_ns, distance=2.0):
    from ridgeback_interfaces.msg import TargetMeasurements

    msg = TargetMeasurements(
        detected=True, count=1, bbox_xyxy=[30.0, 20.0, 50.0, 40.0],
        labels=['target'], scores=[0.9], image_width=WIDTH, image_height=HEIGHT,
        projective_ranging_lateral_m=[0.0], projective_ranging_forward_m=[distance],
        projective_ranging_distance_m=[distance],
        projective_ranging_status=[int(MissReason.OK)])
    msg.header.stamp = _ros_stamp(stamp_ns)
    msg.header.frame_id = 'camera'
    return msg


def _empty_raw_detections_msg(stamp_ns):
    from ridgeback_interfaces.msg import TargetDetections

    msg = TargetDetections(
        detected=False, count=0, image_width=WIDTH, image_height=HEIGHT)
    msg.header.stamp = _ros_stamp(stamp_ns)
    msg.header.frame_id = 'camera'
    return msg


def _empty_mask_measurement_msg(stamp_ns):
    from ridgeback_interfaces.msg import TargetMeasurements

    msg = TargetMeasurements(
        detected=False, count=0, image_width=WIDTH, image_height=HEIGHT)
    msg.header.stamp = _ros_stamp(stamp_ns)
    msg.header.frame_id = 'camera'
    return msg


def _depth_source_msg(stamp_ns, source='stereoscopic', ceiling=None):
    from std_msgs.msg import String

    record = {
        'stamp_ns': stamp_ns, 'frame_id': 'camera', 'depth_source': source,
        'usable_max_m': ceiling, 'working_gate_m': None,
    }
    if source == 'monocular':
        record.update(
            model_id='depth/model', model_revision='rev',
            declared_max_depth_m=20.0, usable_range_fraction=0.9)
    return String(data=json.dumps(record))


def _sensor_capture_runner(monkeypatch, scripted_spins, *, mode='quota'):
    """A runner whose executor delivers ``scripted_spins`` one per spin.

    Everything from the window reset to the drain is the runner's own code;
    only ROS delivery is scripted, so callback order is the test's to choose.
    """

    from ridgeback_autonomy.benchmarking import (
        target_distance_benchmark_runner_node as runner_module,
    )
    from ridgeback_autonomy.benchmarking.rendering import BenchmarkCollageRenderer
    from ridgeback_localization.synchronization import (
        SCAN_MATCH_BUFFER_DEPTH,
        StampedMessageBuffer,
    )

    warnings = []
    logger = SimpleNamespace(
        info=lambda _m: None, warn=warnings.append, warning=warnings.append)
    runner = object.__new__(runner_module.TargetDistanceBenchmarkRunner)
    runner.__dict__.update(
        get_logger=lambda: logger,
        warnings=warnings,
        sensor_writer=object(),
        replay_writer=None,
        capture_active=False,
        capture_events={},
        color_preview_buffer=OrderedDict(),
        replay_capture_events=OrderedDict(),
        replay_depth_buffer=OrderedDict(),
        sensor_color_buffer=OrderedDict(),
        replay_camera_info_buffer=OrderedDict(),
        static_replay_camera_info=None,
        replay_depth_source_buffer=OrderedDict(),
        sensor_capture_mode=mode,
        depth_source='stereoscopic',
        live_window_open=False,
        window_raw_batch_stamps=set(),
        sampled_live_events={},
        live_scan_stamp_buffer=OrderedDict(),
        last_depth_source_warning=None,
        sensor_scan_buffer=StampedMessageBuffer(SCAN_MATCH_BUFFER_DEPTH),
        replay_tf_buffer=object(),
        replay_last_fallback_frame=None,
        replay_last_scan_fallback_frame=None,
        scan_match_tolerance_s=0.05,
        base_frame='base_link',
        capture_batches=1,
        capture_timeout_sec=5.0,
        capture_drain_sec=0.3,
        color_stream_seen=False,
        mask_measurement_seen=False,
        selected_mask_estimators={'projective_ranging'},
        selected_estimators=('projective_ranging',),
        collage_renderer=BenchmarkCollageRenderer(),
        last_color_decode_warning=None,
        namespace_name='',
        color_topic='color',
        active_truth=None,
        active_trial_id='',
    )

    def spin(_node, *, timeout_sec=0.1):
        if scripted_spins:
            scripted_spins.pop(0)()
        else:
            time.sleep(min(timeout_sec, 0.005))

    monkeypatch.setattr(runner_module, 'spin_step', spin)
    monkeypatch.setattr(runner_module.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(
        runner_module,
        'lookup_transform_components',
        lambda *_args: (np.eye(3), np.array([0.0, 0.0, 0.0]), None),
    )
    return runner


def _deliver_batch(runner, stamp_ns):
    runner.on_replay_raw_detections(_raw_detections_msg(stamp_ns))
    runner.on_replay_aligned_depth(_aligned_depth_msg(stamp_ns))
    runner.on_mask_measurement(_mask_measurement_msg(stamp_ns))


def test_capture_keeps_first_batch_inputs_received_before_the_window_opened(monkeypatch):
    """The detector's latency puts a window's first batch on a pre-window frame.

    Its RGB, camera info and scan all arrived before ``capture_active``; a
    window that drops or clears them records that batch without them although
    every one was published and the live measurement used them.
    """

    stamp = 120_450_000_000
    runner = _sensor_capture_runner(
        monkeypatch, [lambda: _deliver_batch(runner, stamp)])
    runner.on_color_image(_color_msg(stamp, fill=7))
    runner.on_replay_camera_info(_camera_info_msg(stamp))
    runner.on_replay_scan(_laser_scan_msg(stamp))

    summary = runner.capture_measurement_window(10.0)

    [event] = summary['replay_events']
    assert event['stamp_ns'] == stamp
    assert event['rgb'] is not None and int(event['rgb'][0, 0, 0]) == 7
    assert event['intrinsics_stamp_ns'] == stamp
    assert event['depth_m'] is not None
    assert event['scan']['stamp_ns'] == stamp
    assert event['scan_rotation'] is not None
    assert runner.replay_capture_is_complete()
    assert not any('drain ended' in warning for warning in runner.warnings)


def test_capture_prefers_the_nearest_scan_even_when_it_preceded_the_window(monkeypatch):
    """A farther in-tolerance scan must not stand in for the dropped nearest one."""

    stamp = 1_000_000_000

    def batch_then_farther_scan():
        _deliver_batch(runner, stamp)
        runner.on_replay_scan(_laser_scan_msg(stamp + 25_000_000))

    runner = _sensor_capture_runner(monkeypatch, [batch_then_farther_scan])
    runner.on_color_image(_color_msg(stamp, fill=1))
    runner.on_replay_camera_info(_camera_info_msg(stamp))
    runner.on_replay_scan(_laser_scan_msg(stamp))

    summary = runner.capture_measurement_window(10.0)

    assert summary['replay_events'][0]['scan']['stamp_ns'] == stamp


def test_capture_keeps_genuinely_missing_inputs_explicit(monkeypatch):
    """Persistent buffers must not turn an absent input into a neighbour's."""

    stamp = 2_000_000_000
    neighbour = stamp - 33_333_333
    runner = _sensor_capture_runner(
        monkeypatch, [lambda: _deliver_batch(runner, stamp)])
    runner.on_color_image(_color_msg(neighbour, fill=3))
    runner.on_replay_camera_info(_camera_info_msg(neighbour))
    runner.on_replay_scan(_laser_scan_msg(stamp - 80_000_000))

    summary = runner.capture_measurement_window(10.0)

    [event] = summary['replay_events']
    assert event['rgb'] is None
    assert event['intrinsics'] is None
    assert event['scan'] is None
    assert event['scan_rotation'] is None
    assert event['depth_m'] is not None
    assert not runner.replay_capture_is_complete()
    assert any(
        '1 missing exact RGB and 1 missing camera context' in warning
        for warning in runner.warnings)


def test_capture_color_buffer_is_bounded_and_evicts_rather_than_substitutes(monkeypatch):
    from ridgeback_localization.synchronization import COLOR_BUFFER_DEPTH_DEFAULT

    first = 3_000_000_000
    runner = _sensor_capture_runner(
        monkeypatch, [lambda: _deliver_batch(runner, first)])
    for index in range(COLOR_BUFFER_DEPTH_DEFAULT + 5):
        runner.on_color_image(_color_msg(first + index * 33_333_333, fill=index))
    assert len(runner.sensor_color_buffer) == COLOR_BUFFER_DEPTH_DEFAULT

    summary = runner.capture_measurement_window(10.0)

    assert summary['replay_events'][0]['rgb'] is None


def test_consecutive_windows_only_freeze_their_own_batches_and_inputs(monkeypatch):
    """Buffers now outlive a window; events and live measurements must not."""

    first, second = 4_000_000_000, 9_000_000_000
    scripted = [lambda: _deliver_batch(runner, first)]
    runner = _sensor_capture_runner(monkeypatch, scripted)
    for stamp, fill in ((first, 11), (second, 22)):
        runner.on_color_image(_color_msg(stamp, fill=fill))
        runner.on_replay_camera_info(_camera_info_msg(stamp))
        runner.on_replay_scan(_laser_scan_msg(stamp))

    first_summary = runner.capture_measurement_window(10.0)
    scripted.append(lambda: _deliver_batch(runner, second))
    second_summary = runner.capture_measurement_window(10.0)

    assert [event['stamp_ns'] for event in first_summary['replay_events']] == [first]
    assert [event['stamp_ns'] for event in second_summary['replay_events']] == [second]
    [event] = second_summary['replay_events']
    assert int(event['rgb'][0, 0, 0]) == 22
    assert event['intrinsics_stamp_ns'] == second
    assert event['scan']['stamp_ns'] == second
    assert {e.stamp_ns for e in runner.capture_events.values()} == {second}


def _deliver_context(runner, stamp_ns):
    runner.on_color_image(_color_msg(stamp_ns, fill=stamp_ns % 251))
    runner.on_replay_camera_info(_camera_info_msg(stamp_ns))
    runner.on_replay_scan(_laser_scan_msg(stamp_ns))


def _deliver_sampled_batch(runner, stamp_ns, distance=2.0, source=None):
    _deliver_context(runner, stamp_ns)
    runner.on_replay_raw_detections(_raw_detections_msg(stamp_ns))
    runner.on_replay_depth_source(source or _depth_source_msg(stamp_ns))
    runner.on_replay_aligned_depth(_aligned_depth_msg(stamp_ns))
    runner.on_mask_measurement(_mask_measurement_msg(stamp_ns, distance))


def _sampled_runner(monkeypatch, scripted, *, batches):
    runner = _sensor_capture_runner(monkeypatch, scripted, mode='sampled_window')
    runner.capture_batches = batches
    return runner


def test_sampled_window_keeps_measuring_after_the_sample_is_full(monkeypatch):
    """Reaching the quota stops storage, never the live window or its scores."""

    stamps = [5_000_000_000 + index * 100_000_000 for index in range(4)]
    scripted = [
        (lambda stamp=stamp, distance=distance:
            _deliver_sampled_batch(runner, stamp, distance))
        for stamp, distance in zip(stamps, (2.0, 2.0, 2.4, 2.4))
    ]
    runner = _sampled_runner(monkeypatch, scripted, batches=2)

    started = time.monotonic()
    summary = runner.capture_measurement_window(0.2)

    assert time.monotonic() - started >= 0.2
    window = summary['sampled_window']
    assert [event['stamp_ns'] for event in summary['replay_events']] == stamps[:2]
    assert window['sampled_stamps_ns'] == stamps[:2]
    assert window['actual_samples'] == 2
    assert window['sample_coverage'] == 'complete'
    assert window['live_raw_batches'] == 4
    # The full window scores every batch it measured, sample or not.
    assert summary['total_events'] == 4
    assert window['live_measurement_events'] == 4
    assert {event.stamp_ns for event in summary['sampled_live_events'].values()} == set(
        stamps[:2])
    assert window['measurement_sec'] >= 0.2
    assert window['drain_sec'] < window['measurement_sec']
    assert window['complete']
    for event in summary['replay_events']:
        assert event['live_measurement']['stamp_ns'] == event['stamp_ns']
        assert event['depth_source']['depth_source'] == 'stereoscopic'
        assert event['depth_usable_max_m'] is None
    # Nothing outside the sample is held once the sample is full.
    assert not runner.replay_depth_buffer
    assert not runner.replay_depth_source_buffer


def test_sampled_reference_scores_only_the_stored_stamps(monkeypatch):
    """Same scorer as the full window, over the sampled live records alone."""

    from ridgeback_autonomy.benchmarking.reduction import summarize_capture_events
    from ridgeback_autonomy.benchmarking.scoring import score_scene
    from ridgeback_autonomy.benchmarking.simulation import GroundTruthInstance
    from ridgeback_autonomy.benchmarking.trial_results import build_trial_result

    stamps = [6_000_000_000 + index * 100_000_000 for index in range(4)]
    scripted = [
        (lambda stamp=stamp, distance=distance:
            _deliver_sampled_batch(runner, stamp, distance))
        for stamp, distance in zip(stamps, (2.0, 2.0, 2.4, 2.4))
    ]
    runner = _sampled_runner(monkeypatch, scripted, batches=2)
    runner.estimator_display_names = {'projective_ranging': 'projective'}
    runner.sampled_reference_rows = {'projective_ranging': []}
    runner.sampled_window_records = []
    trial = {'trial_id': 'single_rep1', 'repeat_index': 1}
    scene = SimpleNamespace(id='single', robots=(SimpleNamespace(yaw=0.0),))
    truth = [GroundTruthInstance(0, 'target', 2.25, 0.0, 2.0, 0.0, 2.0)]

    summary = runner.capture_measurement_window(0.2)
    runner.score_sampled_reference(trial, scene, truth, summary)

    [sampled] = runner.sampled_reference_rows['projective_ranging']
    assert sampled['frames_captured'] == 2
    assert sampled['trial_estimate_m'] == pytest.approx(2.0)
    assert runner.sampled_window_records == [summary['sampled_window']]
    full_score = score_scene(
        summary['usable_by_estimator'], truth, ('projective_ranging',),
        detector_fired=summary['any_detected'])
    [full] = build_trial_result(
        trial, scene, truth, full_score, ('projective_ranging',),
        runner.estimator_display_names, summary['usable_by_estimator'], '',
        summary['total_events'])['rows']['projective_ranging']
    # The deliberately larger full window answers differently, as it should.
    assert full['frames_captured'] == 4
    assert full['trial_estimate_m'] == pytest.approx(2.2)
    assert summarize_capture_events(
        summary['sampled_live_events'], ('projective_ranging',))['total_events'] == 2


def test_sampled_window_drain_completes_the_sample_but_admits_nothing(monkeypatch):
    """After the deadline neither population grows; the sample may complete."""

    first, late = 7_000_000_000, 7_100_000_000

    def raw_only():
        _deliver_context(runner, first)
        runner.on_replay_raw_detections(_raw_detections_msg(first))

    def past_deadline():
        time.sleep(0.15)

    def live_result_and_a_new_batch():
        runner.on_mask_measurement(_mask_measurement_msg(first))
        _deliver_sampled_batch(runner, late)

    def first_depth():
        runner.on_replay_depth_source(_depth_source_msg(first))
        runner.on_replay_aligned_depth(_aligned_depth_msg(first))

    runner = _sampled_runner(
        monkeypatch, [raw_only, past_deadline, live_result_and_a_new_batch, first_depth],
        batches=2)

    summary = runner.capture_measurement_window(0.1)

    window = summary['sampled_window']
    assert window['sampled_stamps_ns'] == [first]
    assert [event['stamp_ns'] for event in summary['replay_events']] == [first]
    assert window['live_raw_batches'] == 1
    # Neither the late result of the sampled batch nor the drain's new batch
    # joined the full window: it closed at its deadline.
    assert summary['total_events'] == 0
    assert {event.stamp_ns for event in summary['sampled_live_events'].values()} == {first}
    [event] = summary['replay_events']
    assert event['live_measurement']['stamp_ns'] == first
    assert event['depth_m'] is not None
    assert window['complete']
    assert window['actual_samples'] == 1
    assert window['sample_coverage'] == 'insufficient'
    assert any('insufficient sample coverage, 1/2' in warning for warning in runner.warnings)


def test_sampled_window_keeps_empty_batches_without_waiting_for_depth(monkeypatch):
    stamp = 8_000_000_000

    def empty_batch():
        _deliver_context(runner, stamp)
        runner.on_replay_raw_detections(_empty_raw_detections_msg(stamp))
        runner.on_mask_measurement(_empty_mask_measurement_msg(stamp))

    runner = _sampled_runner(monkeypatch, [empty_batch], batches=1)
    runner.capture_drain_sec = 2.0

    summary = runner.capture_measurement_window(0.05)

    [event] = summary['replay_events']
    window = summary['sampled_window']
    assert event['detections'] == [] and event['depth_m'] is None
    assert event['live_measurement']['detected'] is False
    assert window['complete']
    assert window['missing']['depth'] == 0
    assert window['drain_sec'] < 1.0
    assert summary['total_events'] == 1


def test_sampled_window_freezes_monocular_depth_only_with_its_declared_ceiling(monkeypatch):
    """No ceiling is guessed: depth without the live source's own is not frozen."""

    proper, unannounced, mislabelled = 9_000_000_000, 9_100_000_000, 9_200_000_000

    def deliver():
        _deliver_sampled_batch(
            runner, proper, source=_depth_source_msg(proper, 'monocular', 18.0))
        _deliver_context(runner, unannounced)
        runner.on_replay_raw_detections(_raw_detections_msg(unannounced))
        runner.on_replay_aligned_depth(_aligned_depth_msg(unannounced))
        runner.on_mask_measurement(_mask_measurement_msg(unannounced))
        _deliver_sampled_batch(
            runner, mislabelled, source=_depth_source_msg(mislabelled, 'stereoscopic'))

    runner = _sampled_runner(monkeypatch, [deliver], batches=3)
    runner.depth_source = 'monocular'

    summary = runner.capture_measurement_window(0.05)

    events = {event['stamp_ns']: event for event in summary['replay_events']}
    assert events[proper]['depth_usable_max_m'] == 18.0
    assert events[proper]['depth_source']['model_revision'] == 'rev'
    assert events[proper]['depth_source']['declared_max_depth_m'] == 20.0
    assert events[proper]['depth_m'].dtype == np.float32
    for stamp in (unannounced, mislabelled):
        assert events[stamp]['depth_m'] is None
        assert events[stamp]['depth_source'] is None
        assert events[stamp]['depth_usable_max_m'] is None
    window = summary['sampled_window']
    assert window['missing']['depth_source'] == 2
    assert not window['complete']


def test_sampled_window_records_the_scan_the_live_polar_row_used(monkeypatch):
    """Both callback orders freeze the actual live scan, not a later closer one."""

    from ridgeback_interfaces.msg import PolarBeams

    early, late = 11_000_000_000, 11_100_000_000

    def beams(stamp_ns, scan_stamp_ns):
        msg = PolarBeams()
        msg.header.stamp = _ros_stamp(stamp_ns)
        msg.scan_stamp = _ros_stamp(scan_stamp_ns)
        return msg

    def deliver():
        # The live result can name its scan before the raw batch is admitted.
        runner.on_replay_scan(_laser_scan_msg(early - 16_666_667))
        runner.on_live_polar_beams(beams(early, early - 16_666_667))
        _deliver_sampled_batch(runner, early)
        _deliver_sampled_batch(runner, late)
        runner.on_replay_scan(_laser_scan_msg(late - 16_666_667))
        runner.on_live_polar_beams(beams(late, late - 16_666_667))
        # This arrives after processing and is closer, but was not used live.
        runner.on_replay_scan(_laser_scan_msg(late + 8_333_333))

    runner = _sampled_runner(monkeypatch, [deliver], batches=2)

    summary = runner.capture_measurement_window(0.05)

    events = {event['stamp_ns']: event for event in summary['replay_events']}
    assert events[early]['live_scan_stamp_ns'] == early - 16_666_667
    assert events[early]['scan']['stamp_ns'] == early - 16_666_667
    assert events[late]['live_scan_stamp_ns'] == late - 16_666_667
    assert events[late]['scan']['stamp_ns'] == late - 16_666_667


def test_sampled_scan_choice_never_substitutes_a_missing_live_scan(monkeypatch):
    from ridgeback_interfaces.msg import PolarBeams

    stamp = 11_000_000_000
    chosen = stamp - 16_666_667

    def deliver():
        _deliver_sampled_batch(runner, stamp)
        msg = PolarBeams()
        msg.header.stamp = _ros_stamp(stamp)
        msg.scan_stamp = _ros_stamp(chosen)
        runner.on_live_polar_beams(msg)
        event = runner.replay_capture_events[stamp]
        assert event['scan'] is None
        assert event['scan_rotation'] is None
        assert event['scan_translation'] is None
        runner.on_replay_scan(_laser_scan_msg(chosen))

    runner = _sampled_runner(monkeypatch, [deliver], batches=1)
    summary = runner.capture_measurement_window(0.05)
    assert summary['replay_events'][0]['scan']['stamp_ns'] == chosen


@pytest.mark.parametrize('scan_before_live', [True, False])
def test_sampled_no_scan_decision_discards_provisional_scan(monkeypatch, scan_before_live):
    stamp, scan_stamp = 11_000_000_000, 10_991_666_667

    def deliver():
        runner.on_color_image(_color_msg(stamp, fill=7))
        runner.on_replay_camera_info(_camera_info_msg(stamp))
        if scan_before_live:
            runner.on_replay_scan(_laser_scan_msg(scan_stamp))
        runner.on_replay_raw_detections(_raw_detections_msg(stamp))
        runner.on_replay_depth_source(_depth_source_msg(stamp))
        runner.on_replay_aligned_depth(_aligned_depth_msg(stamp))
        message = _mask_measurement_msg(stamp)
        message.polar_profiling_status = [int(MissReason.NO_SCAN)]
        message.polar_profiling_distance_m = [float('nan')]
        message.polar_profiling_forward_m = [float('nan')]
        message.polar_profiling_lateral_m = [float('nan')]
        runner.on_mask_measurement(message)
        if not scan_before_live:
            runner.on_replay_scan(_laser_scan_msg(scan_stamp))

    runner = _sampled_runner(monkeypatch, [deliver], batches=1)
    runner.selected_mask_estimators = {'projective_ranging', 'polar_profiling'}
    runner.selected_estimators = ('projective_ranging', 'polar_profiling')
    summary = runner.capture_measurement_window(0.03)

    [event] = summary['replay_events']
    assert summary['sampled_window']['complete']
    assert event['live_scan_available'] is False
    assert event['scan'] is None
    assert event['scan_rotation'] is None
    assert event['scan_translation'] is None
    assert event['live_measurement']['detections'][0]['estimators']['polar_profiling']['status'] == 21
    # A later recorder callback must not resurrect an input live did not have.
    runner.attach_replay_scan(event)
    assert event['scan'] is None


def test_legacy_live_no_scan_replay_drops_only_the_provisional_input(tmp_path):
    event = _event(scan=True)
    event['live_scan_stamp_ns'] = None
    event['live_measurement'] = {'detections': [
        {'estimators': {'polar_profiling': {'status': int(MissReason.NO_SCAN)}}}]}
    writer = SensorCaptureWriter(tmp_path/'sensor', producer={'commit': 'old', 'parameters': {}})
    writer.write_trial(_trial(), [event])
    sensor = writer.finalize()
    original = {p: p.read_bytes() for p in sensor.root.rglob('*') if p.is_file()}

    _metadata, [loaded] = load_sensor_trial(sensor, sensor.trial_entries[0])

    assert loaded['live_scan_available'] is False
    assert loaded['scan'] is None
    assert replay_scan_points(loaded)[1] == MissReason.NO_SCAN
    assert loaded['depth_m'].tobytes() == event['depth_m'].tobytes()
    assert all(path.read_bytes() == contents for path, contents in original.items())


@pytest.mark.parametrize('live_status', [None, int(MissReason.UNSET), int(MissReason.OK)])
def test_replay_keeps_scan_without_definitive_live_absence(tmp_path, live_status):
    event = _event(scan=True)
    if live_status is not None:
        event['live_measurement'] = {'detections': [
            {'estimators': {'polar_profiling': {'status': live_status}}}]}
    writer = SensorCaptureWriter(tmp_path/'sensor', producer={'commit': 'old', 'parameters': {}})
    writer.write_trial(_trial(), [event])
    sensor = writer.finalize()

    _metadata, [loaded] = load_sensor_trial(sensor, sensor.trial_entries[0])

    assert loaded['scan']['ranges'].tobytes() == event['scan']['ranges'].tobytes()
    assert replay_scan_points(loaded)[1] == MissReason.OK


@pytest.mark.parametrize('live_record', [None, {'detections': []}])
def test_explicit_no_scan_input_round_trips_without_copying_live_outputs(tmp_path, live_record):
    event = _event(scan=True)
    event['live_scan_available'] = False
    event['live_measurement'] = live_record
    writer = SensorCaptureWriter(tmp_path/'sensor', producer={'commit': 'new', 'parameters': {}})
    writer.write_trial(_trial(), [event])
    sensor = writer.finalize()

    _metadata, [loaded] = load_sensor_trial(sensor, sensor.trial_entries[0])

    assert loaded['live_scan_available'] is False
    assert loaded['scan'] is None
    assert replay_scan_points(loaded)[1] == MissReason.NO_SCAN


@pytest.mark.parametrize('conflict', [
    {'live_scan_available': True},
    {'live_scan_stamp_ns': 120},
])
def test_conflicting_live_scan_metadata_is_rejected(tmp_path, conflict):
    event = _event(scan=True)
    event['live_measurement'] = {'detections': [
        {'estimators': {'polar_profiling': {'status': int(MissReason.NO_SCAN)}}}]}
    event.update(conflict)
    writer = SensorCaptureWriter(tmp_path/'sensor', producer={'commit': 'new', 'parameters': {}})
    writer.write_trial(_trial(), [event])
    sensor = writer.finalize()

    with pytest.raises(ValueError, match='contradicts|cannot name a selected scan'):
        load_sensor_trial(sensor, sensor.trial_entries[0])


def test_quota_mode_still_ends_the_window_at_the_batch_quota(monkeypatch):
    first, second = 10_000_000_000, 10_100_000_000

    def two_batches():
        _deliver_sampled_batch(runner, first)
        _deliver_sampled_batch(runner, second)

    runner = _sensor_capture_runner(monkeypatch, [two_batches])

    started = time.monotonic()
    summary = runner.capture_measurement_window(10.0)

    assert time.monotonic() - started < 5.0
    assert 'sampled_window' not in summary
    assert [event['stamp_ns'] for event in summary['replay_events']] == [first]
    assert {event.stamp_ns for event in runner.capture_events.values()} == {first}


def test_sampled_events_round_trip_their_live_record_and_depth_contract(tmp_path):
    from ridgeback_autonomy.benchmarking.sampled_capture import (
        live_record_matches_raw_batch,
    )

    event = _event()
    event['depth_usable_max_m'] = 18.0
    event['depth_source'] = {'depth_source': 'monocular', 'usable_max_m': 18.0}
    event['live_measurement'] = {
        'stamp_ns': 123, 'frame_id': 'camera', 'detected': True, 'count': 1,
        'image_width': WIDTH, 'image_height': HEIGHT,
        'detections': [{
            'bbox_xyxy': [30, 20, 50, 40], 'label': 'target', 'score': 0.9,
            'estimators': {'projective_ranging': {
                'distance_m': 2.0, 'forward_m': 2.0, 'lateral_m': 0.0, 'status': 0}},
        }],
    }
    sensor = _sensor(tmp_path, events=[event])

    _trial_data, [loaded] = load_sensor_trial(sensor, sensor.trial_entries[0])

    assert loaded['depth_usable_max_m'] == 18.0
    assert loaded['depth_source'] == event['depth_source']
    assert loaded['live_measurement'] == event['live_measurement']
    assert np.array_equal(loaded['depth_m'], event['depth_m'])
    assert live_record_matches_raw_batch(loaded['live_measurement'], loaded)
    loaded['live_measurement']['detections'][0]['bbox_xyxy'] = [31, 20, 50, 40]
    assert not live_record_matches_raw_batch(loaded['live_measurement'], loaded)


@pytest.mark.parametrize('producer', ['box', 'slimsam'])
@pytest.mark.parametrize(('ceiling', 'scored'), [(18.0, False), (20.0, True), (None, True)])
def test_frozen_depth_ceiling_filters_replay_as_the_live_node_does(
        tmp_path, producer, ceiling, scored):
    """The saved ceiling, not a loaded model, bounds frozen monocular depth.

    The target stands at 19 m: past an 18 m ceiling every masked pixel is a
    no-return, as it was for the live node that declared it; a 20 m ceiling and
    stereo's undeclared one both admit it.
    """

    event = _event()
    event['depth_m'][:, :] = 19.0
    event['depth_usable_max_m'] = ceiling
    sensor = _sensor(tmp_path, events=[event])
    if producer == 'box':
        cache = _box_cache(sensor, tmp_path / 'cache')
    else:
        cache = materialize_masks(
            sensor, tmp_path / 'cache', producer='slimsam', model='fake/model',
            code_provenance={'commit': 'abc', 'dirty_count': 0},
            segmenter_factory=_FakeSegmenter)

    _expanded, result = evaluate_sensor_capture(
        sensor, (cache,), (_variant('frozen', 'projective_ranging'),))

    row = result['frozen']['rows']['projective_ranging'][0]
    histogram = result['frozen']['status_histogram']['projective_ranging']
    if scored:
        assert row['outcome'] == 'scored'
        assert row['trial_estimate_m'] == pytest.approx(19.0 - 0.25, abs=0.05)
    else:
        assert row['outcome'] != 'scored'
        assert histogram.get(int(MissReason.OK), 0) == 0


def test_mask_region_cache_round_trip_preserves_none_empty_holes_and_extent(tmp_path):
    sensor = _sensor(tmp_path)
    blob = np.zeros((HEIGHT, WIDTH), dtype=bool)
    blob[18:42, 28:52] = True
    blob[25:28, 35:39] = False
    blob[10, 10] = True
    region = region_from_blob(blob, MaskPrecision.TIGHT)
    writer = MaskCacheWriter(
        tmp_path / 'cache', parent=sensor,
        producer={
            'commit': 'abc', 'dirty_count': 0, 'model': 'fake',
            'model_revision': 'one', 'dependencies': {}, 'parameters': {},
        },
    )
    writer.write_trial('trial', [[
        CachedMaskOutcome(region, MASK_STATUS_OK, 1.5),
        CachedMaskOutcome(None, MASK_STATUS_EMPTY_SEGMENTATION, 1.5),
        CachedMaskOutcome(
            empty_region(HEIGHT, WIDTH, MaskPrecision.TIGHT), MASK_STATUS_OK, 0.0),
    ]])
    cache = writer.finalize()

    loaded = load_mask_trial(cache, cache.trial_entries[0])[0]

    assert np.array_equal(loaded[0].region.to_full_array(), blob)
    assert loaded[0].region.origin_u == 10
    assert loaded[0].region.origin_v == 10
    assert loaded[0].region.precision is MaskPrecision.TIGHT
    assert loaded[1].region is None
    assert loaded[2].region.is_empty
    assert loaded[2].region is not None


def test_lineage_payload_corruption_and_incomplete_state_fail_before_evaluation(tmp_path):
    sensor = _sensor(tmp_path, 'sensor-a')
    other_event = _event()
    other_event['stamp_ns'] = 456
    other_sensor = _sensor(tmp_path, 'sensor-b', events=[other_event])
    cache = materialize_masks(
        sensor, tmp_path / 'cache', producer='box',
        code_provenance={'commit': 'abc', 'dirty_count': 0}, model=None)

    with pytest.raises(ValueError, match='parent artifact id mismatch'):
        load_artifact(cache.root, parent=other_sensor)

    payload = sensor.root / sensor.trial_entries[0]['payload']
    payload.write_bytes(payload.read_bytes() + b'corrupt')
    with pytest.raises(ValueError, match='payload hash mismatch'):
        load_artifact(sensor.root, require_parent=False)

    writer = SensorCaptureWriter(
        tmp_path / 'incomplete',
        producer={'commit': 'abc', 'dirty_count': 0, 'parameters': {}},
    )
    writer.write_trial(_trial(), [_event()])
    writer.mark_incomplete(reason='interrupted')
    with pytest.raises(ValueError, match='not complete'):
        load_artifact(tmp_path / 'incomplete', require_parent=False)


def test_materializer_signature_and_identity_change_with_mask_parameter(tmp_path):
    sensor = _sensor(tmp_path)
    first = materialize_masks(
        sensor, tmp_path / 'first', producer='slimsam', model='fake/model',
        code_provenance={'commit': 'abc', 'dirty_count': 0},
        prompt_padding_rel=0.05, segmenter_factory=_FakeSegmenter)
    second = materialize_masks(
        sensor, tmp_path / 'second', producer='slimsam', model='fake/model',
        code_provenance={'commit': 'abc', 'dirty_count': 0},
        prompt_padding_rel=0.10, segmenter_factory=_FakeSegmenter)

    assert first.id != second.id
    assert (
        first.manifest['producer']['signature_sha256']
        != second.manifest['producer']['signature_sha256'])
    region = load_mask_trial(first, first.trial_entries[0])[0][0].region
    assert region.origin_u == 29
    assert region.origin_v == 19

    with pytest.raises(ValueError, match='finite and non-negative'):
        materializer_producer_document(
            'slimsam', model='fake/model', model_revision=None,
            prompt_padding_rel=float('nan'), min_predicted_iou=0.5,
            device='auto', dtype='auto', preprocessing='transformers-default',
            code_provenance={'commit': 'abc', 'dirty_count': 0},
        )


@pytest.mark.parametrize(
    ('path', 'replacement'),
    [
        (('model',), 'candidate/model'),
        (('model_revision',), 'revision-b'),
        (('parameters', 'segmentation_prompt_padding_rel'), 0.10),
        (('parameters', 'segmentation_min_iou'), 0.75),
        (('parameters', 'segmentation_preprocessing'), 'processor-v2'),
        (('dependencies', 'transformers'), '99.0'),
        (('commit',), 'def'),
    ],
)
def test_producer_signature_covers_every_reproducibility_input(path, replacement):
    producer = {
        'commit': 'abc',
        'dirty_count': 0,
        'model': 'current/model',
        'model_revision': 'revision-a',
        'dependencies': {'numpy': '1.0', 'torch': '2.0', 'transformers': '3.0'},
        'parameters': {
            'segmentation_prompt_padding_rel': 0.05,
            'segmentation_min_iou': 0.5,
            'segmentation_preprocessing': 'transformers-default',
        },
    }
    changed = json.loads(json.dumps(producer))
    target = changed
    for key in path[:-1]:
        target = target[key]
    target[path[-1]] = replacement

    assert producer_signature(changed) != producer_signature(producer)


def test_box_and_slimsam_caches_feed_many_variants_without_model_rerun(tmp_path):
    sensor = _sensor(tmp_path)
    box = materialize_masks(
        sensor, tmp_path / 'box', producer='box',
        code_provenance={'commit': 'abc', 'dirty_count': 0})
    slim = materialize_masks(
        sensor, tmp_path / 'slim', producer='slimsam', model='fake/model',
        code_provenance={'commit': 'abc', 'dirty_count': 0},
        segmenter_factory=_FakeSegmenter)
    variants = (
        _variant('baseline', 'projective_ranging,euclidean_reconstruction'),
        _variant(
            'wide', 'projective_ranging,euclidean_reconstruction',
            isolation_2d_band_m='0.5'),
    )

    expanded, result = evaluate_sensor_capture(sensor, (box, slim), variants)
    parallel_expanded, parallel = evaluate_sensor_capture(
        sensor, (box, slim), variants, workers=2)

    assert parallel_expanded == expanded
    assert parallel == result
    assert [variant.name for variant in expanded] == [
        'box__baseline', 'box__wide', 'slim__baseline', 'slim__wide']
    for name in result:
        assert result[name]['rows']['projective_ranging'][0]['outcome'] == 'scored'
        assert result[name]['rows']['euclidean_reconstruction'][0]['outcome'] == 'scored'


def test_canonical_job_validates_profiles_resources_and_baseline(tmp_path):
    job = parse_job({
        'job_version': 1,
        'question': 'compare-mask-outputs',
        'profile': 'mask-output',
        'inputs': {'sensor_capture': '/sensor', 'mask_caches': ['/box', '/slim']},
        'sweep': {
            'sweep': {'name': 'paired'},
            'configs': [{
                'name': 'baseline', 'estimators': 'projective_ranging',
                'isolation_2d_band_m': 0.35,
            }],
        },
        'resources': {'measurement_workers': 2},
        'output_dir': '/new-output',
        'comparison_baseline': 'box:baseline',
    })
    assert job.profile == 'mask-output'
    assert job.measurement_workers == 2
    assert job.comparison_baseline == 'box:baseline'

    model_job = parse_job({
        'job_version': 1,
        'profile': 'mask-model',
        'inputs': {'sensor_capture': '/sensor'},
        'sweep': {
            'sweep': {'name': 'model'},
            'configs': [{'name': 'baseline', 'estimators': 'projective_ranging'}],
        },
        'materializations': [{'name': 'current', 'mask_producer': 'slimsam'}],
    })
    resolved = _materialization_kwargs(model_job.materializations[0])
    assert resolved['model'] == 'Zigeng/SlimSAM-uniform-50'
    assert resolved['preprocessing'] == 'transformers-default'

    incompatible = json.loads(json.dumps(model_job.document))
    incompatible['inputs']['mask_caches'] = ['/ignored-cache']
    with pytest.raises(ProfileValidationError) as caught:
        parse_job(incompatible)
    assert caught.value.as_dict() == {
        'field': 'inputs.mask_caches',
        'code': 'incompatible_input',
        'message': 'Profile "mask-model" does not consume input "mask_caches".',
        'profile': 'mask-model',
    }

    frozen_default = json.loads(json.dumps(job.document))
    frozen_default['sweep']['defaults'] = {'detector_fps': 7.0}
    with pytest.raises(ProfileValidationError) as caught:
        parse_job(frozen_default)
    assert caught.value.suggested_profile == 'live-system'

    # A live job routes to target_benchmark_sweep, so it must either name a
    # sweep file or carry one the configurator authored; an empty sweep is
    # neither, and nothing downstream could resolve it.
    live = json.loads(json.dumps(model_job.document))
    live['profile'] = 'live-system'
    live['inputs'] = {}
    live['materializations'] = None
    assert parse_job(live).sweep.configs[0].name == 'baseline'
    with pytest.raises(ProfileValidationError) as caught:
        parse_job({**live, 'sweep': ''})
    assert caught.value.code == 'live_sweep_requires_path'



def test_live_job_command_uses_its_persistent_detector_sweep(tmp_path):
    from ridgeback_autonomy.benchmarking.replay_jobs import command_argv, load_job
    from ridgeback_autonomy.benchmarking.target_benchmark_sweep import _environment_command

    sweep_path = tmp_path / 'live-sweep.yaml'
    sweep_path.write_text(yaml.safe_dump({
        'sweep': {'name': 'detector_identity'},
        'defaults': {
            'detector': 'owlv2', 'detection_model': 'sentinel-checkpoint',
            'target_labels': 'robot, person', 'detection_threshold': 0.7,
            'detector_fps': 4.0,
        },
        'configs': [{'name': 'baseline', 'estimators': 'projective_ranging'}],
    }))
    job_path = tmp_path / 'live-job.yaml'
    job_path.write_text(yaml.safe_dump({
        'job_version': 1, 'profile': 'live-system', 'inputs': {},
        'sweep': str(sweep_path), 'comparison_baseline': 'baseline',
    }))
    job = load_job(job_path)
    assert command_argv(str(job_path), job) == [
        'ros2', 'run', 'ridgeback_autonomy', 'target_benchmark_sweep', str(sweep_path)]
    command = _environment_command(job.sweep)
    assert 'detection_model:=sentinel-checkpoint' in command
    assert 'target_labels:=robot, person' in command
    assert 'detection_threshold:=0.7' in command
    assert 'detector_fps:=4.0' in command


def test_mask_output_job_runs_atomically_and_labels_claim_boundary(tmp_path):
    sensor = _sensor(tmp_path)
    box = materialize_masks(
        sensor, tmp_path / 'box', producer='box',
        code_provenance={'commit': 'abc', 'dirty_count': 0})
    output = tmp_path / 'output'
    job_path = tmp_path / 'job.yaml'
    job_path.write_text(yaml.safe_dump({
        'job_version': 1,
        'question': 'compare-mask-outputs',
        'profile': 'mask-output',
        'inputs': {
            'sensor_capture': str(sensor.root),
            'mask_caches': [str(box.root)],
        },
        'sweep': {
            'sweep': {'name': 'paired'},
            'configs': [{
                'name': 'baseline', 'estimators': 'projective_ranging',
            }],
        },
        'resources': {'measurement_workers': 1},
        'output_dir': str(output),
        'comparison_baseline': 'baseline',
    }, sort_keys=False), encoding='utf-8')

    assert replay_main([str(job_path)]) == 0

    replay = json.loads((output / 'results/replay.json').read_text())
    assert replay['profile']['id'] == 'mask-output'
    assert 'latency' not in replay['profile']['supported_claims']
    assert (output / 'results/baseline/projective_ranging.csv').is_file()
    assert not any(path.name.startswith(f'.{output.name}.partial') for path in tmp_path.iterdir())


def test_layered_replay_imports_without_ros_or_model_stack():
    package_dir = Path(__file__).parents[1]
    env = dict(os.environ)
    env['PYTHONPATH'] = os.pathsep.join(filter(None, (
        str(package_dir), env.get('PYTHONPATH', ''),
    )))
    script = '''
import importlib.abc
import sys

blocked = {
    'cv_bridge', 'geometry_msgs', 'rclpy', 'sensor_msgs', 'std_msgs',
    'tf2_ros', 'torch', 'transformers', 'visualization_msgs',
}

class BlockHeavy(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if any(fullname == name or fullname.startswith(name + '.') for name in blocked):
            raise ModuleNotFoundError(f'blocked import: {fullname}')
        return None

sys.meta_path.insert(0, BlockHeavy())
import ridgeback_autonomy.benchmarking.target_replay_benchmark
'''
    subprocess.run([sys.executable, '-c', script], check=True, env=env)
