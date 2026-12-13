"""Front-offset single source of truth (candidate patch, 2026-12-10; isolated copy only).

The measurement nodes subtract ``front_offset_m`` from the base-frame forward coordinate
(vehicle_frame.optical_to_base_planar / apply_vehicle_front_offset). The mission's
TargetLocalizationAdapter must add back exactly the same value, once.
"""
from __future__ import annotations

import ast
import math
from pathlib import Path

import pytest

from ridgeback_localization.core.vehicle_frame import (
    HARDWARE_FRONT_OFFSET_M,
    ROBOT_FRONT_OFFSET_M,
    apply_vehicle_front_offset,
    remove_vehicle_front_offset,
)
from test_target_localization_adapter import (  # noqa: E402  (shared fixtures)
    FakeTfBuffer, adapter, euclidean_values, measurement_message, observe,
)
from ridgeback_common.miss_reason import MissReason

PKG = Path(__file__).resolve().parents[1]
OFFSETS = [ROBOT_FRONT_OFFSET_M, HARDWARE_FRONT_OFFSET_M, 0.40, 0.0]


def _published(base_x, base_y, offset):
    lateral, forward = apply_vehicle_front_offset(base_y, base_x, front_offset_m=offset)
    return lateral, forward


def test_default_is_the_simulation_offset():
    assert adapter().front_offset_m == ROBOT_FRONT_OFFSET_M == 0.25


@pytest.mark.parametrize('offset', OFFSETS)
def test_offset_is_removed_exactly_once(offset):
    loc = adapter(FakeTfBuffer(x=10.0, y=-3.0), front_offset_m=offset)
    msg = measurement_message(stamp_ns=1_000, source_values=euclidean_values(lateral=0.2, forward=2.0))
    obs = observe(loc, msg).observation
    assert obs.base_x_m - obs.front_forward_m == pytest.approx(offset)        # once, not twice
    assert obs.base_x_m == pytest.approx(2.0 + offset)
    assert obs.map_x_m == pytest.approx(12.0 + offset)


@pytest.mark.parametrize('offset', OFFSETS)
def test_lateral_is_offset_invariant(offset):
    loc = adapter(FakeTfBuffer(), front_offset_m=offset)
    msg = measurement_message(stamp_ns=2_000, source_values=euclidean_values(lateral=-0.7, forward=1.5))
    assert observe(loc, msg).observation.base_y_m == pytest.approx(-0.7)


@pytest.mark.parametrize('offset', OFFSETS)
@pytest.mark.parametrize('bearing_deg', [-60, -45, -30, 0, 30, 45, 60])   # camera field of view
@pytest.mark.parametrize('robot_yaw', [0.0, 1.0, -2.5])
def test_producer_consumer_round_trip_at_all_bearings(offset, bearing_deg, robot_yaw):
    rng = 3.0
    bx, by = rng * math.cos(math.radians(bearing_deg)), rng * math.sin(math.radians(bearing_deg))
    lateral, forward = _published(bx, by, offset)
    loc = adapter(FakeTfBuffer(x=1.0, y=2.0, yaw=robot_yaw), front_offset_m=offset)
    msg = measurement_message(stamp_ns=3_000, source_values={'euclidean_reconstruction': [
        (lateral, forward, math.hypot(lateral, forward), int(MissReason.OK))]})
    obs = observe(loc, msg).observation
    c, s = math.cos(robot_yaw), math.sin(robot_yaw)
    assert obs.map_x_m == pytest.approx(1.0 + c * bx - s * by, abs=1e-6)
    assert obs.map_y_m == pytest.approx(2.0 + s * bx + c * by, abs=1e-6)


@pytest.mark.parametrize('bearing_deg', [-60, -30, 0, 30, 60])
def test_mismatch_is_a_constant_forward_shift(bearing_deg):
    """Documents the latent hardware defect: producer 0.465, consumer 0.25."""
    bx, by = 2.0 * math.cos(math.radians(bearing_deg)), 2.0 * math.sin(math.radians(bearing_deg))
    lateral, forward = _published(bx, by, HARDWARE_FRONT_OFFSET_M)
    loc = adapter(FakeTfBuffer(), front_offset_m=ROBOT_FRONT_OFFSET_M)
    msg = measurement_message(stamp_ns=4_000, source_values={'euclidean_reconstruction': [
        (lateral, forward, math.hypot(lateral, forward), int(MissReason.OK))]})
    obs = observe(loc, msg).observation
    assert obs.base_x_m - bx == pytest.approx(ROBOT_FRONT_OFFSET_M - HARDWARE_FRONT_OFFSET_M)   # -0.215
    assert obs.base_y_m == pytest.approx(by)


@pytest.mark.parametrize('offset', [ROBOT_FRONT_OFFSET_M, HARDWARE_FRONT_OFFSET_M])
def test_projective_fallback_uses_the_same_offset(offset):
    loc = adapter(FakeTfBuffer(), front_offset_m=offset)
    msg = measurement_message(stamp_ns=5_000, source_values={
        'euclidean_reconstruction': [(0.1, 2.0, 2.0, int(MissReason.UNSET))],
        'projective_ranging': [(0.1, 1.8, 1.8, int(MissReason.OK))]})
    obs = observe(loc, msg).observation
    assert obs.source == 'projective_ranging'
    assert obs.base_x_m == pytest.approx(1.8 + offset)


@pytest.mark.parametrize('offset', OFFSETS)
def test_vehicle_frame_round_trip(offset):
    lat, fwd = apply_vehicle_front_offset(0.3, 2.2, front_offset_m=offset)
    assert remove_vehicle_front_offset(lat, fwd, front_offset_m=offset) == pytest.approx((0.3, 2.2))


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), -0.1])
def test_invalid_offset_is_rejected(bad):
    with pytest.raises(ValueError):
        adapter(front_offset_m=bad)


def test_mission_node_passes_one_parameter_to_both_adapters():
    src = (PKG / 'ridgeback_autonomy/mission/mission_manager_node.py').read_text()
    assert "declare_parameter('target_front_offset_m', ROBOT_FRONT_OFFSET_M)" in src
    assert src.count('front_offset_m=self.target_front_offset_m') == 2


def test_mission_launch_forwards_one_front_offset_to_producer_and_consumer():
    tree = ast.parse((PKG / 'launch/ridgeback_mission.launch.py').read_text())
    text = ast.unparse(tree)
    assert "'target_front_offset_m': LaunchConfiguration('front_offset_m')" in text
    assert "'front_offset_m': LaunchConfiguration('front_offset_m')" in text   # exploration include
    assert "DeclareLaunchArgument('front_offset_m', default_value=str(ROBOT_FRONT_OFFSET_M)" in text


@pytest.mark.parametrize('offset', [ROBOT_FRONT_OFFSET_M, HARDWARE_FRONT_OFFSET_M])
def test_targets_behind_the_reporting_origin_are_rejected(offset):
    """Existing rule (target_localization.py: forward <= 0 -> nonpositive_measurement): the
    acceptance boundary moves with the offset (base x 0.25 m in simulation, 0.465 m on hardware)."""
    bx = offset - 0.01
    lateral, forward = _published(bx, 0.0, offset)
    loc = adapter(FakeTfBuffer(), front_offset_m=offset)
    msg = measurement_message(stamp_ns=6_000, source_values={'euclidean_reconstruction': [
        (lateral, forward, abs(forward), int(MissReason.OK))]})
    assert not observe(loc, msg).accepted
