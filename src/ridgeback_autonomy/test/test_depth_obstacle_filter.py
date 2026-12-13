"""Elevated-obstacle source (opt-in development candidate): filtering and the Nav2 overlay."""
from pathlib import Path

import numpy as np
import yaml

from ridgeback_autonomy.mission.depth_obstacle_filter import filter_points, grow_polygon
from ridgeback_autonomy.mission.parking_geometry import load_nav2_footprint

CONFIG = Path(__file__).resolve().parents[1] / 'config'
FOOTPRINT = load_nav2_footprint(str(CONFIG / 'nav2_params.yaml'))
KW = dict(min_height_m=0.05, max_height_m=1.20, self_margin_m=0.05, max_range_m=3.0)


def test_floor_robot_self_too_high_and_far_points_are_removed_elevated_obstacles_kept():
    pts = np.array([[1.0, 0.0, 0.01],     # floor
                    [0.2, 0.0, 0.50],     # inside the robot outline: self return
                    [1.0, 0.0, 1.50],     # above the robot
                    [4.0, 0.0, 0.90],     # beyond the range limit
                    [1.0, 0.1, 0.90],     # G1 forearm height ahead: kept
                    [0.8, -0.3, 0.76]])   # tabletop edge ahead: kept
    kept = filter_points(pts, (0.27, 0.0), FOOTPRINT, **KW)
    assert sorted(map(tuple, kept.round(2))) == [(0.8, -0.3, 0.76), (1.0, 0.1, 0.9)]


def test_nonfinite_points_are_ignored_and_the_outline_grows_outward():
    kept = filter_points(np.array([[np.nan, 0, 0.5], [1.0, 0, 0.5]]), (0.27, 0.0), FOOTPRINT, **KW)
    assert len(kept) == 1
    grown = np.array(grow_polygon(FOOTPRINT, 0.05))
    assert grown[:, 0].min() < min(x for x, _ in FOOTPRINT)


def test_the_overlay_adds_one_depth_source_to_the_monitor_and_the_local_costmap():
    o = yaml.safe_load((CONFIG / 'elevated_obstacle_protection.yaml').read_text())
    cm = o['collision_monitor']['ros__parameters']
    assert cm['observation_sources'] == ['scan', 'scan_rear', 'depth_obstacles']
    assert cm['depth_obstacles']['topic'] == 'sensors/camera_0/obstacle_points'
    assert cm['depth_obstacles']['min_height'] < 0.85 and cm['depth_obstacles']['max_height'] > 0.95
    voxel = o['local_costmap']['local_costmap']['ros__parameters']['voxel_layer']
    assert voxel['observation_sources'].split() == ['scan', 'scan_rear', 'depth_obstacles']
    assert voxel['depth_obstacles']['clearing'] and voxel['depth_obstacles']['observation_persistence'] == 0.0
    # the base configuration is unchanged: opt-in only
    base = yaml.safe_load((CONFIG / 'nav2_params.yaml').read_text())
    assert base['collision_monitor']['ros__parameters']['observation_sources'] == ['scan', 'scan_rear']
