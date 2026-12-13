"""Shared paths and read-only repository imports for the final-evaluation tooling.

Evaluation tooling only: nothing here is imported by the robot software, and nothing
here feeds ground truth to it. Importing this module adds the repository's pure-Python
packages to sys.path (no ROS needed) and disables bytecode writing, so running the
tools or their tests leaves no __pycache__ in the source tree.
"""
from __future__ import annotations

import math
import os
import sys
from pathlib import Path

sys.dont_write_bytecode = True

TOOL_DIR = Path(__file__).resolve().parent
REPO = TOOL_DIR.parents[1]
for _pkg in ('src/ridgeback_autonomy', 'src/ridgeback_localization', 'src/ridgeback_common'):
    if str(REPO / _pkg) not in sys.path:
        sys.path.insert(0, str(REPO / _pkg))

DEFAULT_SCENARIOS = REPO / 'src/ridgeback_autonomy/config/parking_scenarios.yaml'
DRAFT_SCENARIOS = TOOL_DIR / 'scenarios/parking_scenarios_final_eval_draft.yaml'
NAV2_PARAMS = REPO / 'src/ridgeback_autonomy/config/nav2_params.yaml'
GZ_WORLDS = REPO / 'src/ridgeback_autonomy_gz/sim/worlds'
GZ_ASSETS = REPO / 'src/ridgeback_autonomy_gz/sim/benchmark_assets.yaml'
ROBOT_NAMESPACE = 'r100_0001'
# Gazebo model names (truth_track.py, simulation_startup.DEMO_G1).
GZ_ROBOT_MODEL = 'r100_0001/robot'
GZ_G1_MODEL = 'bench_parking_demo_g1'
# Isaac: exact planar base_link pose from the drive rig (ros_io.py: ground_truth/pose, frame "world").
ISAAC_TRUTH_TOPIC = f'/{ROBOT_NAMESPACE}/ground_truth/pose'

# Thresholds of the thesis functional requirements (Tables 3.1, 3.2, 6.9). Read here only to
# evaluate recordings; the robot's own values live in its source and are never changed here.
FR = {
    'effective_reach_m': (0.4951, 0.54),       # FR-04 planned basket distance
    'occupied_center_clearance_m': 0.08,       # FR-05
    'g1_reference_gap_m': 0.29,                # FR-05 planned G1-reference gap
    'max_route_checks': 16, 'batch_size': 6,   # FR-06
    'request_timeout_s': 3.0, 'batch_timeout_s': 10.0,
    'preparking_xy_m': 0.08, 'final_xy_m': 0.03, 'yaw_rad': 0.12,   # FR-07
    'actual_reach_m': (0.30, 0.60),            # FR-08 actual basket distance
    'wait_s': 5.0, 'departure_xy_m': 0.08, 'departure_yaw_rad': 0.12, 'return_xy_m': 0.40,
    'max_attempts': 3,                         # FR-09
}
# Supervisor update 2 (2026-12-10): the task requires a safe departure from the handover and continued
# autonomous navigation, NOT a return to an exact pose. Reported as a separate verdict
# (verified_task_su2); the historical FR-09 departure/return pose checks above stay unchanged.
# Interaction radius = largest found horizontal fingertip reach of the Isaac G1 (upright / waist yaw);
# 0.810 for full waist (P1 torso-mode decision pending).
SU2 = {'interaction_radius_m': 0.694, 'no_approach_resolution_m': 0.01}
TASK_POINT_BASE = (-0.28, 0.0)   # basket centre in base_link (parking_planner.py:41-42)


def wrap(angle: float) -> float:
    """Angle wrapped to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def env_flag(name: str) -> bool:
    return os.environ.get(name, '') not in ('', '0', 'false', 'False')
