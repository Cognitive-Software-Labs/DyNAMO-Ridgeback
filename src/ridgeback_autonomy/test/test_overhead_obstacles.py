"""Ground-truth-assisted overhead obstacles for the RoboCup arena (simulation evaluation only).

2026-11-21: the arena's tabletops and shelves (0.39-1.05 m) are invisible to both 2D LiDARs
(0.25 m), while the mast reaches 1.12 m; the mast passed 0.09 m from one and a frontier goal lay
under another. tools/overhead_obstacle_map.py marks what the LiDARs cannot see from the world's
collision mesh, and only the RoboCup mission adds it to both costmaps (maximum rule)."""
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path

import numpy as np
import pytest
import yaml
from launch import LaunchContext

ROOT = Path(__file__).resolve().parents[3]
PKG = Path(__file__).resolve().parents[1]
GZ = ROOT / 'src' / 'ridgeback_autonomy_gz'
MAP = GZ / 'sim' / 'overhead_obstacles' / 'robocup_hcc_arena'


def _module(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


tool = _module(ROOT / 'tools' / 'overhead_obstacle_map.py', 'overhead_obstacle_map')


def box(x0, x1, y0, y1, z0, z1):
    """Triangles of an axis-aligned box's six faces."""
    c = np.array([[x, y, z] for z in (z0, z1) for y in (y0, y1) for x in (x0, x1)], float)
    faces = [(0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5)]
    return np.array([[c[a], c[b], c[d]] for a, b, cc, d in faces for a, b, d in ((a, b, cc), (a, cc, d))])


def marked(triangles):
    pieces, covered = tool.invisible_pieces(triangles)
    return pieces, covered


def test_a_tabletop_on_legs_is_marked_and_a_wall_with_its_baseboard_is_not():
    top = box(0.0, 1.2, 0.0, 0.6, 0.72, 0.75)                         # above the LiDAR plane
    legs = np.concatenate([box(x, x + 0.04, y, y + 0.04, 0.0, 0.72) for x in (0.0, 1.16) for y in (0.0, 0.56)])
    wall = box(3.0, 3.1, 0.0, 2.0, 0.0, 2.2)                           # the LiDARs see it
    baseboard = box(2.99, 3.0, 0.0, 2.0, 0.0, 0.10)                    # 0.01 m proud, below the plane
    floor = box(-1.0, 4.0, -1.0, 3.0, -0.01, 0.0)
    pieces, covered = marked(np.concatenate([top, legs, wall, baseboard, floor]))
    xs = np.concatenate([p[:, 0] for p in pieces])
    assert pieces and xs.min() >= -1e-9 and xs.max() <= 1.2 + 1e-9    # only the tabletop
    assert covered > 0                                                 # the baseboard, near its wall


def test_geometry_above_the_mast_or_on_the_floor_is_not_marked():
    ceiling = box(0.0, 2.0, 0.0, 2.0, 2.5, 2.6)
    shelf_above_mast = box(0.0, 1.0, 0.0, 0.4, 1.3, 1.35)
    floor = box(-1.0, 3.0, -1.0, 3.0, -0.02, 0.0)
    assert marked(np.concatenate([ceiling, shelf_above_mast, floor]))[0] == []


def test_the_committed_arena_map_matches_its_mesh_and_blocks_the_recorded_hazards():
    provenance = json.loads((MAP.parent / 'robocup_hcc_arena.provenance.json').read_text())
    mesh = ROOT / provenance['source_mesh']
    assert hashlib.sha256(mesh.read_bytes()).hexdigest() == provenance['source_mesh_sha256']
    assert 'not a perception result' in provenance['what'] and provenance['valid_spawn_xyyaw'] == [0, 0, 0]
    meta = yaml.safe_load((MAP.parent / 'robocup_hcc_arena.yaml').read_text())
    raw = (MAP.parent / meta['image']).read_bytes().split(b'\n', 3)
    w, h = map(int, raw[1].split())
    image = np.frombuffer(raw[3][:w * h], np.uint8).reshape(h, w)[::-1]
    res, (ox, oy, _) = meta['resolution'], meta['origin']

    def occupied(x, y):
        return image[int((y - oy) / res), int((x - ox) / res)] == 0
    for hazard in [(-2.62, -2.97), (-4.0, -3.2), (1.3, -4.1), (1.88, -3.57), (1.75, 0.1)]:
        assert occupied(*hazard), hazard          # slab, south-east table (and its goal), 0.39 m top
    for free in [(0.0, 0.0), (1.78, -1.97), (-1.47, 0.39), (-1.30, -1.5), (4.0, 0.0), (-7.2, -0.9)]:
        assert not occupied(*free), free          # start, doorways, G1's spot: left to SLAM


def test_the_overlay_adds_only_a_keepout_filter_to_both_costmaps():
    # 2026-11-23: a second StaticLayer overwrote both costmaps (use_maximum is costmap-wide in
    # Jazzy), erasing walls and LiDAR obstacles; only the KeepoutFilter remains, layers untouched.
    overlay = yaml.safe_load((PKG / 'config' / 'nav2_overhead_obstacles.yaml').read_text())
    nav2 = _module(PKG / 'launch' / 'includes' / 'nav2.launch.py', 'nav2_launch')
    for costmap in ('local_costmap', 'global_costmap'):
        params = overlay[costmap][costmap]['ros__parameters']
        assert set(params) == {'filters', 'overhead_keepout'}         # no plugin list, no layer
        assert params['filters'] == ['overhead_keepout']
        keepout = params['overhead_keepout']
        assert keepout['plugin'] == 'nav2_costmap_2d::KeepoutFilter'
        assert keepout['filter_info_topic'] == nav2.KEEPOUT_INFO_TOPIC


def context(**values):
    ctx = LaunchContext()
    for k, v in values.items():
        ctx.launch_configurations[k] = v
    return ctx


def test_only_the_robocup_arena_in_gazebo_gets_the_map(monkeypatch):
    from ament_index_python import packages
    mission = _module(PKG / 'launch' / 'ridgeback_mission.launch.py', 'mission_launch_overhead')
    real = packages.get_package_share_directory
    monkeypatch.setattr(mission, 'get_package_share_directory',
                        lambda name: str(GZ) if name == 'ridgeback_autonomy_gz' else real(name))
    assert mission._overhead_obstacles_map(context(world='robocup_hcc_arena'), 'gz') == str(MAP) + '.yaml'
    for world in ('parking_demo', 'depot'):                              # hospital and depot unchanged
        assert mission._overhead_obstacles_map(context(world=world), 'gz') == ''
    assert mission._overhead_obstacles_map(context(world='robocup_hcc_arena'), 'isaac') == ''
    with pytest.raises(ValueError, match='valid only for spawn'):
        mission._overhead_obstacles_map(context(world='robocup_hcc_arena', x='1.0'), 'gz')


def test_nav2_adds_the_layer_and_map_server_only_when_asked():
    nav2 = _module(PKG / 'launch' / 'includes' / 'nav2.launch.py', 'nav2_launch_overhead')
    assert nav2._overhead_obstacles(context(overhead_obstacles_map=''), 'r100_0001') == ([], [])
    overlay, nodes = nav2._overhead_obstacles(context(overhead_obstacles_map=str(MAP) + '.yaml'), 'r100_0001')
    assert len(overlay) == 1 and len(nodes) == 4        # two map servers, the filter info, lifecycle
    with pytest.raises(FileNotFoundError):
        nav2._overhead_obstacles(context(overhead_obstacles_map='/nonexistent.yaml'), 'r100_0001')


def keepout_image():
    meta = yaml.safe_load((MAP.parent / 'robocup_hcc_arena.keepout.yaml').read_text())
    raw = (MAP.parent / meta['image']).read_bytes().split(b'\n', 3)
    w, h = map(int, raw[1].split())
    return np.frombuffer(raw[3][:w * h], np.uint8).reshape(h, w), meta


def test_the_keepout_mask_marks_the_same_cells_and_leaves_the_rest_unknown():
    keepout, meta = keepout_image()
    meta_main = yaml.safe_load((MAP.parent / 'robocup_hcc_arena.yaml').read_text())
    raw = (MAP.parent / meta_main['image']).read_bytes().split(b'\n', 3)
    w, h = map(int, raw[1].split())
    main = np.frombuffer(raw[3][:w * h], np.uint8).reshape(h, w)
    assert meta['origin'] == meta_main['origin'] and meta['resolution'] == meta_main['resolution']
    assert ((keepout == 0) == (main == 0)).all()                     # the same obstacle cells
    assert set(np.unique(keepout[keepout != 0])) == {205}            # never free: unknown elsewhere


def test_a_shifted_and_rotated_spawn_moves_the_geometry_into_the_map_frame():
    top = box(2.0, 2.4, -0.2, 0.2, 0.8, 0.82)
    moved = tool.world_to_map(top, (1.0, 0.0, math.pi / 2))         # robot spawned at (1, 0) facing +y
    centre = moved.reshape(-1, 3)[:, :2].mean(0)
    assert centre == pytest.approx((0.0, -1.2), abs=1e-9)           # 1.2 m to the robot's right
    assert np.allclose(moved[..., 2], top[..., 2])


def test_the_mission_planning_grid_gets_the_same_obstacles_over_unknown_and_free_cells(monkeypatch):
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from test_mission_manager import FakePathClient, FakePauseClient, FakeTfBuffer, WallClock
    from ridgeback_autonomy.mission.mission_manager_node import MissionManagerNode
    rclpy.init()
    try:
        m = MissionManagerNode(tf_buffer=FakeTfBuffer(), pause_client=FakePauseClient(),
                               compute_path_client=FakePathClient(), monotonic=WallClock())

        def grid_msg(values, origin=(0.0, 0.0), size=40):
            msg = OccupancyGrid()
            msg.header.frame_id = 'map'
            msg.info.resolution = 0.05
            msg.info.width = msg.info.height = size
            msg.info.origin.position.x, msg.info.origin.position.y = origin
            msg.info.origin.orientation.w = 1.0
            msg.data = list(values)
            return msg
        slam = np.zeros((40, 40), int)
        slam[:, 20:] = -1                                            # east half unmapped
        slam[5, 5] = 100                                             # a SLAM obstacle outside the mask
        mask = np.zeros((40, 40), int)
        mask[10:14, 15:25] = 100                                     # a tabletop over both halves
        m._on_overhead_mask(grid_msg(mask.ravel(), origin=(0.5, 0.5)))  # its own origin: 10 cells over
        fused = m._planning_grid(grid_msg(slam.ravel()))
        assert (fused.data[20:24, 25:35] == 100).all()               # marked over free and unknown
        assert fused.data[5, 5] == 100 and fused.data[30, 30] == -1  # SLAM kept, unknown stays unknown
        assert (fused.data[:20, :20][fused.data[:20, :20] == 0]).size > 0   # free elsewhere stays free
        m._on_overhead_mask(grid_msg(mask.ravel(), origin=(0.5, 0.5)))
        other = grid_msg(mask.ravel())
        other.header.frame_id = 'odom'
        before = m._overhead_mask
        m._on_overhead_mask(other)                                    # another frame: refused
        assert m._overhead_mask is before
        m.destroy_node()
    finally:
        rclpy.shutdown()


def test_both_costmaps_read_the_robot_namespace_scans_not_their_own():
    # 2026-11-23: relative observation topics resolved under /<ns>/<costmap>/, where nothing
    # publishes; neither costmap's LiDAR layer received a scan. The launch rewrites them.
    import tempfile
    from nav2_common.launch import RewrittenYaml
    nav2 = _module(PKG / 'launch' / 'includes' / 'nav2.launch.py', 'nav2_launch_topics')
    source = PKG / 'config' / 'nav2_params.yaml'
    keys = nav2.costmap_sensor_topics(yaml.safe_load(source.read_text()))
    assert len(keys) == 4                                    # both scans, both costmaps
    ctx = context(namespace='r100_0001')
    from launch.substitutions import LaunchConfiguration
    rewritten = RewrittenYaml(source_file=str(source), root_key='r100_0001', convert_types=True,
                              param_rewrites={k: nav2._absolute(LaunchConfiguration('namespace'), t)
                                              for k, t in keys.items()}).perform(ctx)
    params = yaml.safe_load(open(rewritten))['r100_0001']
    for costmap, layer in (('local_costmap', 'voxel_layer'), ('global_costmap', 'obstacle_layer')):
        cfg = params[costmap][costmap]['ros__parameters'][layer]
        assert cfg['scan']['topic'] == '/r100_0001/sensors/lidar2d_0/scan'
        assert cfg['scan_rear']['topic'] == '/r100_0001/sensors/lidar2d_1/scan'
    collision = params['collision_monitor']['ros__parameters']
    assert collision['scan']['topic'] == 'sensors/lidar2d_0/scan'   # a node in /<ns>: already right
