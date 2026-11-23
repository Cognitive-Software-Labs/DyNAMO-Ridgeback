"""Narrow-passage crossings in the explorer: align, cross at that heading, resume the goal;
a genuine stall (not slow motion) is cancelled, and only a checked straight retreat backs out,
once; anything else stops and marks the passage blocked."""
import math
from types import SimpleNamespace

import numpy as np
import pytest
import rclpy
from action_msgs.msg import GoalStatus
from nav_msgs.msg import OccupancyGrid
from rclpy.parameter import Parameter
from rclpy.task import Future

from ridgeback_autonomy.frontier_explorer import passage_navigation as pn

RES = 0.05


def doorway_msg(gap=1.0, size=10.0, blocked_at=None, data=None):
    n = int(round(size / RES))
    if data is None:
        data = np.zeros((n, n), dtype=np.int16)
        xs = (np.arange(n) + 0.5) * RES
        data[np.ix_(np.abs(xs - 5.0) >= gap / 2, np.abs(xs - 5.0) <= 0.05)] = 100
    if blocked_at is not None:
        r, c = int(blocked_at[1] / RES), int(blocked_at[0] / RES)
        data[r - 1:r + 2, c - 1:c + 2] = 100
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.info.resolution = RES
    msg.info.width = msg.info.height = n
    msg.info.origin.orientation.w = 1.0
    msg.data = data.ravel().tolist()
    return msg


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


class Calls:
    """An action or service client stub: records requests, answers on demand."""
    def __init__(self):
        self.calls = []

    def server_is_ready(self):
        return True

    service_is_ready = server_is_ready

    def send_goal_async(self, goal):
        f = Future()
        self.calls.append((goal, f))
        return f

    def call_async(self, request):
        f = Future()
        f.set_result(SimpleNamespace(results=[SimpleNamespace(successful=True)] * len(request.parameters)))
        self.calls.append((request, f))
        return f


def path_result(client, points, status=GoalStatus.STATUS_SUCCEEDED):
    _, future = client.calls[-1]
    handle = SimpleNamespace(accepted=True, result=Future())
    handle.get_result_async = lambda: handle.result
    future.set_result(handle)
    poses = []
    for x, y in points:
        p = SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y)))
        poses.append(p)
    handle.result.set_result(SimpleNamespace(status=status, result=SimpleNamespace(path=SimpleNamespace(poses=poses))))


def straight(a, b, n=80):
    return [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)]


@pytest.fixture
def explorer(monkeypatch):
    from ridgeback_autonomy.frontier_explorer.frontier_explorer_node import FrontierExplorerNode
    rclpy.init()
    nodes = []
    clock = Clock()
    monkeypatch.setattr(pn.time, 'monotonic', clock)

    def create(gap=1.0, **costmap):
        node = FrontierExplorerNode(parameter_overrides=[Parameter('narrow_passage_enabled', value=True)])
        nodes.append(node)
        node.costmap_callback(doorway_msg(gap, **costmap))
        p = node.passages
        p.path_client, p.param_client, p.backup_client, p.follow_client = Calls(), Calls(), Calls(), Calls()
        speeds = []
        p.speed_publisher = SimpleNamespace(publish=lambda msg: speeds.append(msg.speed_limit))
        state = {'pose': (2.5, 5.0, 0.0)}
        p.robot_pose = lambda **kw: state['pose']
        p.live_points = lambda robot: (np.zeros(0), np.zeros(0))
        p.motion.ready = lambda *a: True
        sent = []

        def send(target, start=None, *, yaw=None, behavior_tree=''):
            sent.append((tuple(target), yaw, behavior_tree))
            return True
        node.send_goal_to_nav2 = send
        follow = p.follow_client.send_goal_async

        def follow_path(goal):
            # The crossing leg: Nav2's controller on exactly this route.
            last = goal.path.poses[-1].pose
            sent.append(((last.position.x, last.position.y),
                         2 * math.atan2(last.orientation.z, last.orientation.w), 'follow_path'))
            node.mission_guard.goal_pending = False
            return follow(goal)
        p.follow_client.send_goal_async = follow_path
        node.current_goal = (150, 100)
        node.test = SimpleNamespace(state=state, sent=sent, clock=clock, speeds=speeds)
        return node

    yield create
    for node in nodes:
        node.destroy_node()
    rclpy.shutdown()


def start_crossing(node, target=(7.5, 5.0)):
    with node.mission_guard.lock:
        assert node.passages.navigate(target, (2.5, 5.0))
    path_result(node.passages.path_client, straight((2.5, 5.0), target))
    return node.passages.crossing


def finish_leg(node, status=GoalStatus.STATUS_SUCCEEDED, pose=None):
    if pose is not None:
        node.test.state['pose'] = pose
    with node.mission_guard.lock:
        node.mission_guard.goal_pending = False              # Nav2 answered and finished it
        node.passages.on_leg_result(status)


def tolerances(node):
    return [tuple(p.value.double_value for p in req.parameters) for req, _ in node.passages.param_client.calls]


def test_a_fitting_doorway_is_aligned_crossed_and_the_goal_resumed(explorer):
    node = explorer()
    c = start_crossing(node)
    assert c['phase'] == 'align'
    (align, yaw, bt), = node.test.sent
    assert align[0] < 5.0 - 0.48 and abs(yaw) < 0.1 and bt == pn.NO_RECOVERY_BT
    finish_leg(node, pose=(*align, yaw))
    assert c['phase'] == 'cross'
    release, ryaw, rbt = node.test.sent[-1]
    assert release[0] > 5.0 + 0.48 and ryaw == pytest.approx(yaw) and rbt == 'follow_path'
    goal, _ = node.passages.follow_client.calls[-1]
    assert goal.controller_id == 'FollowPath' and goal.goal_checker_id == 'general_goal_checker'
    ys = [q.pose.position.y for q in goal.path.poses]
    assert max(ys) - min(ys) < 0.011                               # the checked straight line
    assert node.test.speeds == [0.15]                              # slow while crossing
    finish_leg(node, pose=(*release, ryaw))
    assert c['phase'] == 'replanning' and node.test.speeds == [0.15, 0.0]
    path_result(node.passages.path_client, straight(release, (7.5, 5.0)))
    assert node.passages.crossing is None
    assert node.test.sent[-1] == ((7.5, 5.0), None, '')            # the goal, as before
    assert tolerances(node) == [(0.05, 0.10), (0.10, 0.15), (0.40, 3.15)]   # shared restored


def test_without_a_passage_the_goal_goes_out_unchanged(explorer):
    node = explorer()
    with node.mission_guard.lock:
        node.passages.navigate((4.0, 2.0), (2.5, 2.0))
    path_result(node.passages.path_client, straight((2.5, 2.0), (4.0, 2.0)))
    assert node.test.sent == [((4.0, 2.0), None, '')] and node.passages.param_client.calls == []


def test_a_doorway_too_narrow_is_refused_without_driving(explorer):
    node = explorer(gap=0.85)
    start_crossing(node)
    assert node.test.sent == [] and node.passages.crossing is None and node.current_goal is None
    assert 'passage refused' in node.passages.reports[-1]['outcome']


def crossing_at(node, x):
    c = start_crossing(node)
    align, yaw, _ = node.test.sent[-1]
    finish_leg(node, pose=(*align, yaw))
    node.test.state['pose'] = (x, 5.0, 0.0)
    with node.mission_guard.lock:
        c['window'] = (node.test.clock.t, node.test.state['pose'], None)
        c['best'] = None
    return c


def tick(node, seconds, step=0.5, dx=0.0, distance=None):
    for _ in range(int(seconds / step)):
        node.test.clock.t += step
        x, y, yaw = node.test.state['pose']
        node.test.state['pose'] = (x + dx, y, yaw)
        if distance is not None:
            node.passages.on_feedback(distance)
        with node.mission_guard.lock:
            node.passages.poll()


def test_slow_motion_and_a_short_hesitation_are_not_stalls(explorer):
    node = explorer()
    node.mission_guard.cancel = lambda: pytest.fail('cancelled while moving')
    c = crossing_at(node, 4.9)
    tick(node, 30, dx=0.005)                                     # 1 cm/s under the collision monitor
    tick(node, 8)                                                # then hesitates 8 s
    tick(node, 5, dx=0.01)
    assert c['phase'] == 'cross'


def test_a_genuine_stall_is_cancelled_then_retreats_slowly_after_a_checked_stop(explorer):
    node = explorer()
    cancels = []
    node.mission_guard.cancel = lambda: cancels.append(True)
    c = crossing_at(node, 4.9)
    tick(node, 13, distance=1.2)
    assert cancels and c['phase'] == 'stall_cancel'
    finish_leg(node, GoalStatus.STATUS_CANCELED)                 # Nav2 released the goal
    assert c['phase'] == 'settle'
    tick(node, 0.5)                                               # stop confirmed, sensors fresh
    assert c['phase'] == 'retreat'
    goal, _ = node.passages.backup_client.calls[-1]
    assert goal.speed == pytest.approx(0.05)
    assert goal.target.x == pytest.approx(4.9 - c['passage'].align[0], abs=0.01)


def test_a_retreat_toward_an_obstacle_stops_and_blocks_the_passage(explorer):
    node = explorer()
    node.mission_guard.cancel = lambda: None
    c = crossing_at(node, 4.9)
    node.passages.live_points = lambda robot: (np.array([4.2]), np.array([5.0]))   # behind the robot
    tick(node, 13)
    finish_leg(node, GoalStatus.STATUS_CANCELED)
    tick(node, 0.5)
    assert node.passages.crossing is None and node.passages.backup_client.calls == []
    assert 'retreat not safe' in node.passages.reports[-1]['outcome'] and node.passages.blocked
    assert node.current_goal is None


@pytest.mark.parametrize('problem', ['lidar_stale: sensors/lidar2d_0/scan', 'odometry'])
def test_stale_sensors_or_an_unconfirmed_stop_stop_there(explorer, problem):
    node = explorer()
    node.mission_guard.cancel = lambda: None
    if problem == 'odometry':
        node.passages.motion.ready = lambda *a: False
    crossing_at(node, 4.9)
    if problem != 'odometry':
        node.passages.live_points = lambda robot: problem
    tick(node, 13)
    finish_leg(node, GoalStatus.STATUS_CANCELED)
    tick(node, 11)
    assert node.passages.crossing is None and node.passages.backup_client.calls == []
    assert node.passages.reports[-1]['outcome'].startswith('passage blocked')


def test_one_retry_only_then_the_passage_is_blocked(explorer):
    node = explorer()
    node.mission_guard.cancel = lambda: None
    c = crossing_at(node, 4.9)
    tick(node, 13)
    finish_leg(node, GoalStatus.STATUS_CANCELED)
    tick(node, 0.5)
    align = c['passage'].align
    finish_leg(node, pose=(4.2, 5.0, 0.0))                       # the retreat
    finish_leg(node, pose=align)                                  # realigned
    assert c['attempts'] == 1 and c['phase'] == 'replanning'
    path_result(node.passages.path_client, straight(align[:2], (7.5, 5.0)))
    finish_leg(node, pose=align)                                  # aligned again
    node.test.state['pose'] = (4.9, 5.0, 0.0)
    with node.mission_guard.lock:
        c['window'] = (node.test.clock.t, node.test.state['pose'], None)
        c['best'] = None
    tick(node, 13)
    assert node.passages.crossing is None and len(node.passages.backup_client.calls) == 1
    assert 'second crossing attempt stalled' in node.passages.reports[-1]['outcome']


def test_an_obstacle_appearing_in_the_passage_before_the_retry_refuses_it(explorer):
    node = explorer()
    node.mission_guard.cancel = lambda: None
    c = crossing_at(node, 4.9)
    tick(node, 13)
    finish_leg(node, GoalStatus.STATUS_CANCELED)
    tick(node, 0.5)
    finish_leg(node, pose=(4.2, 5.0, 0.0))
    finish_leg(node, pose=c['passage'].align)
    node.costmap_callback(doorway_msg(blocked_at=(5.0, 5.3)))   # now in the doorway
    path_result(node.passages.path_client, straight(c['passage'].align[:2], (7.5, 5.0)))
    assert node.passages.crossing is None
    assert 'passage refused' in node.passages.reports[-1]['outcome']


def test_a_pause_while_planning_abandons_the_crossing(explorer):
    node = explorer()
    with node.mission_guard.lock:
        node.passages.navigate((7.5, 5.0), (2.5, 5.0))
    node.mission_guard.paused = True
    node.exploration_callback()
    assert node.passages.crossing is None
    path_result(node.passages.path_client, straight((2.5, 5.0), (7.5, 5.0)))   # late plan: ignored
    assert node.test.sent == []


def test_off_by_default_for_other_exploration_users(explorer):
    from ridgeback_autonomy.frontier_explorer.frontier_explorer_node import FrontierExplorerNode
    node = FrontierExplorerNode()
    try:
        assert not node.passages.enabled and not node.passages.active
    finally:
        node.destroy_node()


def test_a_frontier_goal_is_planned_and_checked_before_anything_drives(explorer):
    node = explorer()
    node.current_goal = None
    node.find_safe_frontier = lambda robot, clusters=None: (150, 100)       # (7.5, 5.0)
    node._publish_frontier_markers = lambda *a: None
    node.select_new_frontier_goal((50, 100))                                 # robot at (2.5, 5.0)
    assert node.current_goal == (150, 100) and node.test.sent == []          # planning first
    goal, _ = node.passages.path_client.calls[-1]
    assert (goal.goal.pose.position.x, goal.goal.pose.position.y) == pytest.approx((7.525, 5.025))
    path_result(node.passages.path_client, straight((2.5, 5.0), (7.5, 5.0)))
    assert node.passages.crossing['phase'] == 'align'


def test_a_g1_pause_during_a_crossing_abandons_it_without_blocking_or_touching_the_checker(explorer):
    from std_srvs.srv import Trigger
    node = explorer()
    c = crossing_at(node, 4.9)
    calls = len(node.passages.param_client.calls)
    node.mission_guard.request_pause(Trigger.Request(), Trigger.Response())   # the mission's pause
    finish_leg(node, GoalStatus.STATUS_CANCELED)
    assert node.passages.crossing is None and node.passages.blocked == []
    assert node.passages.reports[-1]['outcome'] == 'abandoned: exploration paused'
    assert len(node.passages.param_client.calls) == calls                     # checker untouched


# 2026-11-21 RoboCup replay: in the west corridor, aligned, every goal was refused for want of
# a turning pose; refused goals were picked again 121 times and exploration never finished.

def corridor_data(width=1.05, x0=1.0, x1=6.0):
    n = 200
    data = np.zeros((n, n), dtype=np.int16)
    c = (np.arange(n) + 0.5) * RES
    data[(np.abs(c[:, None] - 5.0) >= width / 2 - 1e-6) & (c[None, :] > x0) & (c[None, :] < x1)] = 100
    return data


def test_aligned_in_a_corridor_it_crosses_from_where_it_stands(explorer):
    node = explorer()
    node.costmap_callback(doorway_msg(data=corridor_data()))
    node.test.state['pose'] = (4.0, 5.0, 0.05)
    with node.mission_guard.lock:
        node.passages.navigate((8.0, 5.0), (4.0, 5.0))
    path_result(node.passages.path_client, straight((4.0, 5.0), (8.0, 5.0)))
    c = node.passages.crossing
    assert c['phase'] == 'cross' and c['passage'].mode == 'in_place'
    (release, yaw, bt), = node.test.sent                         # no alignment leg, no turn
    assert release[0] > 6.48 and yaw == pytest.approx(0.05) and bt == 'follow_path'


def test_a_crossing_stops_where_the_map_ends_then_continues_once_it_is_mapped(explorer):
    node = explorer()
    known = doorway_msg()
    data = np.array(known.data, dtype=np.int16).reshape(200, 200)
    beyond = data.copy()
    beyond[:, 119:] = np.where(beyond[:, 119:] >= 100, 100, -1)        # unmapped past x 5.95
    node.costmap_callback(doorway_msg(data=beyond))
    c = start_crossing(node)
    assert c['passage'].partial
    align, yaw, _ = node.test.sent[-1]
    finish_leg(node, pose=(*align, yaw))
    partial, _, _ = node.test.sent[-1]
    assert partial[0] < 5.95 - 0.48                                     # never into unmapped cells
    finish_leg(node, pose=(*partial, yaw))
    assert c['phase'] == 'replanning'
    node.costmap_callback(doorway_msg(data=data))                       # the LiDAR saw past it
    path_result(node.passages.path_client, straight(partial, (7.5, 5.0)))
    assert c['phase'] == 'cross' and c['passage'].mode == 'in_place'
    release, _, _ = node.test.sent[-1]
    finish_leg(node, pose=(*release, yaw))
    path_result(node.passages.path_client, straight(release, (7.5, 5.0)))
    assert node.passages.crossing is None and node.test.sent[-1] == ((7.5, 5.0), None, '')
    assert node.passages.unfinished is None                            # clear of the doorway


def test_a_passage_left_unfinished_is_finished_first_whatever_the_next_goal(explorer):
    node = explorer()
    data = np.array(doorway_msg().data, dtype=np.int16).reshape(200, 200)
    beyond = data.copy()
    beyond[:, 119:] = np.where(beyond[:, 119:] >= 100, 100, -1)
    node.costmap_callback(doorway_msg(data=beyond))
    c = start_crossing(node)
    align, yaw, _ = node.test.sent[-1]
    finish_leg(node, pose=(*align, yaw))
    partial, _, _ = node.test.sent[-1]
    finish_leg(node, pose=(*partial, yaw))
    path_result(node.passages.path_client, straight(partial, (7.5, 5.0)))   # still unmapped
    assert node.passages.crossing is None and node.passages.unfinished is not None
    # Another goal, off to the side right past the doorway: still crossed straight first.
    node.costmap_callback(doorway_msg(data=data))
    node.current_goal = (130, 160)
    with node.mission_guard.lock:
        node.passages.navigate((6.5, 8.0), partial)
    path_result(node.passages.path_client, straight(partial, (6.5, 8.0)))
    c = node.passages.crossing
    assert c['phase'] == 'cross' and c['passage'].mode == 'in_place'
    assert node.test.sent[-1][1] == yaw                                 # no turn in the doorway


def test_facing_the_wrong_way_in_a_passage_it_backs_out_once_then_plans_again(explorer):
    node = explorer()
    node.costmap_callback(doorway_msg(data=corridor_data(x0=4.0)))
    node.test.state['pose'] = (5.0, 5.0, math.pi)
    with node.mission_guard.lock:
        node.passages.navigate((8.0, 5.0), (5.0, 5.0))
    path_result(node.passages.path_client, straight((5.0, 5.0), (8.0, 5.0)))
    c = node.passages.crossing
    assert c['phase'] == 'settle' and node.test.sent == []
    tick(node, 0.5)                                                     # stopped, sensors fresh
    goal, _ = node.passages.backup_client.calls[-1]
    assert c['phase'] == 'retreat' and goal.speed == pytest.approx(0.05)
    assert goal.target.x == pytest.approx(c['passage'].retreat[0] - 5.0, abs=0.01)
    finish_leg(node, pose=c['passage'].retreat)
    assert c['phase'] == 'replanning'


def test_a_refused_goal_is_not_planned_again_until_something_changes(explorer):
    node = explorer(gap=0.85)
    start_crossing(node)
    p = node.passages
    assert p.refused((7.5, 5.0)) and p.refused((7.6, 5.1))            # the same goal, drifted
    assert p.refused((7.5, 3.0)) is None                                # a different goal
    node.costmap_callback(doorway_msg(gap=0.85, blocked_at=(4.0, 7.0)))   # far: still refused
    assert p.refused((7.5, 5.0))
    node.costmap_callback(doorway_msg(gap=1.0))                         # the doorway changed...
    assert p.refused((7.5, 5.0))                                        # ...but only just now
    node.test.clock.t += 4.0
    node.costmap_callback(doorway_msg(gap=1.0))                         # and it lasted
    assert p.refused((7.5, 5.0)) is None and p.refusals == []
    start_crossing(node)
    assert node.passages.crossing['phase'] == 'align'


def test_a_refusal_is_reconsidered_once_the_robot_has_moved(explorer):
    node = explorer(gap=0.85)
    start_crossing(node)
    node.test.state['pose'] = (2.5, 5.1, 0.0)                           # settled noise
    assert node.passages.refused((7.5, 5.0))
    node.test.state['pose'] = (2.0, 3.0, 0.0)
    assert node.passages.refused((7.5, 5.0)) is None


def test_refusals_for_unmapped_cells_wait_for_the_map_not_for_lethal_noise(explorer):
    node = explorer()
    data = np.array(doorway_msg().data, dtype=np.int16).reshape(200, 200)
    data[:, 97:] = np.where(data[:, 97:] >= 100, 100, -1)                # unmapped right at it
    node.costmap_callback(doorway_msg(data=data))
    node.test.state['pose'] = (4.1, 5.0, 0.0)                           # at the alignment pose
    with node.mission_guard.lock:
        node.passages.navigate((7.5, 5.0), (4.1, 5.0))
    path_result(node.passages.path_client, straight((4.1, 5.0), (7.5, 5.0)))
    p = node.passages
    assert p.refusals[-1]['kind'] == 'unknown' and p.refused((7.5, 5.0))
    data[:, 97:110] = np.where(data[:, 97:110] < 0, 0, data[:, 97:110])  # the LiDAR mapped past it
    node.costmap_callback(doorway_msg(data=data))
    assert p.refused((7.5, 5.0)) is None


def test_exploration_finishes_instead_of_picking_a_refused_goal_forever(explorer, monkeypatch):
    from ridgeback_autonomy.frontier_explorer import frontier_explorer_node as fen
    node = explorer(gap=0.85)
    node.current_goal = None
    statuses = []
    node._publish_status = statuses.append
    node._publish_frontier_markers = lambda *a: None
    cluster = [(150 + i, 100) for i in range(-3, 4)]                    # beyond the doorway
    monkeypatch.setattr(fen, 'get_frontier_clusters', lambda m: [cluster])
    node._make_goal_for_cluster = lambda cl, robot: ((150, 100), 100.0)
    node.select_new_frontier_goal((50, 100))
    path_result(node.passages.path_client, straight((2.5, 5.0), (7.5, 5.0)))
    assert node.current_goal is None and len(node.passages.path_client.calls) == 1
    for _ in range(5):
        node.select_new_frontier_goal((50, 100))
    assert len(node.passages.path_client.calls) == 1                    # never planned again
    assert statuses[-1] == 'exploration_complete'


# 2026-11-21 RoboCup: the checked line, sent as a navigation goal, became Nav2's own replanned
# path, and SLAM put the walls 0.06 m beside the real jambs: the robot passed one at 0.013 m.

def jambs(gap=1.0, offset=0.0, step=0.01):
    """Map points of the LiDAR returns of the doorway wall (x = 5.0, faces at 4.95 and 5.05)
    with its jambs really ``offset`` m beside where the costmap has them."""
    lo, hi = 5.0 - gap / 2 + offset, 5.0 + gap / 2 + offset
    ys = np.arange(3.0, 7.0, step)
    wall = ys[(ys <= lo) | (ys >= hi)]
    xs = np.arange(4.95, 5.05 + 1e-9, step)
    px = np.concatenate([np.full(wall.size, 4.95), np.full(wall.size, 5.05), xs, xs])
    py = np.concatenate([wall, wall, np.full(xs.size, lo), np.full(xs.size, hi)])
    return px, py


def scans_of(node, points):
    """Both scans show ``points`` (map) from wherever the robot stands now."""
    def base():
        x, y, yaw = node.test.state['pose']
        c, s = math.cos(-yaw), math.sin(-yaw)
        dx, dy = points[0] - x, points[1] - y
        return c * dx - s * dy, s * dx + c * dy, 0.0
    node.passages.base_points = base
    node.passages.live_points = lambda robot: points


def crossing_started(node, points):
    scans_of(node, points)
    c = start_crossing(node)
    align, yaw, _ = node.test.sent[-1]
    finish_leg(node, pose=(*align, yaw))
    return c


def test_the_route_follows_the_real_jambs_not_the_map(explorer):
    node = explorer()
    c = crossing_started(node, jambs(offset=0.04))               # SLAM 0.04 m off
    assert c['phase'] == 'cross'
    goal, _ = node.passages.follow_client.calls[-1]
    in_door = [q.pose.position.y for q in goal.path.poses if abs(q.pose.position.x - 5.0) < 0.3]
    assert all(y == pytest.approx(5.04, abs=0.006) for y in in_door)


def test_too_little_room_between_the_real_jambs_is_not_entered(explorer):
    node = explorer()
    c = crossing_started(node, jambs(gap=0.88))                  # the map said 1.0 m
    assert node.passages.crossing is None and node.passages.follow_client.calls == []
    assert 'live LiDAR' in node.passages.reports[-1]['outcome']
    assert node.passages.refused((7.5, 5.0))


def watching(node, pose, twist=(0.15, 0.0, 0.0), points=None):
    node.test.state['pose'] = pose
    if points is not None:
        scans_of(node, points)
    node.passages.twist = (*twist, node.test.clock.t)
    node.test.clock.t += 0.2
    node.passages.watch()


@pytest.mark.parametrize('pose', [(5.0, 5.06, 0.0), (4.75, 5.0, 0.25)],
                         ids=['drifted 0.06 m sideways', 'turned 0.25 rad entering the doorway'])
def test_drift_or_a_turn_inside_the_doorway_stops_the_crossing(explorer, pose):
    node = explorer()
    cancels = []
    node.mission_guard.cancel = lambda: cancels.append(True)
    c = crossing_started(node, jambs())
    node.mission_guard.handle = object()                          # Nav2 accepted the route
    watching(node, (4.9, 5.0, 0.0))                               # centred: carries on
    watching(node, (5.0, 5.0, 0.25))                              # turned, but 0.07 m kept here
    assert c['phase'] == 'cross' and not cancels
    watching(node, pose)
    assert c['phase'] == 'stall_cancel' and cancels and node.test.speeds[-1] == 0.0


def test_an_obstacle_appearing_on_the_route_stops_the_crossing(explorer):
    node = explorer()
    node.mission_guard.cancel = lambda: None
    c = crossing_started(node, jambs())
    node.mission_guard.handle = object()
    px, py = jambs()
    watching(node, (4.6, 5.0, 0.0), points=(np.append(px, 5.6), np.append(py, 5.0)))   # someone ahead
    assert c['phase'] == 'stall_cancel' and 'lidar_obstacle_on_route' in c['notes'][-1]


def test_a_scan_going_stale_during_the_crossing_stops_it(explorer):
    node = explorer()
    node.mission_guard.cancel = lambda: None
    c = crossing_started(node, jambs())
    node.mission_guard.handle = object()
    node.passages.base_points = lambda: 'lidar_stale: sensors/lidar2d_1/scan'
    watching(node, (4.6, 5.0, 0.0))
    assert c['phase'] == 'stall_cancel' and 'lidar_stale' in c['notes'][-1]


def test_a_stopped_crossing_retreats_once_then_a_second_stop_blocks_it(explorer):
    node = explorer()
    node.mission_guard.cancel = lambda: None
    c = crossing_started(node, jambs())
    node.mission_guard.handle = object()
    watching(node, (4.9, 5.06, 0.0))
    node.mission_guard.handle = None
    finish_leg(node, GoalStatus.STATUS_CANCELED)                  # Nav2 released it
    node.test.state['pose'] = (4.9, 5.0, 0.0)
    tick(node, 0.5)
    assert c['phase'] == 'retreat'                                # checked, slow, straight back
    finish_leg(node, pose=c['passage'].align)
    finish_leg(node, pose=c['passage'].align)                     # realigned: one more try
    path_result(node.passages.path_client, straight(c['passage'].align[:2], (7.5, 5.0)))
    finish_leg(node, pose=c['passage'].align)
    assert c['phase'] == 'cross' and c['attempts'] == 1
    node.mission_guard.handle = object()
    watching(node, (4.9, 5.06, 0.0))
    assert node.passages.crossing is None and node.passages.blocked
    assert node.passages.reports[-1]['outcome'].startswith('passage blocked: second crossing attempt stopped')


def flicker(gap, seed):
    """The doorway with a few cells along its jambs flipped (live costmap obstacle noise)."""
    msg = doorway_msg(gap=gap)
    data = np.array(msg.data, dtype=np.int16).reshape(200, 200)
    rng = np.random.default_rng(seed)
    for r, c in zip(rng.integers(80, 120, 8), rng.integers(95, 105, 8)):
        data[r, c] = 0 if data[r, c] >= 100 else 100
    return doorway_msg(data=data)


def test_costmap_flicker_does_not_replan_a_refused_goal(explorer):
    node = explorer(gap=0.85)
    start_crossing(node)
    p = node.passages
    for seed in range(12):                                              # a minute of flicker
        node.costmap_callback(flicker(0.85, seed))
        assert p.refused((7.5, 5.0)), seed
        node.test.clock.t += 5.0
    assert len(p.path_client.calls) == 1


def test_a_goal_is_replanned_for_map_changes_at_most_three_times_until_the_robot_moves(explorer):
    node = explorer(gap=0.85)
    p = node.passages

    def lasting(gap):
        node.costmap_callback(doorway_msg(gap=gap))
        p.refused((7.5, 5.0))
        node.test.clock.t += 4.0
        node.costmap_callback(doorway_msg(gap=gap))
    for _ in range(3):
        node.costmap_callback(doorway_msg(gap=0.85))
        start_crossing(node)                                            # refused, remembered
        lasting(1.0)
        assert p.refused((7.5, 5.0)) is None                            # a lasting change: plan again
    node.costmap_callback(doorway_msg(gap=0.85))
    start_crossing(node)
    lasting(1.0)
    assert p.refused((7.5, 5.0))                                        # no fourth time
    node.test.state['pose'] = (2.0, 3.0, 0.0)
    assert p.refused((7.5, 5.0)) is None                               # moved: judged afresh


# The entry check starts from where the robot actually stands and faces.

def aligned_at(node, pose, points):
    scans_of(node, points)
    c = start_crossing(node)
    align, yaw, _ = node.test.sent[-1]
    finish_leg(node, pose=pose)                                    # where the alignment leg stopped
    return c


def test_a_robot_stopped_turned_into_a_jamb_is_not_sent_in(explorer):
    node = explorer()
    # 0.24 rad is still "aligned" (0.25), but stopped there the turned basket corner is within
    # 0.05 m of the jamb; checking from the route's heading instead would have sent it in.
    c = aligned_at(node, (4.75, 5.0, 0.24), jambs())
    assert node.passages.crossing is None and node.passages.follow_client.calls == []
    assert 'live LiDAR' in node.passages.reports[-1]['outcome']


def test_a_heading_error_where_the_robot_can_turn_is_turned_out_on_the_way_in(explorer):
    node = explorer()
    c = aligned_at(node, (4.16, 5.0, 0.2), jambs())
    assert c['phase'] == 'cross'
    goal, _ = node.passages.follow_client.calls[-1]
    yaws = [2 * math.atan2(q.pose.orientation.z, q.pose.orientation.w) for q in goal.path.poses]
    assert yaws[0] == pytest.approx(0.2, abs=1e-6) and abs(yaws[-1]) < 0.036   # turned before the door
    x_turned = next(q.pose.position.x for q, a in zip(goal.path.poses, yaws) if abs(a - yaws[-1]) < 1e-6)
    assert x_turned < 5.0 - 0.476


def test_no_fresh_localization_no_crossing(explorer):
    node = explorer()
    scans_of(node, jambs())
    state = node.test.state
    node.passages.robot_pose = lambda max_age_s=None: None if max_age_s is not None else state['pose']
    start_crossing(node)
    align, yaw, _ = node.test.sent[-1]
    finish_leg(node, pose=(*align, yaw))
    assert node.passages.crossing is None and node.passages.follow_client.calls == []
    assert 'fresh robot pose' in node.passages.reports[-1]['outcome']


def test_two_doorways_on_one_route_are_each_aligned_and_crossed(explorer):
    node = explorer()
    data = np.array(doorway_msg().data, dtype=np.int16).reshape(200, 200)
    xs = (np.arange(200) + 0.5) * RES
    data[np.ix_(np.abs(xs - 5.0) >= 0.5, np.abs(xs - 8.0) <= 0.05)] = 100      # a second wall at x 8
    node.costmap_callback(doorway_msg(data=data))
    scans_of(node, jambs())
    c = start_crossing(node, target=(9.5, 5.0))
    crossings = 0
    for _ in range(2):
        align, yaw, _ = node.test.sent[-1]
        finish_leg(node, pose=(*align, yaw))
        release, ryaw, kind = node.test.sent[-1]
        assert kind == 'follow_path'
        crossings += 1
        finish_leg(node, pose=(*release, ryaw))
        path_result(node.passages.path_client, straight(release, (9.5, 5.0)))
        if node.passages.crossing is None:
            break
        scans_of(node, (jambs()[0] + 3.0, jambs()[1]))                    # the second doorway's jambs
    assert crossings == 2 and node.test.sent[-1] == ((9.5, 5.0), None, '')


def test_odometry_going_stale_during_the_crossing_stops_it(explorer):
    node = explorer()
    node.mission_guard.cancel = lambda: None
    c = crossing_started(node, jambs())
    node.mission_guard.handle = object()
    node.test.state['pose'] = (4.6, 5.0, 0.0)
    node.passages.twist = (0.15, 0.0, 0.0, node.test.clock.t - 2.0)       # last odometry 2 s ago
    node.test.clock.t += 0.2
    node.passages.watch()
    assert c['phase'] == 'stall_cancel' and 'odometry stale' in c['notes'][-1]
