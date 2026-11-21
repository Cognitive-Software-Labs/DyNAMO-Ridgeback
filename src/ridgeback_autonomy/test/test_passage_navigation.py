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


def doorway_msg(gap=1.0, size=10.0, blocked_at=None):
    n = int(round(size / RES))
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
        p.path_client, p.param_client, p.backup_client = Calls(), Calls(), Calls()
        state = {'pose': (2.5, 5.0, 0.0)}
        p.robot_pose = lambda: state['pose']
        p.live_points = lambda robot: (np.zeros(0), np.zeros(0))
        p.motion.ready = lambda *a: True
        sent = []

        def send(target, start=None, *, yaw=None, behavior_tree=''):
            sent.append((tuple(target), yaw, behavior_tree))
            return True
        node.send_goal_to_nav2 = send
        node.current_goal = (150, 100)
        node.test = SimpleNamespace(state=state, sent=sent, clock=clock)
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
    assert release[0] > 5.0 + 0.48 and ryaw == yaw and rbt == pn.NO_RECOVERY_BT
    finish_leg(node, pose=(*release, ryaw))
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
    node.passages.live_points = lambda robot: (np.array([4.2]), np.array([5.0]))   # behind the robot
    c = crossing_at(node, 4.9)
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
    else:
        node.passages.live_points = lambda robot: problem
    crossing_at(node, 4.9)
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
