"""Where to draw the window's marker for the person the robot follows.

The marker shows the robot's own belief: the position and state that
``leader_identity`` publishes on ``leader_follow/leader``, never the
simulator's ground truth. ``crowd_isaac.LeaderMarker`` draws these lines in a
UI layer over the viewport window, which the robot's camera and lidars do not
render, so it cannot help the robot find the leader. No Isaac imports here.
"""
import math

from ridgeback_leader_follow.follow_metrics import odom_to_world

SEARCHING, LOCKED, UNCERTAIN, LOST = 0, 1, 2, 3
COLOURS = {LOCKED: (.1, .9, .25, 1.), UNCERTAIN: (1., .7, .05, 1.), LOST: (.95, .15, .1, 1.)}
STALE_S = 1.   # wall seconds without a state before the marker goes away


class LeaderView:
    """The latest leader state received from the follow stack."""

    def __init__(self):
        self.state, self.point, self.received = SEARCHING, None, None

    def receive(self, state, has_leader, point, now):
        """``point`` is (x, y) in the odometry frame; ``now`` is wall time."""
        self.state, self.received = state, now
        self.point = tuple(point) if has_leader else None

    def marker(self, now, odom_pose, world_pose):
        """(x, y, rgba) in the world to draw at, or None when there is no leader to show."""
        if self.received is None or now - self.received > STALE_S:
            return None
        if self.point is None or self.state not in COLOURS:
            return None
        x, y = odom_to_world(self.point, odom_pose, world_pose)
        return x, y, COLOURS[self.state]


def marker_lines(x, y, colour, radius=.45, ring_height=.03, head=(2.0, 2.3), segments=32, width=5.):
    """Line lists for ``draw_lines``: a ring on the floor and a chevron above the head."""
    ring = [(x + radius * math.cos(2 * math.pi * k / segments),
             y + radius * math.sin(2 * math.pi * k / segments), ring_height) for k in range(segments + 1)]
    starts, ends = ring[:-1], ring[1:]
    low, high = head
    for dx, dy in ((.18, 0.), (-.18, 0.), (0., .18), (0., -.18)):
        starts.append((x + dx, y + dy, high))
        ends.append((x, y, low))
    return starts, ends, [colour] * len(starts), [width] * len(starts)
