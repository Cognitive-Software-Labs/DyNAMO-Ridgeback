"""The mission manager's host for the shared narrow-passage crossing (frontier_explorer/
passage_navigation.py): the same protocol the explorer uses, for the mission's own goals.

Every leg (alignment, the controller-followed crossing, a checked retreat) goes through the
mission's single Nav2 goal slot, so its ownership, cancellation deadline and timeout apply to
each leg exactly as to any of its goals, and a leg's outcome returns to the navigator instead of
the mission's state machine. The map is the mission's planning grid (the SLAM map with what the
camera saw near G1 and, in the simulated RoboCup arena, the overhead obstacles), the same one its
own route checks use. The passage geometry (up to about 0.3 s per check) runs on one worker
thread: the mission's executor is single-threaded and its odometry must keep flowing
(2026-11-20: blocking route checks starved it).
"""
from concurrent.futures import ThreadPoolExecutor

from ridgeback_autonomy.frontier_explorer.camera_coverage import MapView


class MissionPassageHost:
    def __init__(self, mission, *, inline=False):
        self.m = mission
        self.tolerance = None          # the goal checker the mission set for its goal
        self.inline = inline           # tests: geometry on the calling thread
        self._pool = None

    @property
    def lock(self):
        return self.m._lock

    def frame(self):
        return self.m.map_frame

    def base_frame(self):
        return self.m.base_frame

    def paused(self):
        return False

    def _owned(self):
        nav = self.m._protected_nav
        return nav is not None and self.m.state == nav['state']

    def can_send(self):
        return self._owned() and self.m._nav_goal_generation is None

    def driving(self):
        return self.m._nav_goal_generation is not None

    def grid(self):
        if self.m.latest_map is None:
            return None
        grid = self.m._planning_grid(self.m.latest_map)
        if abs(grid.origin_yaw) > 1e-9:
            return None                # a rotated SLAM map: no passage geometry on it
        return MapView(grid.data, grid.resolution, grid.origin_x, grid.origin_y)

    def send_leg(self, pose, behavior_tree):
        return self._owned() and self.m._send_passage_leg(pose, behavior_tree)

    def send_action(self, client, goal):
        return self._owned() and self.m._send_passage_action(client, goal)

    def cancel(self):
        self.m._cancel_navigation_goal(by_passage=True)

    def compute(self, work, then):
        if self.inline:
            then(work())
            return
        if self._pool is None:
            self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='passage_check')

        def done(future):
            try:
                result = future.result()
            except Exception as exc:          # never leave the crossing hanging
                with self.lock:
                    self.m.passages._fail(f'passage check failed: {exc}', blocked=False)
                return
            then(result)
        self._pool.submit(work).add_done_callback(done)

    def final(self, crossing, start_xy):
        self.m._passage_final()

    def abandoned(self):
        pass

    def failed(self, crossing, why, blocked):
        self.m._passage_failed(why)
