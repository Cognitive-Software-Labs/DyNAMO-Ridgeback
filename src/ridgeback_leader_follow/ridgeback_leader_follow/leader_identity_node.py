#!/usr/bin/env python3
"""Turn tracked people into a leader state with the lock-on state machine.

Subscribes to ``People`` and publishes one ``LeaderState`` per message. The
leader is acquired as the nearest person in front of the robot and confirmed by
appearance (lock_on.py). A person without an appearance embedding cannot be
confirmed, so until the tracker supplies embeddings the lock never reaches
LOCKED: the node fails closed rather than following an unverified track.
"""
import math
from collections import deque
from typing import Dict, Optional, Tuple

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from leader_follow_interfaces.msg import LeaderState, People
from ridgeback_leader_follow.acquisition import nearest_in_front
from ridgeback_leader_follow.lock_on import LeaderLock, cosine_similarity
from ridgeback_leader_follow.tracks import Track

STATE_CODES = {
    "SEARCHING": LeaderState.SEARCHING,
    "LOCKED": LeaderState.LOCKED,
    "UNCERTAIN": LeaderState.UNCERTAIN,
    "LOST": LeaderState.LOST,
}

Planar = Tuple[float, float, float]  # x, y, yaw of a frame change


def planar_transform(transform) -> Planar:
    """Reduce a geometry_msgs/Transform to its ground-plane translation and yaw."""
    q = transform.rotation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return transform.translation.x, transform.translation.y, yaw


def apply_planar(x: float, y: float, frame: Planar) -> Tuple[float, float]:
    tx, ty, yaw = frame
    c, s = math.cos(yaw), math.sin(yaw)
    return tx + c * x - s * y, ty + s * x + c * y


def path_distance(point: Tuple[float, float], start: Tuple[float, float], end: Tuple[float, float]) -> float:
    """Distance from point to the segment start-end."""
    dx, dy = end[0]-start[0], end[1]-start[1]
    length = dx*dx+dy*dy
    along = 0. if length == 0 else min(1., max(0., ((point[0]-start[0])*dx+(point[1]-start[1])*dy)/length))
    return math.hypot(point[0]-start[0]-along*dx, point[1]-start[1]-along*dy)


def person_tracks(msg: People):
    return [Track(int(p.id), float(p.confidence), np.asarray(p.appearance, dtype=np.float32)) for p in msg.people]


class LeaderIdentity:
    """ROS-free core: People + (people frame -> base frame) in, LeaderState out."""

    def __init__(self, lock: LeaderLock, max_range: float, half_angle: float,
                 acquire_distance_tolerance: float = 0., acquire_lateral_tolerance: float = 0.,
                 continuity_min_confidence: float = .5, duplicate_radius: float = 0.,
                 reidentify_frames: int = 0, reidentify_margin: float = .05,
                 reidentify_threshold: float = .75,
                 view_isolation: float = 1., low_confidence_hold: float = 0.,
                 shadow_radius: float = 0.) -> None:
        self.lock = lock
        # A track first seen while LOCKED within this distance of the leader,
        # and never farther from them since, is the leader's own body seen a
        # second time (at range the camera and lidar tracks drift apart, up to
        # 0.6 m in the simulated campaigns, where no bystander came closer
        # than 0.73 m). It is kept out of the bystander memory, so it may
        # recover the lock when the leader's main track ends; appearance must
        # still confirm it. Zero treats every such track as a bystander.
        self.shadow_radius = float(shadow_radius)
        self.shadow_ids = set()
        self.known_ids = set()
        # Once the leader has been gone longer than the motion-recovery window
        # (3 s), their predicted position says nothing. With a positive value,
        # one person may then recover the lock by appearance: they must match
        # the leader's gallery, clearly more than they match any bystander
        # seen while the lock held, and be the only such person for this many
        # consecutive messages. Zero keeps a long loss permanent.
        self.reidentify_frames = int(reidentify_frames)
        # How much more a re-identified person must resemble the leader than
        # the closest remembered bystander. The bystander memory holds many
        # people from many sides, so its best match is high for anyone; the
        # visible candidates are still separated by the lock's recovery_margin.
        self.reidentify_margin = float(reidentify_margin)
        # Re-identification has no motion cue, so it asks for a closer match
        # than the lock's match_threshold: in the Isaac office a bystander
        # reached 0.70 against the leader's gallery and took the lock at 0.65.
        self.reidentify_threshold = float(reidentify_threshold)
        # A new view of the leader is stored (LeaderLock.view_gallery_size)
        # only while no other person is within this distance of them.
        self.view_isolation = float(view_isolation)
        self.reidentify_track = None
        self.reidentify_count = 0
        # The detector's confidence in the leader dips for a few frames when
        # they are close or partly out of the image (0.23 against a 0.25 floor
        # at 1 m), which used to end the lock on an unbroken track. While
        # LOCKED, the same track may stay below the floor for this many seconds
        # after its last confident observation, provided its position still
        # fits its motion and nobody competes for it. Zero drops at once.
        self.low_confidence_hold = float(low_confidence_hold)
        self.last_confident_stamp = None
        # Why the continuity check last failed, for diagnosis.
        self.continuity_failure = ""
        # Last re-identification attempt, for diagnosis: per candidate
        # (track id, similarity to the leader, similarity to the closest bystander).
        self.reidentify_scores = []
        # Tracks whose observations lie within this distance of the selected
        # person are duplicates of that person (bodies cannot overlap), not
        # competing identities. Zero keeps every nearby track a competitor.
        self.duplicate_radius = float(duplicate_radius)
        # Track continuity ignores observations below this confidence, and
        # nearby people at or above it count as competing hypotheses.
        self.continuity_min_confidence = float(continuity_min_confidence)
        self.max_range = max_range
        self.half_angle = half_angle
        self.acquire_distance_tolerance=acquire_distance_tolerance
        self.acquire_lateral_tolerance=acquire_lateral_tolerance
        self.previous = {}
        self.previous_stamp = None
        self.previous_frame = None
        self.last_verified = None
        self.last_verified_stamp = None
        self.last_verified_frame = None
        self.nonleader_ids = set()
        self.nonleader_features = {}

    def update(self, msg: People, to_base: Optional[Planar]) -> LeaderState:
        if self.lock.state == "SEARCHING":
            self.nonleader_ids.clear()
            self.nonleader_features.clear()
            self.shadow_ids.clear()
            self.known_ids.clear()
        tracks = person_tracks(msg)
        positions: Dict[int, object] = {int(p.id): p.position for p in msg.people}

        def propose(candidates):
            if to_base is None:
                return None, "no_base_transform"
            placed = [(t, *apply_planar(positions[t.track_id].x, positions[t.track_id].y, to_base)) for t in candidates]
            return nearest_in_front(placed, self.max_range, self.half_angle,
                                    self.acquire_distance_tolerance,self.acquire_lateral_tolerance)

        current_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        dt = current_stamp-self.previous_stamp if self.previous_stamp is not None else None
        if dt is not None and dt < 0:
            self.lock.reset()
            self.previous = {}
            self.last_verified = None
            self.last_confident_stamp = None
            self.nonleader_ids.clear()
            self.nonleader_features.clear()
            self.shadow_ids.clear()
            self.known_ids.clear()
        observations = {int(p.id): p for p in msg.people}
        reidentified = []
        def reidentify(candidates):
            """The one person who looks like the leader and unlike every known bystander."""
            if reidentified:
                return reidentified[0]   # once per message: recovery asks twice
            bystanders = [feature for history in self.nonleader_features.values() for feature in history]
            passing = []
            self.reidentify_scores = []
            for candidate in candidates:
                positive = self.lock.similarity(candidate.feature)
                if positive is not None and np.asarray(candidate.feature).size:
                    self.reidentify_scores.append((candidate.track_id, positive, max(
                        (cosine_similarity(candidate.feature, feature) for feature in bystanders), default=-1.)))
                if (positive is None or positive < max(self.lock.match_threshold, self.reidentify_threshold)
                        or not math.isfinite(candidate.score) or candidate.score < self.continuity_min_confidence):
                    continue
                negative = max((cosine_similarity(candidate.feature, feature) for feature in bystanders), default=-1.)
                if positive-negative > max(1e-7, self.reidentify_margin):
                    passing.append(candidate)
            if len(passing) == 1 and passing[0].track_id == self.reidentify_track:
                self.reidentify_count += 1
            else:
                self.reidentify_track = passing[0].track_id if len(passing) == 1 else None
                self.reidentify_count = 1 if len(passing) == 1 else 0
            reidentified.append(passing if self.reidentify_count >= self.reidentify_frames and passing else [])
            return reidentified[0]
        def continuity(track):
            previous = self.previous.get(track.track_id)
            reference_stamp = self.previous_stamp
            reference_frame = self.previous_frame
            if self.lock.state != "LOCKED" or previous is None:
                previous = self.last_verified
                reference_stamp = self.last_verified_stamp
                reference_frame = self.last_verified_frame
            current = observations[track.track_id]
            elapsed = current_stamp-reference_stamp if reference_stamp is not None else None
            held = (self.lock.state == "LOCKED" and self.last_confident_stamp is not None
                    and 0 <= current_stamp-self.last_confident_stamp <= self.low_confidence_hold)
            if (previous is None or int(previous.id) != track.track_id or elapsed is None
                    or not 0 < elapsed <= .75 or reference_frame != msg.header.frame_id
                    or not math.isfinite(track.score)
                    or (track.score < self.continuity_min_confidence and not held)):
                self.continuity_failure = (f"reference={None if previous is None else int(previous.id)} "
                                           f"elapsed={elapsed} confidence={track.score:.2f}")
                return False
            predicted = (previous.position.x + previous.velocity.x*elapsed,
                         previous.position.y + previous.velocity.y*elapsed)
            error = math.hypot(current.position.x-predicted[0], current.position.y-predicted[1])
            if not math.isfinite(error) or error > .75:
                self.continuity_failure = (f"error={error:.2f} elapsed={elapsed:.2f} "
                                           f"speed={math.hypot(previous.velocity.x, previous.velocity.y):.2f}")
                return False
            for other_id, other in observations.items():
                if other_id == track.track_id or other.confidence < self.continuity_min_confidence:
                    continue
                if math.hypot(other.position.x-current.position.x, other.position.y-current.position.y) < self.duplicate_radius:
                    continue
                competing = math.hypot(other.position.x-predicted[0],other.position.y-predicted[1])
                if math.isfinite(competing) and competing <= error+.1:
                    self.continuity_failure = (
                        f"competitor={other_id} at {competing:.2f} error={error:.2f} confidence={other.confidence:.2f} "
                        f"apart={math.hypot(other.position.x-current.position.x, other.position.y-current.position.y):.2f}")
                    return False
            return True
        def motion_candidates(candidates):
            if (self.last_verified is None or self.last_verified_stamp is None
                    or self.last_verified_frame != msg.header.frame_id):
                return []
            elapsed = current_stamp-self.last_verified_stamp
            if elapsed > 3. and self.reidentify_frames > 0 and self.lock.state != "LOCKED":
                return reidentify(candidates)
            if not 0 < elapsed <= 3.:
                return []
            # The leader may have slowed or stopped while unseen, but not sped
            # up: a candidate is measured to the path between where they were
            # last verified and where their last velocity would carry them.
            start = (self.last_verified.position.x, self.last_verified.position.y)
            predicted = (start[0]+self.last_verified.velocity.x*elapsed,
                         start[1]+self.last_verified.velocity.y*elapsed)
            gated = []
            for candidate in candidates:
                if candidate.track_id in self.nonleader_ids:
                    positive=self.lock.similarity(candidate.feature)
                    negatives=self.nonleader_features.get(candidate.track_id,[])
                    previous_similarity=max((cosine_similarity(candidate.feature,feature) for feature in negatives),default=1.)
                    separation=(positive-previous_similarity) if positive is not None else -1.
                    if (positive is None or positive < self.lock.match_threshold
                            or separation <= max(1e-7,self.lock.recovery_margin)):
                        continue
                point = observations[candidate.track_id].position
                distance = path_distance((point.x, point.y), start, predicted)
                if math.isfinite(distance) and distance <= .75:
                    gated.append((distance,candidate))
            if not gated:
                return []
            gated.sort(key=lambda pair:pair[0])
            best = observations[gated[0][1].track_id].position
            def duplicate(candidate):
                point = observations[candidate.track_id].position
                return (candidate is not gated[0][1]
                        and math.hypot(point.x-best.x, point.y-best.y) < self.duplicate_radius)
            return [candidate for distance,candidate in gated
                    if distance <= gated[0][0]+.1 and not duplicate(candidate)]
        def confirm(candidates):
            plausible=motion_candidates(candidates)
            if len(plausible) != 1:
                return None, "ambiguous_or_missing_motion_recovery"
            return plausible[0], "motion_consistent_candidate"
        def view_allowed(track):
            point = observations[track.track_id].position
            return all(other_id == track.track_id
                       or math.hypot(other.position.x-point.x, other.position.y-point.y) < self.duplicate_radius
                       or math.hypot(other.position.x-point.x, other.position.y-point.y) > self.view_isolation
                       for other_id, other in observations.items())
        update = self.lock.update(tracks, acquire=propose, confirm=confirm, continuity=continuity,
                                  recovery_filter=motion_candidates, view_allowed=view_allowed)
        if update.valid(self.lock.state):
            leader_point = observations[update.selected.track_id].position
            def same_body(track_id):
                # A second track within duplicate_radius is the leader seen
                # twice, not a bystander: keep it out of the non-leader memory,
                # or the leader's own appearance blocks recovery on it later.
                point = observations[track_id].position
                return math.hypot(point.x-leader_point.x, point.y-leader_point.y) < self.duplicate_radius
            for track_id, observation in observations.items():
                if track_id == update.selected.track_id:
                    continue
                apart = math.hypot(observation.position.x-leader_point.x, observation.position.y-leader_point.y)
                if self.shadow_radius <= 0 or apart > self.shadow_radius:
                    self.shadow_ids.discard(track_id)
                elif track_id not in self.known_ids:
                    self.shadow_ids.add(track_id)
            self.known_ids.update(observations)
            others = {track_id for track_id in observations
                      if track_id != update.selected.track_id and not same_body(track_id)
                      and track_id not in self.shadow_ids}
            for track_id in observations:
                if track_id not in others:
                    self.nonleader_ids.discard(track_id)
                    self.nonleader_features.pop(track_id,None)
            self.nonleader_ids.update(others)
            for track in tracks:
                if track.track_id in others and np.asarray(track.feature).size:
                    history=self.nonleader_features.setdefault(track.track_id,[])
                    history.append(np.asarray(track.feature,dtype=np.float32).copy())
                    self.nonleader_features[track.track_id]=history[-8:]
            if update.selected.score >= self.continuity_min_confidence:
                self.last_confident_stamp = current_stamp
            self.last_verified = observations[update.selected.track_id]
            self.last_verified_stamp = current_stamp
            self.last_verified_frame = msg.header.frame_id
        self.previous = observations
        self.previous_stamp = current_stamp
        self.previous_frame = msg.header.frame_id
        out = LeaderState()
        out.header = msg.header
        out.state = STATE_CODES[self.lock.state]
        out.reason = self.lock.reason
        if update.selected is not None:
            out.has_leader = True
            out.track_id = update.selected.track_id
            out.position = positions[update.selected.track_id]
        return out


class LeaderIdentityNode(Node):
    def __init__(self, **kwargs):
        super().__init__("leader_identity", **kwargs)
        defaults = dict(people_topic="leader_follow/people", leader_topic="leader_follow/leader",
                        base_frame="base_link", acquire_range=2.0, acquire_half_angle_deg=30.0,
                        acquire_interval=8, acquire_frames=3, lost_frames=8, match_threshold=0.72, recovery_margin=0.05, tf_wait_timeout=0.25,
                        acquire_distance_tolerance=0.0, acquire_lateral_tolerance=0.0,
                        continuity_min_confidence=0.5, duplicate_radius=0.0,
                        hold_on_appearance_mismatch=False, reidentify_frames=0,
                        reidentify_margin=0.05, reidentify_threshold=0.75,
                        view_gallery_size=0, view_isolation=1.0, low_confidence_hold=0.0,
                        shadow_radius=0.0)
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        p = lambda name: self.get_parameter(name).value
        self.base_frame = p("base_frame")
        lock = LeaderLock(acquire_interval=p("acquire_interval"), acquire_frames=p("acquire_frames"),
                          lost_frames=p("lost_frames"), match_threshold=p("match_threshold"),
                          recovery_margin=p("recovery_margin"),
                          continuity_overrides_appearance=p("hold_on_appearance_mismatch"),
                          view_gallery_size=p("view_gallery_size"))
        self.identity = LeaderIdentity(lock, p("acquire_range"), math.radians(p("acquire_half_angle_deg")),
                                       p("acquire_distance_tolerance"),p("acquire_lateral_tolerance"),
                                       p("continuity_min_confidence"), p("duplicate_radius"),
                                       p("reidentify_frames"), p("reidentify_margin"),
                                       p("reidentify_threshold"), p("view_isolation"),
                                       p("low_confidence_hold"), p("shadow_radius"))
        self.tf_wait_timeout = float(p("tf_wait_timeout"))
        self.pending = deque(maxlen=100)
        self.last_received_stamp = -math.inf
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(LeaderState, p("leader_topic"), 10)
        self.create_subscription(People, p("people_topic"), self.on_people, 10)
        self.create_timer(.02, self.process_pending)

    def to_base(self, msg: People) -> Optional[Planar]:
        try:
            transform = self.tf_buffer.lookup_transform(
                self.base_frame, msg.header.frame_id, Time.from_msg(msg.header.stamp), Duration(seconds=0.0))
        except TransformException as error:
            self.get_logger().warn(f"no {msg.header.frame_id} -> {self.base_frame} transform: {error}",
                                   throttle_duration_sec=5.0)
            return None
        return planar_transform(transform.transform)

    def on_people(self, msg: People) -> None:
        at=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if at < self.last_received_stamp:
            self.pending.clear()
        self.last_received_stamp=at
        self.pending.append(msg)

    def process_pending(self) -> None:
        now=self.get_clock().now().nanoseconds*1e-9
        while self.pending:
            msg=self.pending[0]
            transform=self.to_base(msg)
            at=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            if transform is None and now-at <= self.tf_wait_timeout:
                return  # Let queued TF callbacks run; never block inside this callback.
            self.pending.popleft()
            if transform is None:
                empty=People();empty.header=msg.header
                result=self.identity.update(empty,None)
                result.reason="no_base_transform"
            else:
                result=self.identity.update(msg,transform)
                if getattr(result,'reason','')=='track_discontinuity':
                    self.get_logger().info(f'track discontinuity: {self.identity.continuity_failure}')
                if getattr(result,'state',None)==LeaderState.LOST and self.identity.reidentify_scores:
                    self.get_logger().info('re-identification (track, leader, bystander): '+', '.join(
                        f'({t}, {a:.2f}, {b:.2f})' for t,a,b in self.identity.reidentify_scores),
                        throttle_duration_sec=1.)
            self.publisher.publish(result)


def main():
    rclpy.init()
    node = LeaderIdentityNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
