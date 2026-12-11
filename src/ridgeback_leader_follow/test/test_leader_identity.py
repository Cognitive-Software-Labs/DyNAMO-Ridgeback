import math

from geometry_msgs.msg import Transform
from leader_follow_interfaces.msg import LeaderState, People, Person
from ridgeback_leader_follow.acquisition import nearest_in_front
from ridgeback_leader_follow.leader_identity_node import LeaderIdentity, apply_planar, planar_transform
from ridgeback_leader_follow.lock_on import LeaderLock
from ridgeback_leader_follow.tracks import Track

IDENTITY = (0.0, 0.0, 0.0)


def people(*entries):
    msg = People()
    msg.header.frame_id = 'odom'
    for track_id, x, y, appearance in entries:
        person = Person(id=track_id, confidence=0.9, appearance=appearance)
        person.position.x, person.position.y = x, y
        msg.people.append(person)
    return msg


def test_nearest_in_front_ignores_people_behind_and_to_the_side():
    near, far, behind, side = (Track(i, 1.0, None) for i in range(4))
    chosen, reason = nearest_in_front([(far, 1.8, 0.0), (behind, -0.5, 0.0), (side, 0.3, 1.0), (near, 1.0, 0.2)])
    assert (chosen, reason) == (near, 'nearest_in_front')
    assert nearest_in_front([(behind, -0.5, 0.0)]) == (None, 'nobody_in_front')


def test_planar_transform_round_trip():
    transform = Transform()
    transform.translation.x, transform.translation.y = 1.0, 2.0
    transform.rotation.z, transform.rotation.w = math.sin(math.pi / 4), math.cos(math.pi / 4)  # yaw 90°
    frame = planar_transform(transform)
    x, y = apply_planar(1.0, 0.0, frame)
    assert math.isclose(x, 1.0, abs_tol=1e-9) and math.isclose(y, 3.0, abs_tol=1e-9)


def test_leader_in_front_is_locked_and_published():
    identity = LeaderIdentity(LeaderLock(acquire_frames=3), 2.0, math.radians(30.0))
    scene = people((4, 1.2, 0.1, [1.0, 0.0]), (5, 0.8, 1.5, [0.0, 1.0]))
    for _ in range(3):
        out = identity.update(scene, IDENTITY)
    assert (out.state, out.reason, out.has_leader, out.track_id) == (LeaderState.LOCKED, 'identity_verified', True, 4)
    assert out.header.frame_id == 'odom' and math.isclose(out.position.x, 1.2, abs_tol=1e-6)


def test_without_a_base_transform_nobody_is_acquired():
    identity = LeaderIdentity(LeaderLock(), 2.0, math.radians(30.0))
    out = identity.update(people((4, 1.2, 0.1, [1.0, 0.0])), None)
    assert (out.state, out.reason, out.has_leader) == (LeaderState.SEARCHING, 'no_base_transform', False)


def test_lidar_continuity_and_motion_gated_recovery():
    identity = LeaderIdentity(LeaderLock(acquire_frames=3), 2., math.radians(30))
    def update(at, *entries):
        scene = people(*entries)
        scene.header.stamp.sec = int(at)
        scene.header.stamp.nanosec = round((at-int(at))*1e9)
        return identity.update(scene, IDENTITY)
    for at in (0., .05, .1):
        out = update(at, (1, 1.2, 0., [1.,0.]))
    assert out.state == LeaderState.LOCKED
    out = update(.15, (1, 1.2, 0., []))
    assert out.state == LeaderState.LOCKED
    assert out.reason == 'identity_held_by_track_continuity'
    update(.2)
    for at in (.25,.3,.35):
        out = update(at, (7, 1.2, 0., [1.,0.]), (8, 5., 0., [0.,1.]))
    assert out.state == LeaderState.LOCKED and out.track_id == 7
    out = update(.4, (7, 5., 0., [1.,0.]))
    assert out.state == LeaderState.UNCERTAIN
    for at in (.45,.5,.55):
        out = update(at, (7, 5., 0., [1.,0.]))
    assert out.state != LeaderState.LOCKED


def test_crossing_with_two_equally_plausible_motion_tracks_becomes_uncertain():
    identity = LeaderIdentity(LeaderLock(acquire_frames=3), 2., math.radians(30))
    for index in range(3):
        msg = people((1, 1.2, 0., [1.,0.]))
        msg.header.stamp.nanosec = index*50000000
        identity.update(msg, IDENTITY)
    msg = people((1, 1.2, .02, []), (2, 1.2, -.02, [1.,0.]))
    msg.header.stamp.nanosec = 150000000
    out = identity.update(msg, IDENTITY)
    assert out.state == LeaderState.UNCERTAIN
    assert out.reason == 'track_discontinuity'


def test_brief_lidar_gap_can_recover_only_original_track_without_appearance():
    identity = LeaderIdentity(LeaderLock(acquire_frames=3), 2., math.radians(30))
    def update(at, *entries):
        msg=people(*entries);msg.header.stamp.nanosec=round(at*1e9)
        return identity.update(msg, IDENTITY)
    for at in (0.,.05,.1):update(at,(1,1.2,0.,[1.,0.]))
    update(.15)
    for at in (.2,.25,.3):out=update(at,(1,1.2,0.,[]))
    assert out.state==LeaderState.LOCKED
    update(.35,(1,1.2,0.,[0.,1.]))
    for at in (.4,.45,.5):out=update(at,(1,1.2,0.,[]))
    assert out.state!=LeaderState.LOCKED


def test_motion_separates_identical_appearances_during_recovery():
    identity=LeaderIdentity(LeaderLock(acquire_frames=3),2.,math.radians(30))
    def update(at,*entries):
        msg=people(*entries);msg.header.stamp.nanosec=round(at*1e9)
        return identity.update(msg,IDENTITY)
    for at in (0.,.05,.1):update(at,(1,1.2,0.,[1.,0.]))
    update(.15)
    for at in (.2,.25,.3):
        out=update(at,(7,1.2,0.,[1.,0.]),(8,1.2,.8,[1.,0.]))
    assert out.state==LeaderState.LOCKED and out.track_id==7


def test_known_bystander_track_is_not_promoted_after_leader_loss():
    identity=LeaderIdentity(LeaderLock(acquire_frames=3),3.,math.radians(30))
    def update(at,*entries):
        msg=people(*entries);msg.header.stamp.nanosec=round(at*1e9)
        return identity.update(msg,IDENTITY)
    for at in (0.,.05,.1):update(at,(1,1.2,0.,[1.,0.]),(2,2.,0.,[1.,0.]))
    update(.15)
    for at in (.2,.25,.3):out=update(at,(2,1.2,0.,[1.,0.]))
    assert out.state!=LeaderState.LOCKED
    for at in (.35,.4,.45):out=update(at,(7,1.2,0.,[1.,0.]),(2,2.,0.,[1.,0.]))
    assert out.state==LeaderState.LOCKED and out.track_id==7


def test_distinct_appearance_can_verify_leader_after_tracker_id_swap():
    identity=LeaderIdentity(LeaderLock(acquire_frames=3),3.,math.radians(30))
    def update(at,*entries):
        msg=people(*entries);msg.header.stamp.nanosec=round(at*1e9)
        return identity.update(msg,IDENTITY)
    for at in (0.,.05,.1):update(at,(1,1.2,0.,[1.,0.]),(2,2.,0.,[0.,1.]))
    update(.15)
    for at in (.2,.25,.3):out=update(at,(2,1.2,0.,[1.,0.]))
    assert out.state==LeaderState.LOCKED and out.track_id==2
    assert 2 not in identity.nonleader_ids


def test_ros_boundary_waits_for_exact_tf_without_blocking_or_processing_early():
    from collections import deque
    from types import SimpleNamespace
    from rclpy.time import Time
    from ridgeback_leader_follow.leader_identity_node import LeaderIdentityNode
    msg=people((1,1.2,0.,[1.,0.]));msg.header.stamp.nanosec=100000000
    published=[];calls=[];ready=[False]
    node=SimpleNamespace(pending=deque(),last_received_stamp=-float('inf'),tf_wait_timeout=.25,
        get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=.2)),
        to_base=lambda m:IDENTITY if ready[0] else None,
        identity=SimpleNamespace(update=lambda m,t:calls.append((m,t)) or SimpleNamespace(reason='ok')),
        publisher=SimpleNamespace(publish=published.append))
    LeaderIdentityNode.on_people(node,msg)
    LeaderIdentityNode.process_pending(node)
    assert not published and len(node.pending)==1
    ready[0]=True
    LeaderIdentityNode.process_pending(node)
    assert len(published)==1 and calls[0]==(msg,IDENTITY) and not node.pending


def test_ros_boundary_expires_missing_tf_with_empty_observation():
    from collections import deque
    from types import SimpleNamespace
    from rclpy.time import Time
    from ridgeback_leader_follow.leader_identity_node import LeaderIdentityNode
    msg=people((1,1.2,0.,[1.,0.]));published=[];observed=[]
    node=SimpleNamespace(pending=deque([msg]),tf_wait_timeout=.25,
        get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=1)),to_base=lambda m:None,
        identity=SimpleNamespace(update=lambda m,t:observed.append(m) or SimpleNamespace(reason='old')),
        publisher=SimpleNamespace(publish=published.append))
    LeaderIdentityNode.process_pending(node)
    assert not observed[0].people and published[0].reason=='no_base_transform'


def test_f3_acquisition_tie_is_deterministic_and_prefers_centre_before_side():
    a,b,c=(Track(i,1.,None) for i in (1,2,3))
    left=(b,1.5,.65);right=(a,1.6,-.65)
    for candidates in ([left,right],[right,left]):
        selected,_=nearest_in_front(candidates,distance_tolerance=.25,lateral_tolerance=.1)
        assert selected.track_id==1
    selected,_=nearest_in_front([(a,1.5,-.8),(c,1.5,0.)],distance_tolerance=.25,lateral_tolerance=.1)
    assert selected.track_id==3
    assert nearest_in_front([left,right])[0].track_id==2


def test_weak_detection_keeps_lock_only_with_a_lower_continuity_floor():
    def run(floor):
        identity=LeaderIdentity(LeaderLock(acquire_frames=3),2.,math.radians(30),continuity_min_confidence=floor)
        def update(at,*entries,confidence=.9):
            msg=people(*entries);msg.header.stamp.nanosec=round(at*1e9)
            for person in msg.people:person.confidence=confidence
            return identity.update(msg,IDENTITY)
        for at in (0.,.05,.1):update(at,(1,1.2,0.,[1.,0.]))
        return update(.15,(1,1.2,0.,[1.,0.]),confidence=.3)
    assert run(.5).reason=='track_discontinuity'
    out=run(.25)
    assert out.state==LeaderState.LOCKED and out.reason=='identity_verified'


def test_low_confidence_neighbour_counts_as_competitor_with_lower_floor():
    identity=LeaderIdentity(LeaderLock(acquire_frames=3),2.,math.radians(30),continuity_min_confidence=.25)
    for index in range(3):
        msg=people((1,1.2,0.,[1.,0.]));msg.header.stamp.nanosec=index*50000000
        identity.update(msg,IDENTITY)
    msg=people((1,1.2,.02,[]),(2,1.2,-.02,[1.,0.]))
    msg.people[1].confidence=.3
    msg.header.stamp.nanosec=150000000
    out=identity.update(msg,IDENTITY)
    assert out.state==LeaderState.UNCERTAIN and out.reason=='track_discontinuity'


def stamped(at, *entries, velocity=(0., 0.)):
    msg = people(*entries)
    msg.header.stamp.sec, msg.header.stamp.nanosec = int(at), round((at - int(at)) * 1e9)
    for person in msg.people:
        person.velocity.x, person.velocity.y = velocity
    return msg


def test_duplicate_track_of_the_leader_can_take_over_when_the_original_ends():
    # The office-crowd loss: the tracker carried the leader twice, 0.15 m apart.
    identity = LeaderIdentity(LeaderLock(acquire_frames=3), 3., math.radians(30), duplicate_radius=.3)
    for k in range(6):
        out = identity.update(stamped(k * .05, (1, 1.2, 0., [1., 0.]), (5, 1.3, .1, [1., 0.])), IDENTITY)
    assert out.state == LeaderState.LOCKED and out.track_id == 1
    assert 5 not in identity.nonleader_ids
    for k in range(6, 12):
        out = identity.update(stamped(k * .05, (5, 1.3, .1, [1., 0.])), IDENTITY)
    assert out.state == LeaderState.LOCKED and out.track_id == 5


def test_someone_off_the_leaders_path_is_not_recovered():
    identity = LeaderIdentity(LeaderLock(acquire_frames=3), 3., math.radians(30))
    for k in range(4):
        identity.update(stamped(k * .05, (1, 1.2 + k * .05, 0., [1., 0.])), IDENTITY)
    for k in range(4, 30):
        identity.update(stamped(k * .05), IDENTITY)
    for k in range(30, 34):
        out = identity.update(stamped(k * .05, (9, 1.4, 1.2, [1., 0.])), IDENTITY)
    assert out.state != LeaderState.LOCKED


def _lose_leader(reidentify_frames):
    """Lock on leader 1 beside bystander 2, then lose both for longer than the motion window."""
    identity=LeaderIdentity(LeaderLock(acquire_frames=3,match_threshold=.65,recovery_margin=.15),3.,math.radians(30),
                            reidentify_frames=reidentify_frames)
    def update(at,*entries):
        msg=people(*entries);msg.header.stamp.sec=int(at);msg.header.stamp.nanosec=round((at-int(at))*1e9)
        return identity.update(msg,IDENTITY)
    for at in (0.,.05,.1,.15):update(at,(1,1.2,0.,[1.,0.]),(2,2.,1.,[0.,1.]))
    for k in range(12):out=update(.2+.05*k)
    assert out.state==LeaderState.LOST
    return update


def test_leader_lost_for_long_is_reidentified_by_appearance_under_a_new_track():
    update=_lose_leader(4)
    # Far from the predicted position and under a new track id: only appearance can tell.
    states=[update(6.+.05*k,(9,2.5,-1.5,[1.,0.])).state for k in range(7)]
    assert states[4]!=LeaderState.LOCKED            # needs reidentify_frames, then acquire_frames
    assert states[-1]==LeaderState.LOCKED
    assert update(6.4,(9,2.5,-1.5,[1.,0.])).track_id==9


def test_reidentification_rejects_bystanders_ties_and_is_off_by_default():
    update=_lose_leader(4)
    for k in range(10):out=update(6.+.05*k,(9,2.5,-1.5,[0.,1.]))      # looks like the known bystander
    assert out.state!=LeaderState.LOCKED
    for k in range(10):out=update(7.+.05*k,(9,2.5,-1.5,[1.,.95]))     # too close to the bystander's look
    assert out.state!=LeaderState.LOCKED
    for k in range(10):out=update(8.+.05*k,(9,2.5,-1.5,[1.,0.]),(10,2.,1.,[1.,0.]))   # two look like the leader
    assert out.state!=LeaderState.LOCKED
    update=_lose_leader(0)
    for k in range(10):out=update(6.+.05*k,(9,2.5,-1.5,[1.,0.]))
    assert out.state!=LeaderState.LOCKED


def test_views_learned_under_track_continuity_let_a_turned_leader_be_found_again():
    def run(view_gallery_size):
        identity=LeaderIdentity(LeaderLock(acquire_frames=3,match_threshold=.65,recovery_margin=.15,
                                           continuity_overrides_appearance=True,view_gallery_size=view_gallery_size),
                                3.,math.radians(30),reidentify_frames=3)
        def update(at,*entries):
            msg=people(*entries);msg.header.stamp.sec=int(at);msg.header.stamp.nanosec=round((at-int(at))*1e9)
            return identity.update(msg,IDENTITY)
        back,side=[1.,0.,0.],[0.,1.,0.]
        for k in range(4):update(.05*k,(1,1.2,0.,back))
        for k in range(4,14):out=update(.05*k,(1,1.2,0.,side))        # turns; the track vouches for the new view
        assert out.state==LeaderState.LOCKED
        for k in range(12):update(.7+.05*k)                              # gone for good
        for k in range(8):out=update(6.+.05*k,(9,2.5,-1.,side))        # comes back side-on under a new id
        return identity,out
    identity,out=run(8)
    assert len(identity.lock.views)==1 and out.state==LeaderState.LOCKED and out.track_id==9
    identity,out=run(0)
    assert not identity.lock.views and out.state!=LeaderState.LOCKED


def test_no_view_is_learned_while_someone_stands_beside_the_leader():
    identity=LeaderIdentity(LeaderLock(acquire_frames=3,match_threshold=.65,continuity_overrides_appearance=True,
                                       view_gallery_size=8),3.,math.radians(30))
    def update(at,*entries):
        msg=people(*entries);msg.header.stamp.nanosec=round(at*1e9)
        return identity.update(msg,IDENTITY)
    for k in range(4):update(.05*k,(1,1.2,0.,[1.,0.,0.]),(2,1.5,.6,[0.,0.,1.]))
    for k in range(4,14):update(.05*k,(1,1.2,0.,[0.,1.,0.]),(2,1.5,.6,[0.,0.,1.]))
    assert not identity.lock.views


def test_reidentification_needs_a_closer_match_than_the_lock_threshold():
    update=_lose_leader(4)
    # 0.70 to the leader ([1, 0]) and nothing like the bystander ([0, 1]):
    # above the lock's 0.65, below re-identification's 0.75.
    for k in range(10):out=update(6.+.05*k,(9,2.5,-1.5,[.7,-.714]))
    assert out.state!=LeaderState.LOCKED
    for k in range(10):out=update(7.+.05*k,(9,2.5,-1.5,[.8,-.6]))
    assert out.state==LeaderState.LOCKED


def _confidence_dip(hold, dip_frames, moved=0.):
    identity=LeaderIdentity(LeaderLock(acquire_frames=3),3.,math.radians(30),continuity_min_confidence=.25,
                            low_confidence_hold=hold)
    def update(at,confidence,x=1.2):
        msg=people((1,x,0.,[1.,0.]));msg.people[0].confidence=confidence
        msg.header.stamp.nanosec=round(at*1e9)
        return identity.update(msg,IDENTITY)
    for k in range(4):update(.05*k,.9)
    reasons=[]
    for k in range(4,4+dip_frames):
        out=update(.05*k,.23,1.2+moved);reasons.append(out.reason)
    return out,reasons


def test_a_brief_confidence_dip_on_the_same_track_keeps_the_lock():
    assert _confidence_dip(.5,4)[0].state==LeaderState.LOCKED
    assert _confidence_dip(0.,1)[0].reason=='track_discontinuity'      # previous behaviour without the hold
    reasons=_confidence_dip(.5,14)[1]                          # a dip longer than the hold still drops
    assert 'track_discontinuity' not in reasons[:10] and 'track_discontinuity' in reasons[10:]
    assert _confidence_dip(.5,1,moved=1.)[0].state!=LeaderState.LOCKED  # and a jump is never excused


def test_a_leader_who_stops_while_unseen_is_recovered_where_they_stopped():
    # Gazebo crowd: the leader, walking at 1 m/s, stopped where their track ended.
    identity = LeaderIdentity(LeaderLock(acquire_frames=3), 3., math.radians(30))
    for k in range(11):
        out = identity.update(stamped(k * .05, (1, 1. + k * .05, 0., [1., 0.]), velocity=(1., 0.)), IDENTITY)
    assert out.state == LeaderState.LOCKED
    for k in range(11, 31):
        identity.update(stamped(k * .05), IDENTITY)
    # 1 s later, standing where last seen: 1 m behind the walking prediction.
    for k in range(31, 35):
        out = identity.update(stamped(k * .05, (9, 1.5, 0., [1., 0.])), IDENTITY)
    assert out.state == LeaderState.LOCKED and out.track_id == 9


def _shadow(shadow_radius, wander=False):
    """Leader 1 with a second track born 0.48 m beside them; then track 1 ends."""
    identity = LeaderIdentity(LeaderLock(acquire_frames=3), 3., math.radians(30), duplicate_radius=.3,
                              shadow_radius=shadow_radius)
    for k in range(4):
        identity.update(stamped(k * .05, (1, 1.2, 0., [1., 0.])), IDENTITY)
    for k in range(4, 8):
        out = identity.update(stamped(k * .05, (1, 1.2, 0., [1., 0.]), (5, 1.2, .48, [1., 0.])), IDENTITY)
    if wander:
        for k in range(8, 12):
            out = identity.update(stamped(k * .05, (1, 1.2, 0., [1., 0.]), (5, 1.2, 1., [1., 0.])), IDENTITY)
    assert out.state == LeaderState.LOCKED and out.track_id == 1
    for k in range(12, 20):
        out = identity.update(stamped(k * .05, (5, 1.2, .48, [1., 0.])), IDENTITY)
    return identity, out


def test_a_second_track_born_beside_the_leader_takes_over_when_the_main_track_ends():
    identity, out = _shadow(.6)
    assert out.state == LeaderState.LOCKED and out.track_id == 5
    # Without the shadow rule the same track is remembered as a bystander.
    identity, out = _shadow(0.)
    assert 5 in identity.nonleader_ids and out.state != LeaderState.LOCKED


def test_a_track_that_once_left_the_leaders_side_stays_a_bystander():
    identity, out = _shadow(.6, wander=True)
    assert 5 in identity.nonleader_ids and out.state != LeaderState.LOCKED
