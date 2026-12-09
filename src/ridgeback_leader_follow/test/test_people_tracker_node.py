"""Regression for the asynchronous RGB-D/TF backlog seen in bag playback."""
import struct
import numpy as np
import pytest
from types import SimpleNamespace
from sensor_msgs.msg import Image,CameraInfo
from rclpy.time import Time
from ridgeback_leader_follow.people_tracker_node import PeopleTrackerNode
from ridgeback_leader_follow.benchmarking.dataset import stamp
from ridgeback_leader_follow.fusion import LidarMovers


@pytest.mark.parametrize("previous", [1.9, -1.])
def test_tick_uses_newest_complete_bundle_when_latest_rgb_is_unpaired(previous):
    def image(at,encoding,data):
        msg=Image();msg.header.stamp=Time(nanoseconds=round(at*1e9)).to_msg()
        msg.header.frame_id='camera';msg.width=msg.height=1
        msg.encoding=encoding;msg.step=len(data);msg.data=data
        return msg
    older=image(1.95,'rgb8',b'\0\0\0');newer=image(2.,'rgb8',b'\0\0\0')
    depth=image(1.95,'32FC1',struct.pack('<f',1.))
    calls=[];processed=[];published=[]
    def prepare(rgb):
        calls.append(stamp(rgb))
        if stamp(rgb) > 1.99:raise ValueError('Depth has not arrived for latest RGB')
        return depth,CameraInfo(),None,[],[]
    node=SimpleNamespace(appearance_encoder=None,queues={'rgb':[older,newer]},last_rgb=previous,last_output=previous,
        output_frame='odom',observation_timeout=.15,get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=2)),
        prepare_inputs=prepare,get_logger=lambda:SimpleNamespace(warning=lambda *a,**k:None),
        fusion=SimpleNamespace(stamp=1.9,update=lambda at,measurements:processed.append(at) or [],unmatched_lidar=[]),
        movers=LidarMovers(),mover_publisher=SimpleNamespace(publish=lambda msg:None),
        detector=SimpleNamespace(detect=lambda pixels:[]),image_association=SimpleNamespace(update=lambda boxes,shape:[]),lidars={},
        publisher=SimpleNamespace(publish=published.append),update_movers=lambda:None)
    node.lidar_measurements=lambda scans,matrices:[]
    node.publish_measurements=lambda at,measurements:PeopleTrackerNode.publish_measurements(node,at,measurements)
    PeopleTrackerNode.tick(node)
    assert calls == pytest.approx([2.,1.95])
    assert processed == pytest.approx([1.95])
    assert len(published) == 1
    assert stamp(published[0]) == pytest.approx(1.95)


def test_lidar_only_uses_observed_scan_when_rgb_bundle_is_unavailable():
    def scan(at):
        return SimpleNamespace(header=SimpleNamespace(stamp=Time(nanoseconds=round(at*1e9)).to_msg(),frame_id='laser'))
    published=[]
    node=SimpleNamespace(queues={'front':[scan(1.9),scan(2.)]},last_output=1.8,
        latest=lambda key,at:scan(at),
        transform=lambda frame,at:None,
        lidar_measurements=lambda scans,matrices:['observed scan measurements'],
        publish_measurements=lambda at,measurements:published.append((at,measurements)))
    assert PeopleTrackerNode.lidar_only(node)
    assert published==[(2.,['observed scan measurements'])]
    node.last_output=2.
    assert not PeopleTrackerNode.lidar_only(node)
    assert len(published)==1


def test_empty_heartbeat_waits_for_configured_observation_timeout():
    published=[]
    rgb=SimpleNamespace(header=SimpleNamespace(stamp=Time(seconds=2).to_msg()))
    node=SimpleNamespace(queues={'rgb':[rgb]},last_rgb=2.,last_output=2.,
        output_frame='odom',observation_timeout=.25,appearance_encoder=None,
        get_clock=lambda:SimpleNamespace(now=lambda:Time(nanoseconds=2_200_000_000)),
        get_logger=lambda:SimpleNamespace(warning=lambda *a,**k:None),
        publisher=SimpleNamespace(publish=published.append),update_movers=lambda:None)
    PeopleTrackerNode.tick(node)
    assert published==[]
    node.get_clock=lambda:SimpleNamespace(now=lambda:Time(nanoseconds=2_300_000_000))
    PeopleTrackerNode.tick(node)
    assert len(published)==1 and not published[0].people


def test_late_scan_keeps_the_camera_frame_with_the_fresh_scans():
    def message(at,frame='camera',size=1):
        return SimpleNamespace(header=SimpleNamespace(stamp=Time(nanoseconds=round(at*1e9)).to_msg(),frame_id=frame),
                               width=size,height=size,d=[])
    rgb=message(2.);depth=message(2.);info=message(2.);rear=message(1.98,'rear_laser')
    def latest(key,at):
        if key=='front':raise ValueError('Missing or stale front')
        return {'depth':depth,'info':info,'rear':rear}[key]
    node=SimpleNamespace(latest=latest,transform=lambda frame,at:frame)
    _,_,matrix,scans,matrices=PeopleTrackerNode.prepare_inputs(node,rgb)
    assert matrix=='camera'
    assert scans==[('rear',rear)] and matrices==['rear_laser']


def scan_node(fronts,rears,detect,tracks=(),fusion_stamp=None):
    """A tracker with only the scan path: identity TF and a scripted detector."""
    def scan(at,frame):
        return SimpleNamespace(header=SimpleNamespace(stamp=Time(nanoseconds=round(at*1e9)).to_msg(),frame_id=frame),
                               angle_min=0.,angle_increment=.01,ranges=(1.,),range_min=.1,range_max=10.)
    published=[]
    node=SimpleNamespace(queues={'front':[scan(t,'front_laser') for t in fronts],'rear':[scan(t,'rear_laser') for t in rears]},
        max_age=.075,last_mover_scan=-1.,mover_claim_radius=.5,output_frame='odom',scan_people={},
        lidars={'front':SimpleNamespace(detect=detect),'rear':SimpleNamespace(detect=lambda sensor:[])},
        fusion=SimpleNamespace(stamp=fusion_stamp,tracks=[SimpleNamespace(state=np.array(t[:4],dtype=float),
            last_seen=t[4] if len(t) > 4 else fusion_stamp) for t in tracks]),
        movers=LidarMovers(),mover_publisher=SimpleNamespace(publish=published.append),
        transform=lambda frame,at:np.eye(4))
    node.latest=lambda key,at:PeopleTrackerNode.latest(node,key,at)
    node.detect_scan=lambda key,scan:PeopleTrackerNode.detect_scan(node,key,scan)
    node.lidar_points=lambda scans,matrices:PeopleTrackerNode.lidar_points(node,scans,matrices)
    return node,published,scan


def test_movers_are_tracked_on_scans_that_arrive_late():
    # Isaac's scans reach the tracker about 0.3 s after their stamps, after the
    # camera frame of that moment was fused without them. The walker must
    # still be tracked, on the scans' own stamps; the camera-fused person
    # standing at (1, 0) is theirs, not a walker.
    times=[round(.1*k,1) for k in range(6)]
    walker=lambda t:(2.,-3.+1.5*t)
    node,published,_=scan_node(times,times,lambda sensor:[walker(sensor.stamp),(1.,0.)],
                               tracks=[(1.,0.,0.,0.)],fusion_stamp=.8)
    PeopleTrackerNode.update_movers(node)
    assert [stamp(m) for m in published] == pytest.approx(times)
    last=published[-1].people
    assert len(last) == 1
    assert (last[0].position.x,last[0].position.y) == pytest.approx(walker(.5),abs=.1)
    assert last[0].velocity.y == pytest.approx(1.5,abs=.3)
    PeopleTrackerNode.update_movers(node)
    assert len(published) == len(times)  # each scan is used once


def test_newest_front_scan_waits_for_its_rear_scan():
    node,published,scan=scan_node([1.,1.1],[1.],lambda sensor:[])
    PeopleTrackerNode.update_movers(node)
    assert [stamp(m) for m in published] == pytest.approx([1.])
    node.queues['rear'].append(scan(1.1,'rear_laser'))
    PeopleTrackerNode.update_movers(node)
    assert [stamp(m) for m in published] == pytest.approx([1.,1.1])


def test_a_lidar_scan_is_detected_once_for_both_paths():
    calls=[]
    node,_,scan=scan_node([1.],[1.],lambda sensor:calls.append(sensor.stamp) or [(2.,0.)])
    front=node.queues['front'][0]
    assert PeopleTrackerNode.detect_scan(node,'front',front) == [(2.,0.)]
    assert PeopleTrackerNode.detect_scan(node,'front',front) == [(2.,0.)]
    assert calls == [1.]


def test_a_person_tracked_unseen_does_not_hide_their_lidar_walker():
    # Isaac crowd-2: an oncoming walker left the camera view; their fused track
    # was kept unseen (so unpublished) for 0.75 s and claimed their lidar
    # detections, so neither output carried them until they were 0.7 m away.
    times=[round(.1*k,1) for k in range(6)]
    walker=lambda t:(5.-1.2*t,-1.)
    node,published,_=scan_node(times,times,lambda sensor:[walker(sensor.stamp)],
                               tracks=[(5.-1.2*.6,-1.,-1.2,0.,.2)],fusion_stamp=.6)
    PeopleTrackerNode.update_movers(node)
    last=published[-1].people
    assert len(last) == 1 and last[0].position.x == pytest.approx(walker(.5)[0],abs=.15)
