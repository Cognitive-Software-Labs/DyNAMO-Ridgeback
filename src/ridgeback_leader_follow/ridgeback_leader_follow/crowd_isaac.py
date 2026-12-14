"""F1 Isaac loop using the production Ridgeback USD, rig and sensor bindings."""
import math
import os
import subprocess
import sys
import time
import traceback

from ridgeback_leader_follow.crowd_geometry import create_isaac_scene, animate_isaac_person
from ridgeback_leader_follow.crowd_sensors import SensorEvidence


def wait_for_follower(drive, ros, rig, app, dt, timeline, publish_robot):
    """Step the frozen scene until the follow stack publishes commands and a leader state."""
    deadline = time.monotonic() + drive.startup_timeout
    settle = round(drive.settle_seconds / dt)
    while True:
        ready = (ros.node.count_publishers('cmd_vel') > 0
                 and ros.node.count_publishers('leader_follow/leader') > 0)
        if ready and settle <= 0:
            return
        if ready:
            settle -= 1
        if time.monotonic() > deadline:
            raise TimeoutError('Follow stack (cmd_vel and leader_follow/leader publishers) did not start')
        rig.step(dt, now=timeline.get_current_time())
        app.update()
        publish_robot()
        time.sleep(dt / drive.real_time_factor)


class ChaseCamera:
    """Viewport camera behind and above the robot; its heading eases toward the robot's.

    ``room`` (x0, x1, y0, y1, ceiling) keeps the eye inside the walls and under
    the ceiling: from above the slab the view is a white sheet, and at either end
    of the hall a camera 4.5 m behind the robot would otherwise sit outside a wall.
    """

    def __init__(self, back=4.5, height=2.4, ahead=2.5, ease=.06, room=None, set_view=None):
        if set_view is None:
            from isaacsim.core.utils.viewports import set_camera_view as set_view
        self.set_view, self.back, self.ahead, self.ease, self.room = set_view, back, ahead, ease, room
        self.height = min(height, room[4] - .5) if room else height
        self.yaw = None

    def eye(self, x, y):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        ex, ey = x - self.back * c, y - self.back * s
        if self.room:
            x0, x1, y0, y1, _ = self.room
            ex, ey = min(max(ex, x0 + .4), x1 - .4), min(max(ey, y0 + .4), y1 - .4)
        return [ex, ey, self.height]

    def update(self, x, y, yaw):
        if self.yaw is None:
            self.yaw = yaw
        self.yaw += self.ease * math.atan2(math.sin(yaw - self.yaw), math.cos(yaw - self.yaw))
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.set_view(eye=self.eye(x, y), target=[x + self.ahead * c, y + self.ahead * s, .8])


class LeaderMarker:
    """Window overlay on the person the robot follows: green LOCKED, amber UNCERTAIN, red LOST.

    An omni.ui.scene view drawn over the viewport window, not a stage prim or
    debug-draw line: the RTX renderer, and with it the robot's camera and
    lidars, never sees it. (Debug-draw lines did appear in the camera image.)
    """

    def __init__(self, node):
        from omni.kit.viewport.utility import get_active_viewport_window
        from omni.ui import color, scene
        from leader_follow_interfaces.msg import LeaderState
        from ridgeback_leader_follow.leader_marker import LeaderView, marker_lines
        self.color, self.scene, self.view = color, scene, LeaderView()
        self.window = get_active_viewport_window()
        with self.window.get_frame('leader_follow_marker'):
            self.scene_view = scene.SceneView()
            with self.scene_view.scene:
                self.transform = scene.Transform(visible=False)
                with self.transform:
                    starts, ends, _, widths = marker_lines(0., 0., (1., 1., 1., 1.))
                    self.lines = [scene.Line(a, b, thickness=w) for a, b, w in zip(starts, ends, widths)]
        self.window.viewport_api.add_scene_view(self.scene_view)
        self.rgba = None
        node.create_subscription(LeaderState, 'leader_follow/leader', self._on_state, 10)

    def _on_state(self, msg):
        self.view.receive(msg.state, msg.has_leader, (msg.position.x, msg.position.y), time.monotonic())

    def update(self, odom_pose, world_pose):
        marker = self.view.marker(time.monotonic(), odom_pose, world_pose)
        self.transform.visible = marker is not None
        if marker is None:
            return
        x, y, rgba = marker
        self.transform.transform = self.scene.Matrix44.get_translation_matrix(x, y, 0.)
        if rgba != self.rgba:
            self.rgba = rgba
            for line in self.lines:
                line.color = self.color(*rgba)


def write_pacing(output, scene_seconds, wall_seconds, drive):
    """``pacing.json``: requested and achieved simulated seconds per wall second."""
    import json
    record = {'scene_s': round(scene_seconds, 3), 'wall_s': round(wall_seconds, 3),
              'requested_real_time_factor': drive.real_time_factor,
              'achieved_real_time_factor': round(scene_seconds / wall_seconds, 3) if wall_seconds > 0 else None,
              'sensor_noise': drive.sensor_noise}
    (output / 'pacing.json').write_text(json.dumps(record, indent=2) + '\n')
    return record


def chase_room(scene_profile, environment):
    """The room the chase camera must stay inside, or None when unknown."""
    if scene_profile == 'realistic' and (environment or 'modern_office') == 'modern_office':
        from ridgeback_leader_follow.realistic_layout import CEILING, X0, X1, Y0, Y1
        return X0, X1, Y0, Y1, CEILING
    return None


def run(scenario, duration, output, writer, gui, finish, record=False, scene_profile="baseline", environment=None, render_quality="reference", tuning=None, drive=None):
    """``drive`` (a DriveOptions) lets cmd_vel move the robot; None keeps it stationary."""
    from ridgeback_leader_follow.simulation_performance import RuntimeTuning
    tuning=tuning or RuntimeTuning()
    from ament_index_python.packages import get_package_share_directory
    from pathlib import Path
    from ridgeback_leader_follow.crowd_runner import stop_process, write_sample
    import yaml

    adapter = Path(get_package_share_directory('ridgeback_autonomy_isaac')) / 'sim/isaac'
    sys.path.insert(0, str(adapter))
    # Use the same generated description as the production Isaac backend.
    with (output / 'description.log').open('w') as log:
        subprocess.run(['ros2', 'run', 'clearpath_generator_common', 'generate_description',
                        '-s', str(output / 'setup')], stdout=log, stderr=subprocess.STDOUT,
                       check=True, timeout=30)
        urdf = subprocess.check_output(['xacro', str(output / 'setup/robot.urdf.xacro'),
                                       'is_sim:=true', 'camera_support_deck_z:=0.280'], text=True)
    params = output / 'robot_state_publisher.yaml'
    params.write_text(yaml.safe_dump({'/**': {'ros__parameters': {
        'use_sim_time': True, 'robot_description': urdf}}}))
    rsp_log = (output / 'robot_state_publisher.log').open('w')
    rsp = subprocess.Popen(['ros2', 'run', 'robot_state_publisher', 'robot_state_publisher',
        '--ros-args', '--params-file', str(params), '-r', '__ns:=/r100_0001',
        '-r', '/tf:=tf', '-r', '/tf_static:=tf_static'],
        stdout=rsp_log, stderr=subprocess.STDOUT, start_new_session=True)
    app = None
    ros = None
    monitor = None
    depth_handle = None
    error = None
    try:
        os.environ.setdefault('OMNI_KIT_ACCEPT_EULA', 'YES')
        from isaacsim import SimulationApp
        # Over a remote desktop, the window's size dominates GUI frame cost
        # (measured 17 FPS at 1920x1080, 67 FPS at 640x480 for the same scene).
        width, height = (int(v) for v in os.environ.get('ISAAC_WINDOW', '1280x720').split('x'))
        app = SimulationApp({'headless': not gui, 'width': width, 'height': height,
                             'window_width': width, 'window_height': height})
        if render_quality == 'performance':
            import carb
            settings = carb.settings.get_settings()
            # Retain RTX materials/textures; remove expensive secondary rays.
            for key in ('/rtx/shadows/enabled', '/rtx/reflections/enabled',
                        '/rtx/indirectDiffuse/enabled'):
                settings.set_bool(key, False)
        import omni.timeline
        import omni.usd
        from isaacsim.core.utils.extensions import enable_extension
        from omni.kit.loop import _loop as omni_loop
        from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics
        from robot_rig import RidgebackRig
        from ros_io import RosIO, drain_callbacks
        from sensors import attach_camera, attach_lidars
        from worlds import BASE_LINK_FLOOR_CLEARANCE

        context = omni.usd.get_context()
        context.new_stage()
        stage = context.get_stage()
        if scene_profile == 'realistic':
            from ridgeback_leader_follow.realistic_scene import create_scene
            people = create_scene(stage, scenario, environment or 'modern_office', render_quality, tuning)
        elif scene_profile == 'lab':
            from ridgeback_leader_follow.lab_scene import create_scene
            people = create_scene(stage, scenario)
        elif scene_profile == 'f3':
            from ridgeback_leader_follow.f3_scene import create_isaac_scene as create_f3_scene
            people = create_f3_scene(stage, scenario)
        else:
            people = create_isaac_scene(stage, scenario)
        animation_cache={}
        for person in scenario.people:
            animate_isaac_person(people[person.name], person, 0.,animation_cache)
        robot = stage.DefinePrim('/ridgeback', 'Xform')
        robot.GetReferences().AddReference((adapter / 'usd/robots/ridgeback_r100/ridgeback_r100.usda').as_uri())
        height = BASE_LINK_FLOOR_CLEARANCE
        UsdGeom.XformCommonAPI(robot).SetTranslate(Gf.Vec3d(0, 0, height))
        UsdPhysics.FixedJoint(stage.GetPrimAtPath('/ridgeback/drive_rig/world_fix')).CreateLocalPos0Attr(Gf.Vec3f(0, 0, height))
        root = next(p.GetPath().pathString for p in Usd.PrimRange(robot)
                    if p.HasAPI(UsdPhysics.ArticulationRootAPI) and '/drive_rig/' in str(p.GetPath()))
        physics = UsdPhysics.Scene.Define(stage, '/physicsScene')
        physx = PhysxSchema.PhysxSceneAPI.Apply(physics.GetPrim())
        physx.CreateTimeStepsPerSecondAttr(120.)
        # One stationary articulation and static colliders: GPU dynamics made
        # every substep wait on the GPU (about 13 ms of a 20 ms update in the
        # modern office). CPU PhysX leaves sensor rates and paths unchanged.
        physx.CreateEnableGPUDynamicsAttr(False)
        physx.CreateBroadphaseTypeAttr('MBP')
        enable_extension('isaacsim.ros2.bridge')
        ros = RosIO('r100_0001', odom_tf=True)
        monitor = SensorEvidence(output, record=record)
        attach_lidars(stage, '/ridgeback', 'r100_0001')
        _, depth_handle = attach_camera(stage, '/ridgeback', 'r100_0001',
                                         '640x480', drive.depth_fidelity if drive else 'ideal', depth_sink=ros.publish_d455_depth,
                                         profile_override=tuning.camera_profile(),publish_points=not tuning.reduced_sensors)
        rig = RidgebackRig(root, odom_noise=drive.odom_noise if drive else 0., seed=0)
        # One render per step. The realistic profile's RTX office makes each
        # render costly, so it steps at the camera's 30 Hz instead of 40 Hz:
        # about a third more scene time per second of wall time. Baseline and
        # F3 runs keep their recorded 40 Hz timing.
        dt = 1 / 30 if scene_profile == 'realistic' else .025
        if tuning.isaac_step_hz:
            dt = 1 / tuning.isaac_step_hz
        loop = omni_loop.acquire_loop_interface()
        loop.set_manual_step_size(dt)
        loop.set_manual_mode(True, name='main')
        timeline = omni.timeline.get_timeline_interface()
        timeline.set_time_codes_per_second(round(1 / dt))
        timeline.set_end_time(1e9)
        timeline.set_looping(False)
        timeline.play()
        for _ in range(240):
            app.update()
            if rig.ready():
                break
        else:
            raise RuntimeError('Ridgeback articulation did not initialize')
        rig.initialize()
        rig.set_planar_pose(0., 0., 0.)
        if gui and scene_profile in ('lab','realistic'):
            from isaacsim.core.utils.viewports import set_camera_view
            set_camera_view(eye=[-3., -2.6, 2.8] if scene_profile=='realistic' else [-2.5,-2.3,2.4], target=[5.,0.,.9])

        latest_odom = [None]

        def publish_robot():
            stamp = timeline.get_current_time()
            ros.publish_clock(stamp)
            ros.publish_wheel_joint_states(stamp)
            odom, twist = rig.update_odom()
            latest_odom[0] = odom
            ros.publish_odom(stamp, odom, twist)
            ros.publish_imu(stamp, 0., 0., 0.)
            ros.publish_ground_truth(stamp, *rig.ground_truth())
            ros.spin_once()
            drain_callbacks(monitor, monitor.node, 12)

        deadline = time.monotonic() + 120.
        while not monitor.ready:
            if time.monotonic() > deadline:
                raise TimeoutError(f'Robot sensors did not become ready: {monitor.stats}')
            rig.step(dt, now=timeline.get_current_time())
            app.update()
            publish_robot()
        if drive is not None:
            # People hold their start poses until the follow stack is up, so
            # the leader can be acquired before it walks away.
            wait_for_follower(drive, ros, rig, app, dt, timeline, publish_robot)
        origin = timeline.get_current_time()
        monitor.epoch = origin
        robot_truth = None
        if drive is not None:
            robot_truth = (output / 'robot_truth.csv').open('w')
            robot_truth.write('stamp,scenario_time,x,y,yaw,cmd_vx,cmd_vy,cmd_wz\n')
        last_command = (0., 0., 0.)
        pace = (dt / drive.real_time_factor) if drive is not None else (dt if gui else 0.)
        # A driving robot leaves the fixed start view within seconds; the window's
        # camera then rides behind it, turning with it gently.
        chase = ChaseCamera(room=chase_room(scene_profile, environment)) if gui and drive is not None else None
        marker = LeaderMarker(ros.node) if chase is not None else None
        scene_wall_start = time.monotonic()
        for index in range(round(duration / dt)):
            tick_start = time.monotonic()
            if not app.is_running():
                raise RuntimeError('Isaac window closed before scene completion')
            elapsed = (index + 1) * dt
            for person in scenario.people:
                animate_isaac_person(people[person.name], person, elapsed,animation_cache)
            # Without a drive option no command is consumed: the F1 observation
            # robot stays stationary.
            if drive is not None:
                command = ros.take_cmd()
                if command is not None:
                    last_command = command
                    rig.set_cmd(*command, now=timeline.get_current_time())
            rig.step(dt, now=timeline.get_current_time())
            if chase is not None:
                chase.update(*rig.ground_truth())
            if marker is not None and latest_odom[0] is not None:
                odom = latest_odom[0]
                marker.update((odom.x, odom.y, odom.yaw), rig.ground_truth())
            app.update()
            publish_robot()
            # Truth stays on the 0.05 s grid whatever the step size.
            if math.floor(elapsed / .05 + 1e-9) != math.floor((elapsed - dt) / .05 + 1e-9):
                stamp = timeline.get_current_time()
                cache = UsdGeom.XformCache(Usd.TimeCode.Default())
                for person in scenario.people:
                    matrix = cache.GetLocalToWorldTransform(people[person.name][0].GetPrim())
                    position = matrix.ExtractTranslation()
                    direction = matrix.TransformDir(Gf.Vec3d(1, 0, 0))
                    write_sample(writer, person, stamp, stamp-origin, elapsed,
                                 (*position, math.atan2(direction[1], direction[0])))
                if robot_truth is not None:
                    x, y, yaw = rig.ground_truth()
                    robot_truth.write(f'{stamp:.6f},{elapsed:.6f},{x:.6f},{y:.6f},{yaw:.6f},'
                                      + ','.join(f'{v:.6f}' for v in last_command) + '\n')
            if pace:
                time.sleep(max(0., pace - (time.monotonic() - tick_start)))
        if robot_truth is not None:
            robot_truth.close()
        if drive is not None:
            # The requested factor is an upper bound: a slow render keeps the
            # scene behind wall time, which gives perception extra time per
            # simulated second. Record what the run achieved.
            write_pacing(output, duration, time.monotonic() - scene_wall_start, drive)
        stage.GetRootLayer().Export(str(output / 'final_scene.usda'))
    except BaseException as exc:
        error = exc
        traceback.print_exc()
    finally:
        if depth_handle is not None:
            depth_handle.detach()
        if monitor is not None:
            monitor.close()
        if ros is not None:
            ros.shutdown()
        stop_process(rsp)
        rsp_log.close()
        finish(error)
        print('F1 Isaac evidence finalized; shutting down.', flush=True)
        if app is not None:
            app.close(exit_code=0 if error is None else 1)
    if error is not None:
        raise error
