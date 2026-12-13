import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration, PythonExpression
import yaml
from launch_ros.actions import Node, PushRosNamespace, SetParameter
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


OVERHEAD_TOPIC = 'overhead_obstacles'


def costmap_sensor_topics(params):
    """{rewrite key: relative topic} for every costmap layer's observation source.

    A costmap runs as its own node, /<ns>/<costmap>/<costmap>, so a relative observation topic
    resolves under /<ns>/<costmap>/, where nothing publishes: until 2026-11-23 neither costmap's
    LiDAR layer received a scan (live RoboCup check: the local costmap held none of 1331 returns).
    The launch rewrites them to the robot namespace's absolute topics."""
    out = {}
    for costmap in ('local_costmap', 'global_costmap'):
        node = params.get(costmap, {}).get(costmap, {}).get('ros__parameters', {})
        for layer in node.get('plugins', []):
            config = node.get(layer, {})
            sources = config.get('observation_sources', '')
            for source in (sources.split() if isinstance(sources, str) else sources):
                topic = config.get(source, {}).get('topic')
                if topic and not topic.startswith('/'):
                    out[f'{costmap}.{costmap}.ros__parameters.{layer}.{source}.topic'] = topic
    return out


def _absolute(namespace, topic):
    return PythonExpression(["('/' + '", namespace, "'.strip('/') if '", namespace,
                             "'.strip('/') else '') + '/", topic, "'"])
KEEPOUT_MASK_TOPIC = 'overhead_keepout_mask'
KEEPOUT_INFO_TOPIC = 'overhead_keepout_info'


def _overhead_obstacles(context, namespace):
    """Simulation evaluation only: a ground-truth-assisted map of fixed obstacles the 2D LiDARs
    cannot see (tools/overhead_obstacle_map.py). Its keepout image (marked cells occupied, the
    rest unknown) feeds Nav2's KeepoutFilter in both costmaps (nav2_overhead_obstacles.yaml):
    marked cells are lethal even where SLAM has not mapped the floor; nothing else changes.
    The plain image is served on ``overhead_obstacles`` for the mission's planning grid.
    Off (no extra nodes or filters) unless ``overhead_obstacles_map`` names its YAML."""
    path = LaunchConfiguration('overhead_obstacles_map').perform(context)
    if not path:
        return [], []
    keepout = path[:-len('.yaml')] + '.keepout.yaml'
    for required in (path, keepout):
        if not os.path.isfile(required):
            raise FileNotFoundError(f'overhead_obstacles_map: {required} does not exist')
    ns = (namespace if isinstance(namespace, str) else namespace.perform(context)).strip('/')
    ns = f'/{ns}' if ns else ''
    topics = {name: f'{ns}/{name}' for name in (OVERHEAD_TOPIC, KEEPOUT_MASK_TOPIC, KEEPOUT_INFO_TOPIC)}
    overlay = ParameterFile(RewrittenYaml(
        source_file=os.path.join(get_package_share_directory('ridgeback_autonomy'), 'config',
                                 'nav2_overhead_obstacles.yaml'),
        root_key=namespace,
        param_rewrites={'filter_info_topic': topics[KEEPOUT_INFO_TOPIC]},
        convert_types=True), allow_substs=True)
    servers = ['overhead_obstacles_server', 'overhead_keepout_mask_server', 'overhead_keepout_info_server']
    nodes = [
        Node(package='nav2_map_server', executable='map_server', name=servers[0], output='screen',
             parameters=[{'yaml_filename': path, 'topic_name': topics[OVERHEAD_TOPIC], 'frame_id': 'map'}]),
        Node(package='nav2_map_server', executable='map_server', name=servers[1], output='screen',
             parameters=[{'yaml_filename': keepout, 'topic_name': topics[KEEPOUT_MASK_TOPIC], 'frame_id': 'map'}]),
        Node(package='nav2_map_server', executable='costmap_filter_info_server', name=servers[2], output='screen',
             parameters=[{'type': 0, 'filter_info_topic': topics[KEEPOUT_INFO_TOPIC],
                          'mask_topic': topics[KEEPOUT_MASK_TOPIC], 'base': 0.0, 'multiplier': 1.0}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_overhead_obstacles', output='screen',
             parameters=[{'autostart': True}, {'node_names': servers}]),
    ]
    return [overlay], nodes


def _elevated_obstacles(context, namespace, use_sim_time, nav2_params_file):
    """Opt-in development candidate, not part of the evaluated configuration: the filtered forward
    depth cloud as one more source of the collision monitor and the local costmap
    (config/elevated_obstacle_protection.yaml, depth_obstacle_filter). Off unless
    ``elevated_obstacle_protection`` is true. The camera looks forward: the rear-first final
    parking leg is not covered."""
    if LaunchConfiguration('elevated_obstacle_protection').perform(context).lower() not in ('true', '1'):
        return [], []
    overlay = ParameterFile(RewrittenYaml(
        source_file=os.path.join(get_package_share_directory('ridgeback_autonomy'), 'config',
                                 'elevated_obstacle_protection.yaml'),
        root_key=namespace,
        param_rewrites={'topic': _absolute(namespace, 'sensors/camera_0/obstacle_points')},
        convert_types=True), allow_substs=True)
    node = Node(package='ridgeback_autonomy', executable='depth_obstacle_filter', name='depth_obstacle_filter',
                output='screen', parameters=[{'use_sim_time': use_sim_time, 'nav2_params_path': nav2_params_file}],
                remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')])
    return [overlay], [node]


def generate_launch_description():
    pkg_this = get_package_share_directory('ridgeback_autonomy')

    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    mppi_visualize = LaunchConfiguration('mppi_visualize')

    nav2_params_file = os.path.join(pkg_this, 'config', 'nav2_params.yaml')

    # Nodes we actually need (no docking_server, route_server, or waypoint_follower)
    lifecycle_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'velocity_smoother',
        'collision_monitor',
        'bt_navigator',
    ]

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=nav2_params_file,
            root_key=namespace,
            param_rewrites={
                'autostart': 'true',
                'controller_server.ros__parameters.FollowPath.visualize': mppi_visualize,
                **{key: _absolute(namespace, topic) for key, topic in
                   costmap_sensor_topics(yaml.safe_load(open(nav2_params_file))).items()},
            },
            convert_types=True,
        ),
        allow_substs=True,
    )

    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]


    def _group(context):
        overlay, overhead_nodes = _overhead_obstacles(context, namespace)
        elevated, elevated_nodes = _elevated_obstacles(context, namespace, use_sim_time, nav2_params_file)
        return (
            GroupAction([
                PushRosNamespace(namespace),
                SetParameter('use_sim_time', use_sim_time),

                Node(
                    package='nav2_controller',
                    executable='controller_server',
                    output='screen',
                    parameters=[configured_params, *overlay, *elevated],
                    remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
                ),
                Node(
                    package='nav2_smoother',
                    executable='smoother_server',
                    name='smoother_server',
                    output='screen',
                    parameters=[configured_params],
                    remappings=remappings,
                ),
                Node(
                    package='nav2_planner',
                    executable='planner_server',
                    name='planner_server',
                    output='screen',
                    parameters=[configured_params, *overlay],
                    remappings=remappings,
                ),
                Node(
                    package='nav2_behaviors',
                    executable='behavior_server',
                    name='behavior_server',
                    output='screen',
                    parameters=[configured_params],
                    remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
                ),
                Node(
                    package='nav2_velocity_smoother',
                    executable='velocity_smoother',
                    name='velocity_smoother',
                    output='screen',
                    parameters=[configured_params],
                    remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
                ),
                Node(
                    package='nav2_collision_monitor',
                    executable='collision_monitor',
                    name='collision_monitor',
                    output='screen',
                    parameters=[configured_params, *elevated],
                    remappings=remappings,
                ),
                Node(
                    package='nav2_bt_navigator',
                    executable='bt_navigator',
                    name='bt_navigator',
                    output='screen',
                    parameters=[configured_params],
                    remappings=remappings,
                ),
                *overhead_nodes,
                *elevated_nodes,
                Node(
                    package='nav2_lifecycle_manager',
                    executable='lifecycle_manager',
                    name='lifecycle_manager_navigation',
                    output='screen',
                    parameters=[
                        {'autostart': True},
                        {'node_names': lifecycle_nodes},
                    ],
                ),
            ])
        )

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='r100_0001'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'overhead_obstacles_map', default_value='',
            description='Simulation evaluation only: ground-truth-assisted overhead-obstacle map YAML '
                        'added to both costmaps (empty: off)'),
        DeclareLaunchArgument(
            'elevated_obstacle_protection', default_value='false',
            description='Opt-in, not part of the evaluated configuration: forward depth cloud in the collision monitor '
                        'and local costmap; does not cover the rear-first final parking leg'),
        DeclareLaunchArgument(
            'mppi_visualize',
            default_value='false',
            description='Publish MPPI trajectory visualization topics',
        ),

        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),

        OpaqueFunction(function=lambda context: [_group(context)]),
    ])
