import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetParameter
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


OVERHEAD_TOPIC = 'overhead_obstacles'
KEEPOUT_MASK_TOPIC = 'overhead_keepout_mask'
KEEPOUT_INFO_TOPIC = 'overhead_keepout_info'


def _overhead_obstacles(context, namespace):
    """Simulation evaluation only: a ground-truth-assisted map of fixed obstacles the 2D LiDARs
    cannot see (tools/overhead_obstacle_map.py), served on ``overhead_obstacles`` for a maximum
    StaticLayer in both costmaps and, as ``overhead_keepout_mask`` (unknown elsewhere), for
    Nav2's KeepoutFilter there (nav2_overhead_obstacles.yaml): the marked cells are lethal even
    where SLAM has not mapped the floor, nothing is ever cleared and unknown stays unknown.
    Off (no extra nodes, layers or filters) unless ``overhead_obstacles_map`` names its YAML."""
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
        param_rewrites={'map_topic': topics[OVERHEAD_TOPIC], 'filter_info_topic': topics[KEEPOUT_INFO_TOPIC]},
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
            },
            convert_types=True,
        ),
        allow_substs=True,
    )

    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]


    def _group(context):
        overlay, overhead_nodes = _overhead_obstacles(context, namespace)
        return (
            GroupAction([
                PushRosNamespace(namespace),
                SetParameter('use_sim_time', use_sim_time),

                Node(
                    package='nav2_controller',
                    executable='controller_server',
                    output='screen',
                    parameters=[configured_params, *overlay],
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
                    parameters=[configured_params],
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
            'mppi_visualize',
            default_value='false',
            description='Publish MPPI trajectory visualization topics',
        ),

        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),

        OpaqueFunction(function=lambda context: [_group(context)]),
    ])
