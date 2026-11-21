import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetParameter
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


OVERHEAD_TOPIC = 'overhead_obstacles'


def _overhead_obstacles(context, namespace):
    """Simulation evaluation only: a ground-truth-assisted map of fixed obstacles the 2D LiDARs
    cannot see (tools/overhead_obstacle_map.py), served on ``overhead_obstacles`` and added to
    both costmaps by nav2_overhead_obstacles.yaml with the maximum rule, so it only adds
    obstacles. Off (no extra nodes or layers) unless ``overhead_obstacles_map`` names its YAML."""
    path = LaunchConfiguration('overhead_obstacles_map').perform(context)
    if not path:
        return [], []
    if not os.path.isfile(path):
        raise FileNotFoundError(f'overhead_obstacles_map: {path} does not exist')
    overlay = ParameterFile(RewrittenYaml(
        source_file=os.path.join(get_package_share_directory('ridgeback_autonomy'), 'config',
                                 'nav2_overhead_obstacles.yaml'),
        root_key=namespace, param_rewrites={}, convert_types=True), allow_substs=True)
    nodes = [
        Node(package='nav2_map_server', executable='map_server', name='overhead_obstacles_server',
             output='screen',
             parameters=[{'yaml_filename': path, 'topic_name': OVERHEAD_TOPIC, 'frame_id': 'map'}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_overhead_obstacles', output='screen',
             parameters=[{'autostart': True}, {'node_names': ['overhead_obstacles_server']}]),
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
