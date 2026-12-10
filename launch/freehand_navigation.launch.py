"""Launch the freehand_path_follower bridge node for any Nav2 workspace."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    path_topic = LaunchConfiguration('path_topic')
    mode = LaunchConfiguration('mode')
    waypoint_spacing = LaunchConfiguration('waypoint_spacing')
    controller_id = LaunchConfiguration('controller_id')
    goal_checker_id = LaunchConfiguration('goal_checker_id')

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='', description='Robot namespace'),
        DeclareLaunchArgument('use_sim_time', default_value='false', description='Use /clock'),
        DeclareLaunchArgument('path_topic', default_value='freehand_path', description='Input Path topic'),
        DeclareLaunchArgument(
            'mode',
            default_value='follow_path',
            description='Execution mode: follow_path or navigate_through_poses',
        ),
        DeclareLaunchArgument(
            'waypoint_spacing',
            default_value='0.35',
            description='Waypoint spacing (m) for navigate_through_poses mode',
        ),
        DeclareLaunchArgument(
            'controller_id',
            default_value='',
            description='Optional Nav2 controller plugin ID (empty = Nav2 default)',
        ),
        DeclareLaunchArgument(
            'goal_checker_id',
            default_value='',
            description='Optional Nav2 goal checker ID (empty = Nav2 default)',
        ),
        Node(
            package='rviz_freehand_path',
            executable='freehand_path_follower',
            name='freehand_path_follower',
            namespace=namespace,
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'path_topic': path_topic,
                'mode': mode,
                'waypoint_spacing': waypoint_spacing,
                'controller_id': controller_id,
                'goal_checker_id': goal_checker_id,
            }],
        ),
    ])
