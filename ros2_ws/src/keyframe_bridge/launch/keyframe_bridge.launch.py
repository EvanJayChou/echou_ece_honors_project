from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'pose_source',
            default_value='glim',
            description="Keyframe camera pose: 'glim' (GLIM 6-DoF, frame glim_map; needs "
                        "glim.launch.py running) or 'map' (robot tree, frame map)",
        ),
        DeclareLaunchArgument('min_translation_m', default_value='0.15',
                              description='New keyframe after this much camera translation'),
        DeclareLaunchArgument('min_rotation_rad', default_value='0.20',
                              description='New keyframe after this much camera rotation'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='keyframe_bridge',
            executable='keyframe_publisher_node',
            name='keyframe_publisher_node',
            output='screen',
            parameters=[{
                'pose_source': LaunchConfiguration('pose_source'),
                'min_translation_m': LaunchConfiguration('min_translation_m'),
                'min_rotation_rad': LaunchConfiguration('min_rotation_rad'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
        ),
    ])
