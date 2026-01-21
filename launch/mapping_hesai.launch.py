"""
Point-LIO UniLidar ROS2 Launch File for Hesai XT32
Uses lifecycle-managed component with auto-activation.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    pkg_dir = get_package_share_directory('point_lio_unilidar')
    
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    # Note: You may need to create a hesai.yaml config file
    config_file = LaunchConfiguration('config_file', default=os.path.join(pkg_dir, 'config', 'avia.yaml'))
    rviz_config = LaunchConfiguration('rviz_config', default=os.path.join(pkg_dir, 'rviz_cfg', 'loam_livox.rviz'))
    use_rviz = LaunchConfiguration('use_rviz', default='true')
    
    point_lio_node = LifecycleNode(
        package='point_lio_unilidar',
        executable='pointlio_mapping',
        name='pointlio_mapping',
        namespace='',
        output='screen',
        parameters=[
            config_file,
            {'use_sim_time': use_sim_time},
            {'lidar_type': 4},  # HESAIxt32 type
        ],
        remappings=[
            ('/livox/lidar', '/hesai/pandar'),
            ('/livox/imu', '/hesai/imu'),
        ],
    )
    
    configure_event = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(point_lio_node),
            transition_id=Transition.TRANSITION_CONFIGURE,
        )
    )
    
    activate_event_handler = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=point_lio_node,
            goal_state='inactive',
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(point_lio_node),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    )
                )
            ],
        )
    )
    
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_rviz),
        output='screen',
    )
    
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false', description='Use simulation clock'),
        DeclareLaunchArgument('config_file', default_value=os.path.join(pkg_dir, 'config', 'avia.yaml'), description='Config file path'),
        DeclareLaunchArgument('rviz_config', default_value=os.path.join(pkg_dir, 'rviz_cfg', 'loam_livox.rviz'), description='RViz config'),
        DeclareLaunchArgument('use_rviz', default_value='true', description='Launch RViz2'),
        point_lio_node,
        configure_event,
        activate_event_handler,
        rviz_node,
    ])
