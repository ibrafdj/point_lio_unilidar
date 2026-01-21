"""
Point-LIO UniLidar ROS2 Launch File for UniLidar L1
Uses lifecycle-managed component with nav2_lifecycle_manager for auto-activation.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    # Get package directory
    pkg_dir = get_package_share_directory('point_lio_unilidar')
    
    # Declare launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    config_file = LaunchConfiguration('config_file', default=os.path.join(pkg_dir, 'config', 'unilidar_l1.yaml'))
    rviz_config = LaunchConfiguration('rviz_config', default=os.path.join(pkg_dir, 'rviz_cfg', 'loam_unilidar_default.rviz'))
    use_rviz = LaunchConfiguration('use_rviz', default='true')
    
    # Point-LIO lifecycle node
    point_lio_node = LifecycleNode(
        package='point_lio_unilidar',
        executable='pointlio_mapping',
        name='pointlio_mapping',
        namespace='',
        output='screen',
        parameters=[
            config_file,
            {'use_sim_time': use_sim_time}
        ],
        remappings=[
            ('/livox/lidar', '/livox/lidar'),
            ('/livox/imu', '/livox/imu'),
        ],
    )
    
    # Event to configure the node after startup
    configure_event = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(point_lio_node),
            transition_id=Transition.TRANSITION_CONFIGURE,
        )
    )
    
    # Event handler to activate after configuration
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
    
    # RViz2 node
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
        # Launch arguments
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true'
        ),
        DeclareLaunchArgument(
            'config_file',
            default_value=os.path.join(pkg_dir, 'config', 'unilidar_l1.yaml'),
            description='Path to the configuration file'
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=os.path.join(pkg_dir, 'rviz_cfg', 'loam_unilidar_default.rviz'),
            description='Path to the RViz configuration file'
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz2 if true'
        ),
        
        # Nodes and events
        point_lio_node,
        configure_event,
        activate_event_handler,
        rviz_node,
    ])
