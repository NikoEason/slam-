import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch.substitutions import PythonExpression
from launch.actions import TimerAction, RegisterEventHandler
from launch.event_handlers import OnProcessStart

def generate_launch_description():
    
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    # map_file = os.path.join(
    #     get_package_share_directory('nav_pkg'),
    #     'maps',
    #     'map.yaml'
    # )
  
    # nav_param_file = os.path.join(
    #     get_package_share_directory('start_pkg'),
    #     'config',
    #     'nav2_params.yaml'
    # )
    # slam_param_file = os.path.join(
    #     get_package_share_directory('start_pkg'),
    #     'config',
    #     'mapper_params_online_async.yaml'
    # )

    # nav2_launch_dir = os.path.join(
    #     get_package_share_directory('nav2_bringup'), 
    #     'launch'
    # )
    
    # navigation_cmd = IncludeLaunchDescription(
    # PythonLaunchDescriptionSource([nav2_launch_dir, '/navigation_launch.py']),
    # launch_arguments={
    #     'map': map_file,
    #     'use_sim_time': use_sim_time,
    #     'params_file': nav_param_file,
    # }.items(),
    # )
    # fast_lio_cmd = IncludeLaunchDescription(
    #         PythonLaunchDescriptionSource([
    #             PathJoinSubstitution([
    #                 FindPackageShare('fast_lio'), 
    #                 'launch',
    #                 'mapping.launch.py'
    #             ])
    #         ]),
    #         launch_arguments={
    #             'odom_inv': 'true',
    #         }.items()
    # )

    point_lio_cmd = IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('point_lio'), 
                    'launch',
                    'mapping_mid360.launch.py'
                ])
            ]),
            launch_arguments={
                'odom_inv': 'true',
            }.items()
    )

    fast_lidar_cmd = IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('livox_ros_driver2'),
                    'launch_ROS2',
                    'msg_MID360_launch.py'
                ])    
            ]),
            launch_arguments={
                'use_sim_time': use_sim_time,
            }.items()
    )
    point_lidar_cmd = IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('livox_ros_driver2'),
                    'launch_ROS2',
                    'rviz_MID360_launch.py'
                ])    
            ]),
            launch_arguments={
                'use_sim_time': use_sim_time,
            }.items()
    )
    scan_cmd = Node(
        package='start_pkg',
        executable='scan',
        name='scan',
        output='screen',
    )

    connect_cmd = Node(
            package='start_pkg',
            executable='connect',
            name='connect',
            output='screen',
    )

    ros_cv_cmd = Node(
            package='start_pkg',
            executable='ros_cv',
            name='ros_cv',
            output='screen',
    )
    
    # slam_cmd =IncludeLaunchDescription(
    #         PythonLaunchDescriptionSource([
    #             PathJoinSubstitution([
    #                 FindPackageShare('slam_toolbox'),
    #                 'launch',
    #                 'online_async_launch.py'
    #                 ])
    #         ]),
    #         launch_arguments={
    #             'use_sim_time': use_sim_time,
    #             'slam_params_file': slam_param_file
    #         }.items()
    #     )
    slam_cmd = Node(            
            package='slam_gmapping',
            executable='slam_gmapping',
            name='slam_gmapping',
            output='screen',
            parameters=[{'use_sim_time':use_sim_time}]
    )

    ld = LaunchDescription()

    #ld.add_action(fast_lidar_cmd)
    ld.add_action(point_lidar_cmd)
    ld.add_action(point_lio_cmd)
    #ld.add_action(TimerAction(period=3.0, actions=[fast_lio_cmd]))
    #ld.add_action(TimerAction(period=6.0, actions=[scan_cmd]))
    #ld.add_action(TimerAction(period=3.0, actions=[slam_cmd]))
    #ld.add_action(TimerAction(period=15.0, actions=[navigation_cmd]))
    ld.add_action(ros_cv_cmd)
    ld.add_action(connect_cmd)

    return ld

