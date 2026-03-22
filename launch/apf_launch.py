import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ws_src     = '/home/rt/ros2_ws/src/drone_apf'
    world_file = os.path.join(ws_src, 'worlds', 'apf_world.sdf')

    goal_x_arg = DeclareLaunchArgument(
        'goal_x', default_value='6.0',
        description='Goal X position'
    )
    goal_y_arg = DeclareLaunchArgument(
        'goal_y', default_value='6.0',
        description='Goal Y position'
    )

    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world_file],
        output='screen'
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        arguments=[
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
        ],
        output='screen'
    )

    apf_controller = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='drone_apf',
                executable='controller',
                name='apf_controller',
                output='screen',
                parameters=[{
                    'goal_x': LaunchConfiguration('goal_x'),
                    'goal_y': LaunchConfiguration('goal_y'),
                }],
            )
        ]
    )

    return LaunchDescription([
        goal_x_arg,
        goal_y_arg,
        gazebo,
        bridge,
        apf_controller,
    ])
