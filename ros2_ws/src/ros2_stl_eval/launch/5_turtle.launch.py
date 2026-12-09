import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    eval_dir = get_package_share_directory('ros2_stl_eval')
    driver_dir = get_package_share_directory('driver')

    waypoints_Msquare_CCW_yaml = os.path.join(driver_dir, 'waypoints', 'waypoints_Msquare_CCW.yaml')
    waypoints_Msquare_CW_yaml = os.path.join(driver_dir, 'waypoints', 'waypoints_Msquare_CW.yaml')
    waypoints_Ssquare_CCW_yaml = os.path.join(driver_dir, 'waypoints', 'waypoints_Ssquare_CCW.yaml')
    waypoints_Ssquare_CW_yaml = os.path.join(driver_dir, 'waypoints', 'waypoints_Ssquare_CW.yaml')
    waypoints_track_CCW_yaml = os.path.join(driver_dir, 'waypoints', 'waypoints_track_CCW.yaml')
    formulas_yaml = os.path.join(eval_dir, 'formulas', '5t_formulas.yaml')
    formulas_stl = os.path.join(eval_dir, 'formulas', '5t_formulas.stl')  

    # 1. Turtlesim
    turtlesim_node = Node(
        package='turtlesim',
        executable='turtlesim_node',
        name='turtlesim',
        output='screen',
    )

    # 2. Spawn turtle2 after 1 second so turtlesim's /spawn service is ready
    spawn_turtle2 = TimerAction(
        period=2.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    'ros2', 'service', 'call', '/spawn', 'turtlesim/srv/Spawn',
                    "{x: 7.5, y: 7.5, theta: 0.0, name: 'turtle2'}"
                ],
                output='screen',
            )
        ],
    )
    
    spawn_turtle3 = TimerAction(
        period=3.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    'ros2', 'service', 'call', '/spawn', 'turtlesim/srv/Spawn',
                    "{x: 9.5, y: 9.5, theta: 0.0, name: 'turtle3'}"
                ],
                output='screen',
            )
        ],
    
    )

    spawn_turtle4 = TimerAction(
        period=4.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    'ros2', 'service', 'call', '/spawn', 'turtlesim/srv/Spawn',
                    "{x: 1.5, y: 9.5, theta: 0.0, name: 'turtle4'}"
                ],
                output='screen',
            )
        ],
    
    )

    spawn_turtle5 = TimerAction(
        period=5.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    'ros2', 'service', 'call', '/spawn', 'turtlesim/srv/Spawn',
                    "{x: 5.5, y: 5.5, theta: 0.0, name: 'turtle5'}"
                ],
                output='screen',
            )
        ],
    
    )

    # 3. Odom Drivers
    driver_turtle1 = Node(
        package='driver',
        executable='odom_driver',
        name='odom_driver_turtle1',
        parameters=[
            waypoints_Msquare_CCW_yaml,
            {'speed_multiplier': 1.0},
        ],
        output='screen',
    )

    driver_turtle2 = Node(
        package='driver',
        executable='odom_driver',
        name='odom_driver_turtle2',
        parameters=[
            waypoints_Msquare_CW_yaml,
            {'speed_multiplier': .75},
        ],
        remappings=[
            ('/turtle1/pose', '/turtle2/pose'),
            ('/turtle1/cmd_vel', '/turtle2/cmd_vel'),
            ('/turtle1/speed_scale', '/turtle2/speed_scale'),
            ('/turtle1/avoid_offset', f'/turtle2/avoid_offset'),
        ],
        output='screen',
    )

    driver_turtle3 = Node(
        package='driver',
        executable='odom_driver',
        name='odom_driver_turtle3',
        parameters=[
            waypoints_Ssquare_CW_yaml,
            {'speed_multiplier': 1.0},
        ],
        remappings=[
            ('/turtle1/pose', '/turtle3/pose'),
            ('/turtle1/cmd_vel', '/turtle3/cmd_vel'),
            ('/turtle1/speed_scale', '/turtle3/speed_scale'),
            ('/turtle1/avoid_offset', f'/turtle3/avoid_offset'),
        ],
        output='screen',
    )

    driver_turtle4 = Node(
        package='driver',
        executable='odom_driver',
        name='odom_driver_turtle4',
        parameters=[
            waypoints_Ssquare_CCW_yaml,
            {'speed_multiplier': .75},
        ],
        remappings=[
            ('/turtle1/pose', '/turtle4/pose'),
            ('/turtle1/cmd_vel', '/turtle4/cmd_vel'),
            ('/turtle1/speed_scale', '/turtle4/speed_scale'),
            ('/turtle1/avoid_offset', f'/turtle4/avoid_offset'),
        ],
        output='screen',
    )

    driver_turtle5 = Node(
        package='driver',
        executable='odom_driver',
        name='odom_driver_turtle5',
        parameters=[
            waypoints_track_CCW_yaml,
            {'speed_multiplier': 1.25},
        ],
        remappings=[
            ('/turtle1/pose', '/turtle5/pose'),
            ('/turtle1/cmd_vel', '/turtle5/cmd_vel'),
            ('/turtle1/speed_scale', '/turtle5/speed_scale'),
            ('/turtle1/avoid_offset', f'/turtle5/avoid_offset'),
        ],
        output='screen',
    )

    # # 3. Point Drivers
    # driver_turtle1 = Node(
    #     package='driver',
    #     executable='point_driver',
    #     name='point_driver_turtle1',
    #     parameters=[
    #         waypoints_Msquare_CCW_yaml,
    #         {'max_speed': 8.0},
    #     ],
    #     output='screen',
    # )

    # driver_turtle2 = Node(
    #     package='driver',
    #     executable='point_driver',
    #     name='point_driver_turtle2',
    #     parameters=[
    #         waypoints_Msquare_CW_yaml,
    #         {'max_speed': 6.0},
    #     ],
    #     remappings=[
    #         ('/turtle1/pose', '/turtle2/pose'),
    #         ('/turtle1/cmd_vel', '/turtle2/cmd_vel'),
    #         ('/turtle1/speed_scale', '/turtle2/speed_scale'),
    #         ('/turtle1/avoid_offset', f'/turtle2/avoid_offset'),
    #     ],
    #     output='screen',
    # )

    # driver_turtle3 = Node(
    #     package='driver',
    #     executable='point_driver',
    #     name='point_driver_turtle3',
    #     parameters=[
    #         waypoints_Ssquare_CW_yaml,
    #         {'max_speed': 4.0},
    #     ],
    #     remappings=[
    #         ('/turtle1/pose', '/turtle3/pose'),
    #         ('/turtle1/cmd_vel', '/turtle3/cmd_vel'),
    #         ('/turtle1/speed_scale', '/turtle3/speed_scale'),
    #         ('/turtle1/avoid_offset', f'/turtle3/avoid_offset'),
    #     ],
    #     output='screen',
    # )

    # driver_turtle4 = Node(
    #     package='driver',
    #     executable='point_driver',
    #     name='point_driver_turtle4',
    #     parameters=[
    #         waypoints_Ssquare_CCW_yaml,
    #         {'max_speed': 5.0},
    #     ],
    #     remappings=[
    #         ('/turtle1/pose', '/turtle4/pose'),
    #         ('/turtle1/cmd_vel', '/turtle4/cmd_vel'),
    #         ('/turtle1/speed_scale', '/turtle4/speed_scale'),
    #         ('/turtle1/avoid_offset', f'/turtle4/avoid_offset'),
    #     ],
    #     output='screen',
    # )

    # driver_turtle5 = Node(
    #     package='driver',
    #     executable='point_driver',
    #     name='point_driver_turtle5',
    #     parameters=[
    #         waypoints_track_CCW_yaml,
    #         {'max_speed': 8.0},
    #     ],
    #     remappings=[
    #         ('/turtle1/pose', '/turtle5/pose'),
    #         ('/turtle1/cmd_vel', '/turtle5/cmd_vel'),
    #         ('/turtle1/speed_scale', '/turtle5/speed_scale'),
    #         ('/turtle1/avoid_offset', f'/turtle5/avoid_offset'),
    #     ],
    #     output='screen',
    # )

    # 4. Turtlesim Adapters
    adapter_turtle1 = Node(
        package='ros2_stl_eval',
        executable='turtlesim_adapter',
        name='adapter_turtle1',
        remappings=[
            ('/stl_input', '/turtle1/stl_input'),
        ],
        output='screen',
    )

    adapter_turtle2 = Node(
        package='ros2_stl_eval',
        executable='turtlesim_adapter',
        name='adapter_turtle2',
        remappings=[
            ('/turtle1/pose', '/turtle2/pose'),
            ('/stl_input', '/turtle2/stl_input'),
        ],
        output='screen',
    )

    adapter_turtle3 = Node(
        package='ros2_stl_eval',
        executable='turtlesim_adapter',
        name='adapter_turtle3',
        remappings=[
            ('/turtle1/pose', '/turtle3/pose'),
            ('/stl_input', '/turtle3/stl_input'),
        ],
        output='screen',
    )

    adapter_turtle4 = Node(
        package='ros2_stl_eval',
        executable='turtlesim_adapter',
        name='adapter_turtle4',
        remappings=[
            ('/turtle1/pose', '/turtle4/pose'),
            ('/stl_input', '/turtle4/stl_input'),
        ],
        output='screen',
    )

    adapter_turtle5 = Node(
        package='ros2_stl_eval',
        executable='turtlesim_adapter',
        name='adapter_turtle5',
        remappings=[
            ('/turtle1/pose', '/turtle5/pose'),
            ('/stl_input', '/turtle5/stl_input'),
        ],
        output='screen',
    )

    # 5. Fused Multi-Source STL Monitor
    stl_monitor = Node(
        package='ros2_stl_eval',
        executable='generic_stl_monitor',
        name='stl_monitor_node',
        parameters=[
            formulas_yaml,
            {'formula_file': formulas_stl},
        ],
        output='screen',
    )

    # 6. Event Listener (filtered to safe_distance)
    event_listener = Node(
        package='ros2_stl_eval',
        executable='event_listener',
        name='event_listener',
        parameters=[{
            'metrics_topic': '/stl_metrics',
            'verdicts_topic': '/stl_verdicts',
            'phi_names': ["safe_1_2", "safe_1_3", "safe_1_4", "safe_1_5", "safe_2_3", "safe_2_4", "safe_2_5", "safe_3_4", "safe_3_5", "safe_4_5"],
        }],
        output='screen',
    )

    # # 7. Real-Time Plotter (filtered to safe_distance)
    # stl_plotter = Node(
    #     package='ros2_stl_eval_plotter',
    #     executable='stl_plotter',
    #     name='stl_plotter',
    #     parameters=[{
    #         'metrics_topic': '/stl_verdicts',
    #         'phi_names': ['safe_1_2','safe_2_1'],
    #     }],
    #     remappings=[
    #         ('/stl_metrics', '/stl_verdicts'),
    #     ],
    #     output='screen',
    # )
    # 8. Safety Supervisor (throttles turtle2 when safe_1_2 is violated)
    safety_supervisor = Node(
        package='ros2_stl_eval',
        executable='safety_supervisor',
        name='safety_supervisor',
        parameters=[{
            'verdicts_topic': '/stl_verdicts',
            'phi_names': ["safe_1_2", "safe_1_3", "safe_1_4", "safe_1_5", "safe_2_3", "safe_2_4", "safe_2_5", "safe_3_4", "safe_3_5", "safe_4_5"],
            'yield_scale': 0.01,
            'cooldown_sec': 2.0,
        }],
        output='screen',
    )


    return LaunchDescription([
        turtlesim_node,
        spawn_turtle2,
        spawn_turtle3,
        spawn_turtle4,
        spawn_turtle5,
        driver_turtle1,
        driver_turtle2,
        driver_turtle3,
        driver_turtle4,
        driver_turtle5,
        adapter_turtle1,
        adapter_turtle2,
        adapter_turtle3,
        adapter_turtle4,
        adapter_turtle5,
        stl_monitor,
        event_listener,
        # stl_plotter,
        safety_supervisor
    ])