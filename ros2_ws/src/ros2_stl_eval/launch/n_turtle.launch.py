"""
To Launch:
ros2 launch ros2_stl_eval n_turtle.launch.py num_turtles:=7
"""

import math
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    n = int(LaunchConfiguration('num_turtles').perform(context))
    safe_dist = float(LaunchConfiguration('safe_dist').perform(context))
    yield_scale = float(LaunchConfiguration('yield_scale').perform(context))
    cooldown_sec = float(LaunchConfiguration('cooldown_sec').perform(context))
    dist_sq = safe_dist * safe_dist

    driver_dir = get_package_share_directory('driver')
    waypoints_yaml = os.path.join(driver_dir, 'waypoints', 'waypoints.yaml')

    actions = []

    # 1. Turtlesim
    actions.append(Node(
        package='turtlesim',
        executable='turtlesim_node',
        name='turtlesim',
        output='screen',
    ))

    # 2. Spawn turtle2..turtleN evenly around a circle after 2.0s
    spawn_cmds = []
    for i in range(2, n + 1):
        
        angle = 2.0 * math.pi * (i - 1) / n
        x = 5.5 + 3.5 * math.cos(angle)
        y = 5.5 + 3.5 * math.sin(angle)
        spawn_cmds.append(ExecuteProcess(
            cmd=[
                'ros2', 'service', 'call', '/spawn', 'turtlesim/srv/Spawn',
                f"{{x: {x:.2f}, y: {y:.2f}, theta: 0.0, name: 'turtle{i}'}}"
            ],
            output='screen',
        ))
   
    if spawn_cmds:
        actions.append(TimerAction(period=0.0, actions=spawn_cmds))

    # 3. Drivers, Adapters, and Monitor Parameters for turtle1..turtleN
    monitor_params = {
        'metrics_topic': '/stl_metrics',
    }
    signal_decls = []

    for i in range(1, n + 1):
        # Give each turtle a slightly different speed so they periodically overtake
        speed_mult = round(1.0 + 0.35 * (i - 1), 2)
        
        driver_remaps = []
        adapter_remaps = [('/stl_input', f'/turtle{i}/stl_input')]
        if i > 1:
            driver_remaps = [
                ('/turtle1/pose', f'/turtle{i}/pose'),
                ('/turtle1/cmd_vel', f'/turtle{i}/cmd_vel'),
                ('/turtle1/speed_scale', f'/turtle{i}/speed_scale'),
            ]
            adapter_remaps.append(('/turtle1/pose', f'/turtle{i}/pose'))

        driver_node = Node(
            package='driver',
            executable='odom_driver',
            name=f'odom_driver_turtle{i}',
            parameters=[waypoints_yaml, {'speed_multiplier': speed_mult}],
            remappings=driver_remaps,
            output='screen',
        )

        # driver_node = Node(
        #     package='driver',
        #     executable='point_driver',
        #     name=f'point_driver_turtle{i}',
        #     parameters=[waypoints_yaml, {'max_speed': speed_mult}],
        #     remappings=driver_remaps,
        #     output='screen',
        # )

        if i == 1:
            actions.append(driver_node)
        else:
            actions.append(TimerAction(
                period=2.0 + 2.0 * (i - 1),  # turtle2 at 4s, turtle3 at 6s, turtle4 at 8s...
                actions=[driver_node],
            ))


        actions.append(Node(
            package='ros2_stl_eval',
            executable='turtlesim_adapter',
            name=f'adapter_turtle{i}',
            remappings=adapter_remaps,
            output='screen',
        ))

        # Populate nested input_topics.turtle{i}.* for generic_stl_monitor
        sigs = [f'x{i}', f'y{i}', f'v{i}']
        signal_decls.extend(sigs)
        monitor_params[f'input_topics.turtle{i}.topic'] = f'/turtle{i}/stl_input'
        monitor_params[f'input_topics.turtle{i}.signal_names'] = sigs

    # 4. Auto-generate pairwise STL formulas: safe_1_2, safe_1_3, safe_2_3, ...
    stl_lines = [f"signal {', '.join(signal_decls)}"]
    phi_names = []
    phi_lookaheads = []

    for i in range(1, n + 1):
        for j in range(i + 1, n + 1):
            fname = f'safe_{i}_{j}'
            phi_names.append(fname)
            phi_lookaheads.append(0.0)
            stl_lines.append(
                f"{fname} := (x{i}[t] - x{j}[t]) * (x{i}[t] - x{j}[t]) "
                f"+ (y{i}[t] - y{j}[t]) * (y{i}[t] - y{j}[t]) > {dist_sq:.4f}"
            )

    monitor_params['formula_string'] = '\n'.join(stl_lines) + '\n'
    monitor_params['phi_names'] = phi_names
    monitor_params['phi_lookaheads'] = phi_lookaheads

    # 5. Fused Multi-Source STL Monitor
    actions.append(Node(
        package='ros2_stl_eval',
        executable='generic_stl_monitor',
        name='stl_monitor_node',
        parameters=[monitor_params],
        output='screen',
    ))

    # 6. Event Listener (watches all pairwise safe_i_j formulas)
    actions.append(Node(
        package='ros2_stl_eval',
        executable='event_listener',
        name='event_listener',
        parameters=[{
            'metrics_topic': '/stl_metrics',
            'verdicts_topic': '/stl_verdicts',
            'phi_names': phi_names,
        }],
        output='screen',
    ))

    # 7. Closed-Loop Safety Supervisor
    actions.append(Node(
        package='ros2_stl_eval',
        executable='safety_supervisor',
        name='safety_supervisor',
        parameters=[{
            'verdicts_topic': '/stl_verdicts',
            'phi_names': phi_names,
            'yield_scale': yield_scale,
            'cooldown_sec': cooldown_sec,
        }],
        output='screen',
    ))

    # # 8. Real-Time Plotter
    # actions.append(Node(
    #     package='ros2_stl_eval_plotter',
    #     executable='stl_plotter',
    #     name='stl_plotter',
    #     parameters=[{
    #         'metrics_topic': '/stl_verdicts',
    #         'phi_names': phi_names,
    #     }],
    #     remappings=[('/stl_metrics', '/stl_verdicts')],
    #     output='screen',
    # ))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('num_turtles', default_value='3'),
        DeclareLaunchArgument('safe_dist', default_value='2.0'),
        DeclareLaunchArgument('yield_scale', default_value='0.01'),
        DeclareLaunchArgument('cooldown_sec', default_value='2.0'),
        OpaqueFunction(function=launch_setup),
    ])