import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import (
    EmitEvent,
    ExecuteProcess,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown


def generate_launch_description():
    driver_dir = get_package_share_directory('driver')
    formula_dir = get_package_share_directory('benchmark')

    waypoints_yaml = os.path.join(driver_dir, 'waypoints', 'waypoints_Msquare_CCW.yaml')
    formulas_yaml = os.path.join(formula_dir, 'formulas', 'formulas.yaml')
    formulas_stl = os.path.join(formula_dir, 'formulas', 'formulas.stl')

    turtlesim_node = Node(
        package='turtlesim',
        executable='turtlesim_node',
        name='turtlesim',
        output='screen',
    )

    odom_driver = Node(
        package='driver',
        executable='odom_driver',
        name='odom_driver_turtle1',
        parameters=[
            waypoints_yaml,
            {'speed_multiplier': 2.0},
        ],
        output='screen',
    )

    turtlesim_adapter = Node(
        package='ros2_stl_eval',
        executable='turtlesim_adapter',
        name='adapter_turtle1',
        remappings=[
            ('/stl_input', '/turtle1/stl_input'),
        ],
        output='screen',
    )

    stl_monitor = Node(
        package='ros2_stl_eval',
        executable='generic_stl_monitor',
        name='stl_monitor_node',
        parameters=[formulas_yaml, {'formula_file': formulas_stl}],
        # Remove this remapping ONLY if formulas.yaml already specifies /turtle1/stl_input
        remappings=[
            ('/stl_input', '/turtle1/stl_input'),
        ],
        output='screen',
    )

    event_listener = Node(
        package='ros2_stl_eval',
        executable='event_listener',
        name='event_listener',
        parameters=[{
            'metrics_topic': '/stl_metrics',
            'verdicts_topic': '/stl_verdicts',
            'phi_names': ['is_moving'],
        }],
        output='screen',
    )

    benchmark_runner = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'benchmark', 'single_runner',
            '--formula-file', formulas_stl,
        ],
        output='screen',
    )

    shutdown = RegisterEventHandler(
        OnProcessExit(
            target_action=benchmark_runner,
            on_exit=[EmitEvent(event=Shutdown(reason='Benchmark finished'))]
        )
    )

    return LaunchDescription([
        turtlesim_node,
        turtlesim_adapter,
        stl_monitor,
        event_listener,
        odom_driver,
        # benchmark_runner,
        # shutdown,
    ])