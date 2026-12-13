import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_formula = os.path.join(
        get_package_share_directory('benchmark'),
        'formulas',
        'formulas.stl'
    )

    formula_arg = DeclareLaunchArgument(
        'formula_file',
        default_value=default_formula,
        description='Path to the .stl formula file'
    )

    # 1. Turtlesim simulator
    turtlesim_node = Node(
        package='turtlesim',
        executable='turtlesim_node',
        name='sim'
    )

    # 2. Adapter bridging /turtle1/pose -> /stl_input
    turtlesim_adapter_node = Node(
        package='ros2_stl_eval',
        executable='turtlesim_adapter',
        name='turtlesim_adapter',
        output='screen'
    )

    # 3. Generic STL monitor (update phi_names to match your formulas.stl)
    stl_monitor_node = Node(
        package='ros2_stl_eval',
        executable='generic_stl_monitor',
        name='generic_stl_monitor',
        output='screen',
        parameters=[{
            'formula_file': LaunchConfiguration('formula_file'),
            'phi_names': ['phi', 'phi_safe_move', 'phi_n2', 'phi_n3', 'phi_n4', 'in_bounds'],  # <-- Replace with the formula name(s) in formulas.stl
        }]
    )

    # 4. Turtle driver node
    driver_node = Node(
        package='driver',
        executable='turtle_driver',
        name='turtle_driver',
        output='screen'
    )

    # 5. Run single_runner via ExecuteProcess so ROS doesn't append --ros-args
    benchmark_runner_proc = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'benchmark', 'single_runner',
            '--formula-file', LaunchConfiguration('formula_file'),
        ],
        output='screen'
    )

    # Shut down the entire launch when the benchmark runner finishes
    shutdown_on_finish = RegisterEventHandler(
        OnProcessExit(
            target_action=benchmark_runner_proc,
            on_exit=[EmitEvent(event=Shutdown(reason='Benchmark finished'))]
        )
    )

    return LaunchDescription([
        formula_arg,
        turtlesim_node,
        turtlesim_adapter_node,
        stl_monitor_node,
        driver_node,
        benchmark_runner_proc,
        shutdown_on_finish,
    ])