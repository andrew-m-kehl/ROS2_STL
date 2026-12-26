import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    eval_dir = get_package_share_directory('ros2_stl_eval')
    driver_dir = get_package_share_directory('driver')

    waypoints_yaml = os.path.join(driver_dir, 'waypoints', 'waypoints_grid_CW.yaml')
    formulas_yaml = os.path.join(eval_dir, 'formulas', '1t_formulas.yaml')
    formulas_stl = os.path.join(eval_dir, 'formulas', '1t_formulas.stl')
    
    return LaunchDescription([
        Node(
        package='turtlesim',
        executable='turtlesim_node',
        name='turtlesim',
        output='screen',
        ),

        
        # Node(
        #     package='driver',
        #     executable='odom_driver',
        #     name='odom_driver_turtle1',
        #     parameters=[
        #         waypoints_yaml,
        #         {'speed_multiplier': 2.0},
        #     ],
        #     output='screen',
        # ),

Node(
            package='driver',
            executable='robustness_driver',
            name='robu_driver_turtle1',
            parameters=[{
                'outer_formula_name': 'outer_bounds',
                'inner_formula_name': 'inner_bounds',
                'direction': 'CCW',
                'threshold': 1.0,
                'turn_angle_deg': 25.0,
                'step_distance': 0.75,
                'min_step_distance': 0.10,
                'max_step_distance': 1.50,
                'forward_speed': 2.0,
                'turn_speed': 2.0,
            }],
            output='screen',
        ),
        
        # Node(
        #     package='driver', 
        #     executable='manual_driver',
        #     name='manual_driver',
        #     output='screen',
        #     prefix=['gnome-terminal -- '] 
        # ),
        
        Node(
        package='ros2_stl_eval',
        executable='turtlesim_adapter',
        name='adapter_turtle1',
        remappings=[
            ('/stl_input', '/turtle1/stl_input'),
        ],
        output='screen',
        ),

        Node(
            package='ros2_stl_eval',
            executable='generic_stl_monitor',
            name='stl_monitor_node',
            parameters=[formulas_yaml, {'formula_file': formulas_stl}],
            output='screen'
        ),

        # Node(
        #     package='ros2_stl_eval',
        #     executable='event_listener',
        #     name='event_listener',
        #     parameters=[{
        #         'metrics_topic': '/stl_metrics',
        #         'verdicts_topic': '/stl_verdicts',
        #         'phi_names': ['in_bounds'],
        #     }],
        #     output='screen'
        # ),

        # Node(
        #     package='ros2_stl_eval_plotter',
        #     executable='stl_plotter',
        #     name='stl_plotter',
        #     parameters=[{'metrics_topic': '/stl_verdicts',
        #                  'phi_names': ['in_bounds', 'is_moving', 'is_fast_enough', 'all_nodes'],
        #     }],
        #     remappings=[('/stl_metrics', '/stl_verdicts')],
        #     output='screen'
        # ),
    ])