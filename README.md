# Online STL Monitoring and Benchmarking in ROS 2

A modular ROS 2 architecture integrating the STLRom C++ engine to evaluate Signal Temporal Logic (STL) formulas in real-time. This repository contains launch files for turtlesim as well as the Create3 Robot

## 1. Clone the library from Github
```bash
git clone https://github.com/andrew-m-kehl/ROS2_STL
```


### File system archetecture:
```text
ros2_ws/
└── src/
    ├── driver/
    │   ├── waypoints/
    │   │   ├── waypoints.yaml
    │   ├── include/
    │   ├── launch/
    │   │   ├── odom_driver.launch.py
    │   │   ├── point_driver.launch.py    
    │   │   └── two_turtle.launch.py
    │   ├── src/
    │   │   ├── odom_driver.cpp
    │   │   └── point_driver.cpp
    │   ├── CMakeLists.txt
    │   └── package.xml
    ├── ros2_stl_eval/
    │   ├── formulas/
    │   │   ├── 1t_formulas.yaml
    │   │   ├── 1t_formulas.stl
    │   │   ├── 2t_formulas.yaml
    │   │   └── 2t_formulas.stl
    │   ├── launch/
    │   │   ├── single_turtle.launch.py   
    │   │   ├── multi_turtle.launch.py     
    │   │   └──odom_eval.launch.py
    │   ├── src/
    │   │   ├── turtlesim_adapter.cpp
    │   │   ├── odom_adapter.cpp
    │   │   ├── generic_stl_monitor.cpp
    │   │   └── event_listener.cpp
    │   ├── STLRom/
    │   ├── CMakeLists.txt
    │   └── package.xml
    ├── ros2_stl_eval_plotter/
    │   ├── resource/
    │   ├── ros2_stl_eval_plotter/
    │   │   ├── __pycache__/
    │   │   ├── __init__.py
    │   │   └── stl_plotter.py
    │   ├── test/
    │   ├── package.xml
    │   ├── setup.cfg
    │   └── setup.py
    ├── .gitignore
    └── README.md
```

## 2. Build the STLRom Library
#### Navigate to the STLRom directory and compile the engine from source:
Terminal:
```bash
cd ros2_stl_eval/src/STLRom
mkdir build && cd build
cmake ..
make
```

## 3. Build the ROS 2 Workspace
#### Navigate to the workspace and build the ROS 2 packages:
Terminal:
```bash
cd ros2_ws
```
Terminal:
```bash
colcon build --symlink-install
```

then

```bash
source install/setup.bash
```
# System Workflow

```text

           +-----------+     +----------+     +-----------+
           |  Driver   |     |  Manual  |     |  Driver   |
  +------->| (turtle1) |<--->| Override |<--->| (turtle2) |<--------+
  |        |  (C++)    |     |  (C++)   |     |   (C++)   |         |
  |        +-----------+     +----------+     +-----------+         |
  |            |      ^                        ^      |             |
  |         cmd_vel   |                        |   cmd_vel          |
  |         (Twist)  pose                    pose  (Twist)          |
  ^            v      |                        |      v             ^
  |        +----------------+           +----------------+          |
  |        | turtlesim_node |           | turtlesim_node |          |
  |        |   (turtle1)    |           |   (turtle2)    |          |
  |        +----------------+           +----------------+          |
  |                 |                             |                 |
  |           /turtle1/pose                 /turtle2/pose           |
  |                 v                             v                 |
  |        +---------------+             +---------------+          |
  |        |    Adapter    |             |    Adapter    |          |
  |        |   (turtle1)   |             |   (turtle2)   |          |
  |        |     (C++)     |             |     (C++)     |          |
  |        +---------------+             +---------------+          |
  |                 |                             |                 |
  |        sig1:=(t1,x1,y1,v1)           sig2:=(t2,x2,y2,v2)        |
  |                 |                             |                 |
  |                 V                             V                 |
  |                 +--------------+--------------+                 |
  |                                |                                |
  |                                v                                |
  ^                           /stl_input                            ^
  |                       (Float64MultiArray)                       |
  |                                |                                |
  |                                v                                |
  |                    +-----------------------+                    |
  |                    |  Generic STL Monitor  |                    |
  |                    |         (C++)         |                    |
  |                    +-----------------------+                    |
  |                                |                                |
  |                                v                                |
  |                          (T, sig1, sig2)                        |
  |                                |                                |
  ^                                v                                ^
  |                           STLRom API                            |
  |                              (C++)                              |
  |                                |                                |
  |                                v                                |
  |                        /stl_robustness                          |
  |                                |                                |
  |                                v                                |
  |   +-------------+     +----------------+                        |
  |   | STL Plotter |<----| Event Listener |                        |
  |   |   (Python)  |     |      (C++)     |                        |
  |   +-------------+     +----------------+                        |
  |                                |                                |
  ^                                v                                ^
  |                         /stl_verdicts                           |
  |                      (Float64MultiArray)                        |
  |                                |                                |
  |                                v                                |
  |                    +----------------------+                     |
  +---------<----------|   Safety Supervisor  |----------->---------+
/turtle1/speed_scale   | (C++, /turtleN/pose) |  /turtle2/speed_scale                 
/turtle1/avoid_offset  +----------------------+  /turtle2/avoid_offset                 
                                                                    
                           
```
## TurtleSim Directions
#### Spawn the first turtle:
##### Terminal:
```bash
ros2 run turtlesim turtlesim_node
```

# Driver Files

### point_driver.cpp
Point Driver is a basic waypoint navigator that receives a list of X/Y coordinates and continuously drives the TurtleSim robot betwen those points. It also supports a manual override that allows another node to take control of the robot. When autonomous driving is toggled, the TurtleSim robot will continue to the last node it was heading towards.
#### Launch Point Driver
##### Terminal:
```bash
ros2 run driver point_driver --ros-args \
  -p waypoints_x:="[2.5, 8.5, 8.5, 2.5]" \
  -p waypoints_y:="[2.5, 2.5, 8.5, 8.5]" \
  -p max_speed:=4.0
```

### odometry_driver.cpp
Odometry driver is a timed trajectory navigator that recieves a list of X/Y coordinates then calculates linear and angular velocities and durations to move the TurtleSim robot to each of those points. It also supports a manual override that allows another node to take control of the robot. When the manual override is toggled, the location is saved via time spent at that particular velocity. When autonomous driving is toggled, the TurtleSim robot will go back to the point at which manual mode was toggled to continue.or
#### Launch Odometry Driver
##### Terminal:
```bash
ros2 run driver odom_driver --ros-args \
  -p waypoints_x:="[2.5, 8.5, 8.5, 2.5]" \
  -p waypoints_y:="[2.5, 2.5, 8.5, 8.5]" \
  -p speed_multiplier:=1.5
```
### manual_driver.cpp - Manual Control 
Manual Driver is a standalone teleoperation node that allows manual control of the robot using W/S/A/D.

#### Launch Manual Driver
##### Terminal:
```bash
ros2 run driver manual_driver
```

### Spawn a 2nd turtle and launch a driver for turtle2
##### Terminal:
```bash
ros2 service call /spawn turtlesim/srv/Spawn "{x: 2.5, y: 2.5, theta: 0.0, name: 'turtle2'}"
```
then 
#### Launch Point Driver for turtle2
##### Terminal:
```bash
ros2 run driver point_driver --ros-args \
  -r __node:=point_driver_2 \
  -r /turtle1/pose:=/turtle2/pose \
  -r /turtle1/cmd_vel:=/turtle2/cmd_vel \
  -p waypoints_x:="[2.5, 8.5, 8.5, 2.5]" \
  -p waypoints_y:="[2.5, 2.5, 8.5, 8.5]" \
  -p max_speed:=6.0
```
or
#### Launch Odometry Driver for turtle2
##### Terminal:
```bash
ros2 run driver odom_driver --ros-args \
  -r __node:=odom_driver_2 \
  -r /turtle1/pose:=/turtle2/pose \
  -r /turtle1/cmd_vel:=/turtle2/cmd_vel \
  -p waypoints_x:="[2.5, 8.5, 8.5, 2.5]" \
  -p waypoints_y:="[2.5, 2.5, 8.5, 8.5]" \
  -p speed_multiplier:=1.5
```
#### Launch Manual Driver for turtle2
##### Terminal:
```bash
ros2 run driver manual_driver --ros-args \
 -r /turtle1/cmd_vel:=turtle2/cmd_vel
```
#### waypoints.yaml
The waypoints file feeds the X/Y waypoints, the max_speed (point_driver.cpp) or speed_multiplier (odom_driver.cpp) to allow the use of the launch file. 

# Adapter Files
### turtlesim_adapter.cpp
Converts turtlesim pose messages published from nav_msg::msg::Odometry to std_msg::msg::Float64MultiArray.

##### Terminal:
```bash
ros2 run ros2_stl_eval turtlesim_adapter
```

### odom_adapter.cpp
Converts ROS2 position and velocity messages published from nav_msg::msg::Odometry to std_msg::msg::Float64MultiArray.

##### Terminal:
```bash
ros2 run driver odom_adapter --ros-args -p odom_topic:=/robot1/odom
```

# Evaluation Files
### generic_stl_monitor.cpp
Generic STL Monitor is a real-time Signal Temporal Logic (STL) runtime monitoring node wrapping the STLRom engine. It takes in time-stamped telemetry vectors, evaluates multiple STL formulas over sliding lookahead windows, logs benchmark latency statistics, and publishes continuous robustness bounds.

##### Terminal:
```bash
ros2 run ros2_stl_eval generic_stl_monitor --ros-args \
  -p formula_string:=$'signal x, y, v\nis_moving := v[t] > 0.01\n' \
  -p signal_names:="['x', 'y', 'v']" \
  -p phi_names:="['is_moving']" \
  -p phi_lookaheads:="[0.0]"
```
##### Running Multiple formulas simultaneously.
Keep a trailing newline: Always end the string with \n (or a blank line before the closing quote), as STLRom's parser can reject the last formula if it hits EOF without a newline.

Sub-formulas work too: You can define helper predicates inside formula_string and only list the top-level formulas you want published in phi_names.

Match phi_lookaheads: phi_names and phi_lookaheads must still have the exact same length, or the node will throw a validation error on startup.

##### Terminal:
```bash
ros2 run ros2_stl_eval generic_stl_monitor --ros-args \
  -p formula_string:='signal x, y, v
  is_moving := v[t] > 0.01
  in_bounds := (x[t] >= 2.0) and (x[t] <= 9.0) and (y[t] >= 2.0) and (y[t] <= 9.0)
  is_fast_enough := ev_[0, 2] (v[t] > 1.0)' \
  -p signal_names:="['x', 'y', 'v']" \
  -p phi_names:="['is_moving', 'in_bounds', 'is_fast_enough']" \
  -p phi_lookaheads:="[0.0, 0.0, 2.0]"
```

 ### generic_stl_monitor.cpp with formulas.stl and stl_params.yaml
Multiple formulas and parameters can easily be kept track of in the formula and parameters files. 

Formulas are kept in the formula file:              formulas.stl

Formula Names and lookahead_windows are kept in:    stl_params.yaml


##### Terminal:
```bash
ros2 run ros2_stl_eval generic_stl_monitor --ros-args \
       --params-file src/ros2_stl_eval/config/stl_params.yaml \
       -p formula_file:=src/ros2_stl_eval/config/formulas.stl
```

### event_listener.cpp
Event Listener is a downstream subscriber that unpacks continuous STLRom robustness triplets from the STL monitor, logs state transitions to the console whenever a formula changes satisfaction status, and republishes discrete state values for downstream logic.

##### Terminal:
```bash
ros2 run ros2_stl_eval event_listener --ros-args \
  -p metrics_topic:=/stl_metrics \
  -p verdicts_topic:=/stl_verdicts \
  -p phi_names:="['in_bounds']"
```
Event_listener does not parse STL math, so you do not pass formula_string (or signal_names / phi_lookaheads) to it—you only need to pass the exact same phi_names list in the same order so it unpacks the /stl_metrics array correctly.

##### Terminal:
```bash
ros2 run ros2_stl_eval event_listener --ros-args \
  -p metrics_topic:=/stl_metrics \
  -p verdicts_topic:=/stl_verdicts \
  -p phi_names:="['is_moving', 'in_bounds', 'is_fast_enough']"
```

### event_listener.cpp with stl_params.yaml
Event Listener can pull parameters from the stl_params.yaml file.
##### Terminal
```bash
ros2 run ros2_stl_eval event_listener --ros-args \
  --params-file src/ros2_stl_eval/config/stl_params.yaml \
  -p metrics_topic:=/stl_metrics \
  -p verdicts_topic:=/stl_verdicts
```

### stl_plotter.py
STL Plotter is a real-time visualization node that dynamically builds and updates Matplotlib subplots for each monitored STL formula, graphing discrete satisfaction verdicts (or continuous robustness metrics) over time as data arrives.

```bash
ros2 run ros2_stl_eval_plotter stl_plotter --ros-args \
  -p phi_names:="['is_moving', 'in_bounds', 'is_fast_enough', 'all_nodes']" \
  -p metrics_topic:=/stl_verdicts \
  -r /stl_metrics:=/stl_verdicts
```

Or pick just one
```bash
ros2 run ros2_stl_eval_plotter stl_plotter --ros-args \
  -p phi_names:="['in_bounds']" \
  -p metrics_topic:=/stl_verdicts \
  -r /stl_metrics:=/stl_verdicts
```

### stl_plotter.py with stl_params.yaml
STL Plotter can pull parameters from the stl_params.yaml file.
##### Terminal:
```bash
ros2 run ros2_stl_eval_plotter stl_plotter --ros-args \
  --params-file src/ros2_stl_eval/config/stl_params.yaml \
  -p metrics_topic:=/stl_verdicts \
  -r /stl_metrics:=/stl_verdicts
```

=============================================================================================
# Launch Files

The launch files will launch multiple nodes without the need to open additoinal terminal windows. 

### Launch the Evaluator, Listener and Plotter:
In Terminal 1:

```bash
ros2 launch ros2_stl_eval turtlesim_eval.launch.py
```


### Point Driver Launch:
Terminal 2:
```bash
ros2 launch driver point_driver.launch.py
```
or
Terminal 2:
### Odometry Driver Launch:
```bash
ros2 launch driver odom_driver.launch.py
```

Multi-turtle test:
```bash
ros2 launch driver two_turtle.launch.py
```

```bash
ros2 launch ros2_stl_eval multi_turtle.launch.py
```


#
### If the plotter file somehow gets lost:
```bash
chmod +x src/turtle_square_driver/src/stl_plotter.py
```
=============================================================================================
## Multi-Turtle Test

Spawn Turtle 1:
```bash
ros2 run turtlesim turtlesim_node
```
Spawn Turtle 2:
```bash
ros2 service call /spawn turtlesim/srv/Spawn "{x: 8.0, y: 8.0, theta: 0.0, name: 'turtle2'}"

ros2 run ros2_stl_eval turtlesim_adapter --ros-args \
  -r __node:=adapter_turtle1 \
  -r /stl_input:=/turtle1/stl_input
```
Start Adapter 1:
```bash
ros2 run ros2_stl_eval turtlesim_adapter --ros-args \
  -r __node:=adapter_turtle1 \
  -r /stl_input:=/turtle1/stl_input
```

Start Adapter 2:
```bash
ros2 run ros2_stl_eval turtlesim_adapter --ros-args \
  -r __node:=adapter_turtle2 \
  -r /turtle1/pose:=/turtle2/pose \
  -r /stl_input:=/turtle2/stl_input
```

Start the multi-source monitor
```bash
ros2 run ros2_stl_eval generic_stl_monitor --ros-args \
  --params-file src/ros2_stl_eval/config/AvoidCollsion.yaml \
  -p formula_file:=src/ros2_stl_eval/config/AvoidCollision.stl
```

Start the Event Listener:
```bash
ros2 run ros2_stl_eval event_listener --ros-args \
  -p phi_names:="['safe_distance']"
```

Start the Plotter:
```bash
ros2 run ros2_stl_eval_plotter stl_plotter --ros-args \
  -p phi_names:="['safe_distance']" \
  -p metrics_topic:=/stl_verdicts \
  -r /stl_metrics:=/stl_verdicts
```

2 Turtle Launch
```bash
ros2 launch ros2_stl_eval 2_turtle.launch.py
```

N Turtle Launch
```bash
ros2 launch ros2_stl_eval n_turtle.launch.py num_turtles:=3
```

=============================================================================================
## Create3 iRobot Direcitons


Manual Driver
```bash
ros2 run driver manual_driver --ros-args \
 -r /turtle1/cmd_vel:=robot1/cmd_vel
```
=============================================================================================