# Online STL Monitoring and Benchmarking in ROS 2

A modular ROS 2 architecture integrating the STLRom C++ engine to evaluate Signal Temporal Logic (STL) formulas in real-time. This repository contains launch files for turtlesim as well as the Create3 Robot

# Contents
1. Build Directions
2. System Workflow
3. Driver Files
4. Waypoint Files
5. Adapter Files
6. Evaluation Files
7. Visualization Files
8. Multi-node Launch Files

# 1. Build Directions
## Clone the library from Github
```bash
git clone https://github.com/andrew-m-kehl/ROS2_STL
```


### File system archetecture:
Single Source archetecture:
```text
      stl_monitor/
        ├── README.md
        ├── waypoints/
        │   └──waypoints_Msquare_CCW.yaml
        ├── formulas/
        │   ├── 1t_formulas.yaml
        │   └── 1t_formulas.stl
        ├── launch/
        │   └── 1_turtle.launch.py   
        ├── src/
        │   ├── auto_driver.cpp
        │   ├── manual_driver.cpp    
        │   ├── turtlesim_adapter.cpp
        │   ├── odom_adapter.cpp
        │   ├── generic_stl_monitor.cpp
        │   ├── event_listener.cpp
        │   ├── __pycache__/
        │   ├── __init__.py
        │   └── stl_plotter.py
        ├── CMakeLists.txt
        ├── package.xml
        ├── test/
        ├── package.xml
        ├── setup.cfg
        └── setup.py
```

Multi-Source archetecture:
```text
      stl_monitor/
        ├── README.md
        ├── waypoints/
        │   ├── waypoints_Msquare_CCW.yaml
        │   ├── waypoints_Msquare_CW.yaml
        │   ├── waypoints_Ssquare_CCW.yaml
        │   ├── waypoints_Ssquare_CW.yaml
        │   └── waypoints_track_CCW.yaml  
        ├── formulas/
        │   ├── 2t_formulas.yaml
        │   ├── 2t_formulas.stl
        │   ├── 3t_formulas.yaml
        │   ├── 3t_formulas.stl
        │   ├── 5t_formulas.yaml
        │   └── 5t_formulas.stl
        ├── launch/
        │   ├── 2_turtle.launch.py
        │   ├── 3_turtle.launch.py 
        │   └── 5_turtle.launch.py      
        ├── src/
        │   ├── auto_driver.cpp
        │   ├── manual_driver.cpp    
        │   ├── turtlesim_adapter.cpp
        │   ├── odom_adapter.cpp
        │   ├── generic_stl_monitor.cpp
        │   ├── event_listener.cpp
        |   ├── safety_supervisor.cpp
        │   ├── __pycache__/
        │   ├── __init__.py
        │   └── stl_plotter.py
        ├── CMakeLists.txt
        ├── package.xml
        ├── test/
        ├── package.xml
        ├── setup.cfg
        ├── setup.py
        └── STLRom/
```

Combined Single and Multi-Source archetecture:
```text
      stl_monitor/
        ├── README.md
        ├── waypoints/
        │   ├── waypoints_Msquare_CCW.yaml
        │   ├── waypoints_Msquare_CW.yaml
        │   ├── waypoints_Ssquare_CCW.yaml
        │   ├── waypoints_Ssquare_CW.yaml
        │   └── waypoints_track_CCW.yaml  
        ├── formulas/
        |   ├── 1t_formulas.yaml
        │   ├── 1t_formulas.stl
        │   ├── 2t_formulas.yaml
        │   ├── 2t_formulas.stl
        │   ├── 3t_formulas.yaml
        │   ├── 3t_formulas.stl
        │   ├── 5t_formulas.yaml
        │   └── 5t_formulas.stl
        ├── launch/
        │   ├── 1_turtle.launch.py
        │   ├── 2_turtle.launch.py
        │   ├── 3_turtle.launch.py 
        │   └── 5_turtle.launch.py      
        ├── src/
        │   ├── auto_driver.cpp
        │   ├── manual_driver.cpp    
        │   ├── turtlesim_adapter.cpp
        │   ├── odom_adapter.cpp
        │   ├── generic_stl_monitor.cpp
        │   ├── event_listener.cpp
        |   ├── safety_supervisor.cpp
        │   ├── __pycache__/
        │   ├── __init__.py
        │   └── stl_plotter.py
        ├── CMakeLists.txt
        ├── package.xml
        ├── test/
        ├── package.xml
        ├── setup.cfg
        ├── setup.py
        └── STLRom/
```


```text
ros2_ws/
└── src/
    ├── driver/
    │   ├── waypoints/
    │   │   ├── waypoints_Msquare_CCW.yaml
    │   │   ├── waypoints_Msquare_CW.yaml
    │   │   ├── waypoints_Ssquare_CCW.yaml
    │   │   ├── waypoints_Ssquare_CW.yaml
    │   │   └── waypoints_track_CCW.yaml   
    │   ├── include/
    │   ├── launch/
    │   │   ├── odom_driver.launch.py
    │   │   ├── point_driver.launch.py    
    │   │   └── two_turtle.launch.py
    │   ├── src/
    │   │   ├── odom_driver.cpp
    │   │   ├── point_driver.cpp
    │   │   └── manual_driver.cpp
    │   ├── CMakeLists.txt
    │   └── package.xml
    ├── ros2_stl_eval/
    │   ├── formulas/
    │   │   ├── 1t_formulas.yaml
    │   │   ├── 1t_formulas.stl
    │   │   ├── 2t_formulas.yaml
    │   │   ├── 2t_formulas.stl
    │   │   ├── 3t_formulas.yaml
    │   │   ├── 3t_formulas.stl
    │   │   ├── 5t_formulas.yaml
    │   │   └── 5t_formulas.stl
    │   ├── launch/
    │   │   ├── 1_turtle.launch.py   
    │   │   ├── 2_turtle.launch.py
    │   │   ├── 3_turtle.launch.py 
    │   │   ├── 5_turtle.launch.py      
    │   │   └── 7_turtle.launch.py
    │   ├── src/
    │   │   ├── turtlesim_adapter.cpp
    │   │   ├── odom_adapter.cpp
    │   │   ├── generic_stl_monitor.cpp
    │   │   ├── event_listener.cpp
    │   │   └── safety_supervisor.cpp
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

## Build the STLRom Library
#### Navigate to the STLRom directory and compile the engine from source:
Terminal:
```bash
cd ros2_stl_eval/src/STLRom
mkdir build && cd build
cmake ..
make
```

## Build the ROS 2 Workspace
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

# 2. System Workflow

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
  |                         +------------+                          |
  |                         | STLRom API |                          |
  |                         |   (C++)    |                          |
  |                         +------------+                          |
  |                                |                                |
  |                                v                                |
  |                         /stl_robustness                         |
  |                                |                                |
  |                                v                                |
  |   +-------------+     +----------------+                        |
  |   | STL Plotter |<----| Event Listener |                        |
  |   |   (Python)  |     |      (C++)     |                        |
  |   +-------------+     +----------------+                        |
  |                                |                                |
  ^                                v                                ^
  |                         /stl_verdicts                           |
  |                                |                                |
  |                                v                                |
  |                    +----------------------+                     |
  +---------<----------|   Safety Supervisor  |----------->---------+
/turtle1/speed_scale   | (C++, /turtleN/pose) |  /turtle2/speed_scale                 
/turtle1/avoid_offset  +----------------------+  /turtle2/avoid_offset                 
                                                                    
                           
```
## Basic TurtleSim Directions
#### Spawn the first turtle:
##### Terminal:
```bash
ros2 run turtlesim turtlesim_node
```

#### Spawn another turtle:
##### Terminal:
```bash
ros2 service call /spawn turtlesim/srv/Spawn "{x: 2.0, y: 2.0, theta: 0.0, name: 'turtle2'}"
```
#### Activate Telop-Twist Manual control
##### Terminal:
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r /cmd_vel:=/turtle2/cmd_vel
```

# 3. Driver Files

### point_driver.cpp
Point Driver is a closed-loop geometric waypoint driver that steers a turtlesim robot sequentiallythrough (waypoints_x, waypoints_y) at 50 Hz. Supports manual override, external speed scaling, and lateral pull-over avoidance with direct resumption to the active target waypoint.
      
Parameters: waypoints_x, waypoints_y, max_speed



#### Launch Point Driver
##### Terminal:
```bash
ros2 run driver point_driver --ros-args \
  -p waypoints_x:="[2.0, 8.0, 8.0, 2.0]" \
  -p waypoints_y:="[2.0, 2.0, 8.0, 8.0]" \
  -p max_speed:= 4.0
```
#### For additional turtles 
##### Terminal:
```bash
ros2 run driver point_driver --ros-args \
  -r __node:=point_driver_turtle2 \
  -r /turtle1/pose:=/turtle2/pose \
  -r /turtle1/cmd_vel:=/turtle2/cmd_vel \
  -r /turtle1/speed_scale:=/turtle2/speed_scale \
  -r /turtle1/avoid_offset:=/turtle2/avoid_offset \
  -p waypoints_x:="[2.0, 2.0, 8.0, 8.0]" \
  -p waypoints_y:="[2.0, 8.0, 8.0, 2.0]"
```

### odometry_driver.cpp
Odometry driver is a timed trajectory navigator that recieves a list of X/Y coordinates then calculates linear and angular velocities and durations to move the TurtleSim robot to each of those points. It also supports a manual override that allows another node to take control of the robot. When the manual override is toggled, the location is saved via time spent at that particular velocity. When autonomous driving is toggled, the TurtleSim robot will go back to the point at which manual mode was toggled to continue.

Parameters: waypoints_x, waypoints_y, max_speed

#### Launch Odometry Driver
##### Terminal:
```bash
ros2 run driver odom_driver --ros-args \
  -p waypoints_x:="[2.0, 8.0, 8.0, 2.0]" \
  -p waypoints_y:="[2.0, 2.0, 8.0, 8.0]" \
  -p speed_multiplier:=2.5
```

##### For additional Turtles
##### Terminal:
```bash
ros2 run driver odom_driver --ros-args \
  -r __node:=odom_driver_turtle2 \
  -r /turtle1/pose:=/turtle2/pose \
  -r /turtle1/cmd_vel:=/turtle2/cmd_vel \
  -r /turtle1/speed_scale:=/turtle2/speed_scale \
  -r /turtle1/avoid_offset:=/turtle2/avoid_offset \
  -p waypoints_x:="[2.0, 2.0, 8.0, 8.0]" \
  -p waypoints_y:="[2.0, 8.0, 8.0, 2.0]" \
  -p speed_multiplier:=2.5
```
### manual_driver.cpp - Manual Control 
Manual Driver is a standalone teleoperation node that allows manual control of the robot using W/S/A/D.

#### Launch Manual Driver
##### Terminal:
```bash
ros2 run driver manual_driver
```

#### Launch Manual Driver for turtle2
##### Terminal:
```bash
ros2 run driver manual_driver --ros-args \
 -r /turtle1/cmd_vel:=turtle2/cmd_vel
```
# 4. Waypoints Files
The waypoints file feeds the X/Y waypoints, the max_speed (point_driver.cpp) or speed_multiplier (odom_driver.cpp) to allow easier workspace additions. 

# 5. Adapter Files
### turtlesim_adapter.cpp
Converts turtlesim pose messages published from nav_msg::msg::Odometry to std_msg::msg::Float64MultiArray.

#### Launch Turtlesim Adapter for Turtle1
##### Terminal:
```bash
ros2 run ros2_stl_eval turtlesim_adapter --ros-args \
  -r __node:=turtlesim_adapter_turtle1 \
  -r /turtle1/pose:=/turtle1/pose \
  -r /stl_input:=/turtle1/stl_input
```
#### Launch Turtlesim Adapter for Turtle2
##### Terminal:
```bash
ros2 run ros2_stl_eval turtlesim_adapter --ros-args \
  -r __node:=turtlesim_adapter_turtle2 \
  -r /turtle1/pose:=/turtle2/pose \
  -r /stl_input:=/turtle2/stl_input
```
### odom_adapter.cpp
Converts ROS2 position and velocity messages published from nav_msg::msg::Odometry to std_msg::msg::Float64MultiArray.


#### Launch the Odomotry Adapter for Robot 1
##### Terminal:
```bash
ros2 run driver odom_adapter --ros-args -p odom_topic:=/robot1/odom
```

# 6. Evaluation Files
### generic_stl_monitor.cpp
Generic STL Monitor is a real-time Signal Temporal Logic (STL) runtime monitoring node wrapping the STLRom engine. It takes in time-stamped telemetry vectors, evaluates multiple STL formulas over sliding lookahead windows, logs benchmark latency statistics, and publishes continuous robustness bounds.

Parameters: formula_string, signal_names, formula_name, lookahead_window

#### Launch the Generic STL Monitor for Turtle 1
##### Terminal:
```bash
ros2 run ros2_stl_eval generic_stl_monitor --ros-args \
  -p formula_string:=$'signal x1, y1, v1\nis_moving := v[t] > 0.01, in_bounds := x[t] > 0.5 and x[t] < 10.5 and y[t] > 0.5 and y[t] < 10.5\n,' \
  -p signal_names:="['x1', 'y1', 'v1']" \
  -p phi_names:="['is_moving', 'in_bounds']" \
  -p phi_lookaheads:="[0.0, 0.0]"
```

#### Launch the Generic STL Monitor for Turtle 2
##### Terminal:
```bash
ros2 run ros2_stl_eval generic_stl_monitor --ros-args \
  -p formula_string:=$'signal x1, y1, v1, x2, y2, v2\n 1_is_moving := v1[t] > 0.01, 2_is_moving := v2[t] >0.01, safe_1_2 := (x1[t] - x2[t]) * (x1[t] - x2[t]) + (y1[t] - y2[t]) * (y1[t] - y2[t]) > 2.25\n' \
  -p input_topics.turtle1.topic:="/turtle1/stl_input" \
  -p input_topics.turtle1.signal_names:="['x1', 'y1', 'v1']" \
  -p input_topics.turtle2.topic:="/turtle2/stl_input" \
  -p input_topics.turtle2.signal_names:="['x2', 'y2', 'v2']" \
  -p phi_names:="['1_is_moving', '2_is_moving', 'safe_1_2']" \
  -p phi_lookaheads:="[0.0, 0.0, 0.0]"
```

#### Formula (.stl) and Parameter (.yaml) files
Multiple formulas and parameters can easily be kept track of in the formula and parameters files. STL formulas are kept in .stl formula files while formula parameters (topics, signal names, phi names and lookahead windows) can be kept in .yaml files.

#### Launch the Generic STL Monitor using .stl and .yaml files:
##### Terminal:
```bash
ros2 run ros2_stl_eval generic_stl_monitor --ros-args \
       --params-file src/ros2_stl_eval/formulas/1t_formulas.yaml \
       -p formula_file:=src/ros2_stl_eval/formulas/1t_formulas.stl
```

## Unpacking Files
### event_listener.cpp
The Event Listener receives numerical STLRom robustness results from the STL monitor and converts them into descrete satisfied or violated verdicts. It can be used to select particular formulas from the STLRom input set and publish theri corresponding verdicts for use by downstream logic.

Parameters: metrics_topic, verdicts_topic, phi_names

#### Launch the Event Listener for Turtle 1.
##### Terminal:
```bash
ros2 run ros2_stl_eval event_listener --ros-args \
  -p metrics_topic:=/stl_metrics \
  -p verdicts_topic:=/stl_verdicts \
  -p phi_names:="['is_moving', 'in_bounds', 'is_fast_enough']
```

#### Launch the Event Listener for Two Turtles.
##### Terminal:
```bash
ros2 run ros2_stl_eval event_listener --ros-args \
  -p metrics_topic:=/stl_metrics \
  -p verdicts_topic:=/stl_verdicts \
  -p phi_names:="['1_is_moving', '2_is_moving', 'safe_1_2']"
```
## safety_supervisor.cpp
The Safety Supervisor receives STL verdicts and uses them to coordinate robot behavior when potential collisions or unsafe encounters are detected. It analyzes the turtles’ positions and headings to determine which robot should yield, slow down, pause, or pull over. It then publishes speed and avoidance commands to the individual robots, including cooldown periods to allow safe recovery once the conflict clears.

Parameters:
  verdicts_topic, phi_names, yield_scale, cooldown_sec, avoid_offset, pause_sec, pullover_sec

##### Terminal:
```bash
To launch:
ros2 run ros2_stl_eval safety_supervisor --ros-args \
  -p phi_names:="['safe_1_2', 'safe_1_3', 'safe_2_3']" \
  -p yield_scale:=0.3 \
  -p cooldown_sec:=2.0 \
  -p avoid_offset:=1.0 \
  -p pause_sec:=1.5 \
  -p pullover_sec:=3.5
```

# Visualization Files
### stl_plotter.py
STL Plotter is a real-time visualization node that dynamically builds and updates Matplotlib subplots for each monitored STL formula, graphing discrete satisfaction verdicts (or continuous robustness metrics) over time as data arrives.

```bash
ros2 run ros2_stl_eval_plotter stl_plotter --ros-args \
  -p phi_names:="['1_is_moving', '2_is_moving', 'safe_1_2']"\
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

The launch files will launch multiple nodes without the need to open additional terminal windows. 

## 1 Turtle Launch
1 Turtle tests the end-to-end functionality of single-agent STL monitoring and manual override trajectory recovery through the full system pipeline—from telemetry intake, multi-formula STLRom evaluation to discrete verdict detection and real-time robustness plotting.
##### Terminal:
```bash
ros2 launch ros2_stl_eval 1_turtle.launch.py
```
Launches:
```text
          turtlesim node (Turtle1)
          odom_driver (CCW Big Square)
          manual_driver
          turtlesim_adapter
          generic_stl_monitor ('1t_formulas')
          event_listener ('phi_names': ['in_bounds', 'is_moving', 'is_fast_enough', 'all_nodes'])
          stl_plotter    ('phi_names': ['in_bounds', 'is_moving', 'is_fast_enough', 'all_nodes'])
```
1 Turtle Launch Validates

 **End-to-End Telemetry-to-Plot Pipeline:** Confirms that /turtle1/pose updates flow cleanly through turtlesim_adapter ([t, x, y, v]), generic_stl_monitor (/stl_metrics), event_listener (/stl_verdicts), and stl_plotter.

 **Multi-Formula Evaluation:** Evaluates multiple formulas simultaneously over their configured lookahead windows.

**Controlled Fault Injection:** Allows manual_driver to take over to test intentionally violating formulas.

**Recovery:** Verifies that a recovery path can be built back to its saved circuit progress once manual override is released.

**Monitor Latency & Warmup Behavior:** Validates lookahead warmup gating and measures single-source STLRom evaluation latency (mean, P95, P99) at full pose update rate before scaling to multi-turtle state vectors.

## 2 Turtle Launch
2 Turtle tests multi-agent STL monitoring and asymmetric head-on collision avoidance verifying that two counter-rotating turtles detect impending head-on collisions and take on either pause or pull-over roles via safety_supervisor, and then recover onto their trajectories without human intervention.
```bash
ros2 launch ros2_stl_eval 2_turtle.launch.py
```
Launches:
```text
          turtlesim node (Turtle1)  
                   spawn (Turtle2) 
          odom_driver (Turtle1 CCW Big Square)
          odom_driver (Turtle2 CW Big Square)
          turtlesim_adapter (Turtle1)
          turtlesim_adapter (Turtle2)
          generic_stl_monitor (2t_formulas)
          event_listener ('phi_names': ['safe_1_2'])
          safety_supervisor ('phi_names': ['safe_1_2'])
```
* **Multi-Source Telemetry Synchronization:** Confirms `generic_stl_monitor` gates startup until both `turtlesim_adapter` streams publish, merges `[monitor_t, x1, y1, v1, x2, y2, v2]` in alphabetical order, and evaluates pairwise (`safe_1_2`) in STLRom.

* **Asymmetric Head-On Role Assignment:** Verifies that when `turtle1` (CCW) and `turtle2` (CW) meet nose-to-nose (`heading_dot < -0.85`), `safety_supervisor` assigns `turtle1` (`min(1, 2)`) to pause (`speed_scale = 0.0` for `pause_sec`) while `turtle2` (`max(1, 2)`) pulls over (`avoid_offset` for `pullover_sec`).

* **Wall-Clamped Pull-Over & Left Fallback:** Exercises `build_sidestep_path()` across all four sides of the square, verifying right-hand sidesteps along the arena edges and automatic left-hand fallback whenever `[1.0, 10.0]` wall clamping truncates the maneuver.

* **Encounter Latching, Corner Promotion & Re-Arm Gating:** Validates that `pair_yielder_` prevents role oscillation mid-maneuver, upgrades corner-entry throttles one-way into head-on pull-overs once headings align, and blocks re-triggering until `turtle2` returns to `current_offset == 0.0`.

* **Closed-Loop Recovery & Timing Margin:** Confirms `turtle1` clears the lane before `pullover_sec` expires and `turtle2` executes `build_recovery_path()` back onto the CW square without drifting out of sync[cite: 1, 2, 4, 6].


## 3 Turtle Launch
3 Turtle tests simultaneous multi-pair STL monitoring collision avoidance, combining head-on encounters and overtaking aft/side approaches. 

```bash
ros2 launch ros2_stl_eval 3_turtle.launch.py
```
Launches:
```text
          turtlesim node (Turtle1)  
                   spawn (Turtle2)
                   spawn (Turtle3) 
          odom_driver (Turtle1 CCW Big Square, Spd 1.5)
          odom_driver (Turtle2 CCW Big Square, Spd 1.0)
          odom_driver (Turtle3 CW Big Square, Spd 1.5)
          turtlesim_adapter (Turtle1)
          turtlesim_adapter (Turtle2)
          turtlesim_adapter (Turtle3)
          generic_stl_monitor (3t_formulas)
          event_listener ('phi_names': ['safe_1_2','safe_1_3','safe_2_3'])
          safety_supervisor ('phi_names': ['safe_1_2','safe_1_3','safe_2_3'])
```

Validates:
* **3-Source Telemetry Synchronization & Multi-Pair Evaluation:** Verifies that generic_stl_monitor gates startup until all three adapters publish, builds the 10-element merged state vector [t, x1, y1, v1, x2, y2, v2, x3, y3, v3], and evaluates all three pairwise safety formulas simultaneously.

* **Overtaking & Aim-Based Throttling (safe_1_2):** Because turtle1 (Spd 1.5) and turtle2 (Spd 1.0) both travel CCW on the same square, turtle1 repeatedly catches up from behind; verifies that pick_yielding_turtle(1, 2) selects the trailing turtle (aim_1 > aim_2), throttles turtle1 to yield_scale, and refreshes cooldown_sec while safe_1_2 remains violated.

* **Equal-Speed Head-On Avoidance (safe_1_3):** Verifies that when turtle1 (CCW, 1.5) and turtle3 (CW, 1.5) meet nose-to-nose, turtle1 (min(1, 3)) pauses (speed_scale = 0.0 for pause_sec) while turtle3 (max(1, 3)) executes a wall-clamped pull-over (avoid_offset for pullover_sec) and recovers onto its circuit.

* **Asymmetric-Speed Head-On Avoidance (safe_2_3):** Verifies the same pause/pull-over split when turtle2 (CCW, 1.0) meets turtle3 (CW, 1.5), confirming turtle2 still clears the lane within pullover_sec despite running at a slower cruise speed.

* **Corner-Entry Promotion & Side Approaches:** Exercises non-head-on corner intersections where two turtles approach perpendicular edges (|aim_i - aim_j| <= 0.2 deadband fallback to max(i, j)) as well as one-way promotion from corner throttling to head-on pull-over once headings align (heading_dot < -0.85).

* **Compound 3-Turtle Interactions & Offset Guarding:** Tests chained encounters—such as turtle2 pausing head-on for turtle3 while turtle1 closes in behind turtle2 (triggering safe_1_2 throttling), and current_offset == 0.0 gating preventing turtle3 from being double-commanded if it passes the second CCW turtle while already parked off-track.


## 5 Turtle Launch
5 Turtle tests high-density 5-agent STL monitoring and multi-zone collision avoidance across two concentric counter-rotating square loops, both intersected by a high-speed hourglass track testing the functionality of head-on, aft/side approaches and parallel driving. 

```bash
ros2 launch ros2_stl_eval 5_turtle.launch.py
```
Launches:
```text
          turtlesim node (Turtle1)  
                   spawn (Turtle2)
                   spawn (Turtle3) 
                   spawn (Turtle4)
                   spawn (Turtle5) 
          odom_driver (Turtle1 CCW Big Square, Spd 1.0)
          odom_driver (Turtle2 CCW Big Square, Spd 0.75)
          odom_driver (Turtle3 CW Small Square, Spd 1.0)
          odom_driver (Turtle4 CCW Small Square, Spd 0.75)
          odom_driver (Turtle5 CWW Hourglass Track, Spd 1.25)
          turtlesim_adapter (Turtle1 ... Turtle5)
          generic_stl_monitor (5t_formulas)
          event_listener ('phi_names': ['safe_1_2'...'safe_4_5'])
          safety_supervisor ('phi_names': ['safe_1_2'...'safe_4_5'],
                             'yield_scale': 0.01, 'cooldown_sec': 2.0)
```
Validates:
* **5-Source Synchronization & 10-Pair STL Scaling:** Verifies that generic_stl_monitor holds evaluation through the staggered spawn sequence until all five adapters publish, assembles the 16-element state vector [t, x1, y1, v1, ..., x5, y5, v5], and evaluates all 10 pairwise safety formulas (safe_1_2 through safe_4_5) within real-time latency.

* **Dual Concentric Head-On Loops (safe_1_2 & safe_3_4):** Tests simultaneous independent head-on pause/pull-over resolution on the outer $8\times8$ loop (turtle1 CCW at 1.0 vs. turtle2 CW at 0.75) and the inner $4\times4$ loop (turtle3 CW at 1.0 vs. turtle4 CCW at 0.75), separated by a 2.0-unit radial buffer.

* **45° Cross-Track Oblique Intersections (safe_1_5..safe_4_5):** Because turtle5 (Spd 1.25) cuts diagonally across all four corners of Ssquare and Msquare through (5.5, 5.5), opposing crossings meet at $45^\circ$ (heading_dot ≈ -0.71 > -0.85), exercising aim-based near-stop throttling (yield_scale: 0.01) rather than head-on pull-overs.

* **Wall-Clamped Left-Hand Pull-Over Fallback:** Exercises build_sidestep_path() along turtle5's bottom (y = 1.0, heading east) and top (y = 10.0, heading west) boundary straights, where outward right-hand sidesteps clamp to zero distance at [1.0, 10.0] and force an inward left-hand pull-over.

* **Multi-Turtle Contention & Highest-ID Mover Arbitration:** Verifies that turtle5 (max(i, 5)) consistently takes the pull-over role in head-on encounters with any inner- or outer-loop turtle while current_offset == 0.0 gating prevents double-commanding turtle5 if a second turtle passes while it is parked off-track. 

### Two Geometric Behaviors to Watch in This Layout
* **0.5-unit parallel lane spacing on the top and bottom edges:** `turtle5`'s horizontal legs run along `y = 1.0` and `y = 10.0`, only `0.5` units outside `Msquare`'s `y = 1.5` and `y = 9.5` edges (`turtle1` and `turtle2`)[cite: 8, 9, 12]. If your `5t_formulas.stl` safety distance threshold is larger than `0.5` units (such as `1.0` or `1.5`), `safe_1_5` and `safe_2_5` will trigger when turtles pass on adjacent horizontal lanes even without sharing the same line.

* **Drop-in `point_driver` A/B testing:** `5_turtle.launch.py` already includes pre-remapped `point_driver` definitions (`max_speed` `4.0`–`8.0`) right below the active `odom_driver` block, letting you compare open-loop tick trajectory recovery against closed-loop geometric waypoint steering under identical 5-turtle traffic[cite: 7].

=============================================================================================
# Benchmark Testing

Quick test:
```bash
source install/setup.bash
python3 cpp_single_benchmark_runner.py \
  --formula-file ../formulas/formulas.stl \
  --signals "x,y,v" \
  --quick
```

```bash
python3 cpp_decentralized_benchmark_runner.py \
  --formula-file ../formulas/formulas.stl \
  --signals "x,y,v" \
  --quick
```

Full Test:
```bash
source install/setup.bash
python3 cpp_single_benchmark_runner.py \
  --formula-file ../formulas/formulas.stl \
  --signals "x,y,v" 
```

```bash
python3 cpp_decentralized_benchmark_runner.py \
  --formula-file ../formulas/formulas.stl \
  --signals "x,y,v"
```

```bash
    python3 cpp_centralized_benchmark_runner.py \
        --formula-file ../formulas/formulas.stl

#### Plotting the results
```bash
    python3 plot_benchmarks.py \
    --py-single ./benchmark_results/py_benchmark.csv \
    --cpp-single ./benchmark_results/cpp_benchmark.csv \
    --cpp-dec ./benchmark_results/cpp_decentralized_benchmark.csv \
    --cpp-cent ./benchmark_results/cpp_centralized_benchmark.csv \
    --out-dir benchmark_plots
```
=============================================================================================
## Create3 iRobot Direcitons


Manual Driver
```bash
ros2 run driver manual_driver --ros-args \
 -r /turtle1/cmd_vel:=robot1/cmd_vel
```
=============================================================================================