# 2D LiDAR-Based Autonomous Navigation of a Differential Drive Robot

## 📌 1. Overview

This repository implements autonomous navigation of a differential drive mobile robot using **ROS 2 Humble**. The project leverages a **2D LiDAR (Slamtec RPLIDAR A1)** for simultaneous localization and mapping (SLAM) and **Navigation2 (Nav2)** for path planning, obstacle avoidance, and autonomous navigation. Additionally, it integrates a standard camera and depth camera for visual SLAM, computer vision, and IMU and wheel encoder for sensor fusion. The project is fully validated in both **Gazebo simulation** and on a **real-world hardware platform**. 
#### Project Features:
✅ ROS2 Humble-based differential drive robot simulation.  
✅ URDF/Xacro robot description.  
✅ 2D LiDAR integration, IMU, Camera and Depth Camera integration.  
✅ SLAM using SLAM Toolbox.  
✅ Autonomous navigation using Navigation2.  
✅ Obstacle avoidance, and object detection.  
✅ Gazebo Fortress simulation.  
✅ Real robot implementation.  
	
---

## 🧠 2. Software Stack

### 2.1. Software Requirements

 <img src="https://img.shields.io/badge/Ubuntu-22.04-E95420?style=for-the-badge&logo=ubuntu&logoColor=white" /> <img src="https://img.shields.io/badge/ROS2-Humble-22314E?style=for-the-badge&logo=ros&logoColor=white" />
 <img src="https://img.shields.io/badge/Gazebo-Fortress-FF6C00?style=for-the-badge&logo=gazebo&logoColor=white" />
 <img src="https://img.shields.io/badge/RViz2-Visualization-22314E?style=for-the-badge&logo=ros&logoColor=white" />
 <img src="https://img.shields.io/badge/Nav2-Navigation-22314E?style=for-the-badge&logo=ros&logoColor=white" />
  <img src="https://img.shields.io/badge/SLAM_Toolbox-Mapping-22314E?style=for-the-badge&logo=ros&logoColor=white" />
 <img src="https://img.shields.io/badge/Arduino-IDE-00979D?style=for-the-badge&logo=arduino&logoColor=white" />

---

### ⚙️ 2.2. Installation
1. Open terminal and Install the required tools:
```bash
sudo apt update
sudo apt install git python3-colcon-common-extensions python3-rosdep
```
2. Make sure `ROS2 Humble` and `Gazebo Fortress (Ignition)` are installed.
3. Clone the repository
Create workspace 
```bash
mdkir -p ~/diff_ws/src
cd ~/diff_ws/src
```
clone the repository
```bash
git clone https://github.com/eyasuder/diff_drive_robot.git
```
4. Install package dependecies:
```bash
cd ~/diff_ws
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```
5. Build the workspace:
Source ROS2 Humble:
```bash
source /opt/ros/humble/setup.bash
```
Then build and source it:
```bash
colcon build --symlink-install
source ~/diff_ws/install/setup.bash
```

---

### 🚀 2.3. Quick Start
1. Launch the project:
```bash
ros2 launch diff_drive_robot sim.launch.py
```
2. Launch SLAM `online_async_launch.py` and provide the path to `slam parameter file` and set `use_sim_time` to `true`:
```bash
ros2 launch diff_drive_robot online_async_launch.py slam_params_file:=./src/diff_drive_robot/config/mapper_params_online_async.yaml use_sim_time:=true
```
3. Open another terminal and source it, and launch joystick controller launch file for remote control:
```bash
ros2 launch diff_drive_robot joystick_controller.launch.py
```
4. Create map and save it:
```bash
ros2 run nav2_map_server map_saver_cli -f map_name
```
The following steps are for robot localization and autonomous navigation using the created map.

5. Launch AMCL (Adaptive Monte Carlo Localization) and provide the path to the save map and set `use_sim_time` to `true`:
```bash
ros2 launch diff_drive_robot localization_launch.py map:=./path/to/saved/map use_sim_time:=true
```
6.  Launch Nav2 `navigation_launch.py` and set `use_sim_time` and `map_subscribe_transient_local` to `true`:
```bash
ros2 launch diff_drive_robot navigation_launch.py use_sim_time:=true map_subscribe_transient_local:=true
```
---
## 3. Simulation Results

### 3.1. Simulation Environment and Mapping
#### 3.1.1. Warehouse simulation Environmment
- An industrial warehouse style simulation environment developed using `Gazebo Fortress (Gazebo Sim 6.18.0)` is used and the environment is described using `SDF 1.9` with `ode` physics engine.
- The warehouse has `20 x 18 x 2 m` dimension, maximum physics step size `0.001 s`, real-time update rate of `1000`, and configured real-time factor of `1.0`.
<div align="center">
  <img width="800" height="700" alt="warehouse_layout" src="https://github.com/user-attachments/assets/cdd36b04-3b31-405e-9430-fc147dd1dfc1" alt="Warehouse Layout">
  <br>
  <b>Warehouse Layout</b><br>
  <sub>20 x 18 m, top view</sub>
</div>

---

#### 🗺️ 3.1.2. Mapping 
- The warehouse environment is mapped using **SLAM Toolbox** with a **2D LiDAR** sensor.
- A **2D LiDAR** scans publishes a laser scan on `/scan` topic, wheel odometry estimates robot motion, andd **TF** transformation relates the LiDAR, robot, and odometry frames.
- The SLAM Toolbox mode is set in **asynchronous mapping mode**.
- The resulting occupancy-grid map is used for autonomous navigation using **Nav2**.

<table>
<tr>
  <td align="center">
    <video src="https://github.com/user-attachments/assets/65a6b1de-f617-4eb3-858c-8ef67cffd616" width="100%" ></video>
    <b>Robot spawning on Gazebo using remote control </b>
  </td>
 <td align= "center">
     <video src="https://github.com/user-attachments/assets/580e0ca2-678e-4353-bd84-cc9e1e6baa6f" width="100%" ></video>
     <b> Robot spawning on Rviz using remote control</b>
  </td>
</tr>
	
<tr>
   <td align="center">
     <video src="https://github.com/user-attachments/assets/280327ed-5290-4da8-bb4b-ab88d4bcd8b2" width="100%" ></video>
     <b>Warehouse Mapping</b>
   </td>
   <td align="center">
     <img src="./src/diff_drive_robot/Files/images/simulation_images/Map.png"" width="500" height="500">
     <b>Occupancy grid map</b>
   </td>
</tr>
</table>


---

### 🧭 3.2. Autonomous Navigation
Five progressive experiments are conducted starting from basic path tracking and advancing toward complex navigation scenarios.
#### 3.2.1. Primary objective:
- Tracking global paths accurately.
- Complete navigation waypoints successfuly.
- Traverse narrow corridors and tight doorways.
- Avoid static and dynamic obstacles.
- Recover from navigation failures.
  
#### 3.2.2. Navigation Architecture
The navigation system consists of the following main components:

| Component | Responsibility | Key Topics |
| :--- | :--- | :--- |
| **Map Server** | Provides the static environment map | `/map` (publishes occupancy grid) |
| **AMCL** | Estimates the robot's position and orientation | Subscribes: `/scan`, `/tf`, `/tf_static`<br>Publishes: `/amcl_pose`, `/tf` (`map -> odom`) |
| **Global Costmap** | Represents the global environment and obstacles | Subscribes: `/map`, `/scan`, `/tf`<br>Publishes: `/global_costmap/costmap`, `/global_costmap/costmap_updates` |
| **A\* Global Planner** | Computes a collision-free global path | Subscribes: `/global_costmap/costmap`<br>Publishes: `/plan` |
| **Behavior Tree Navigator** | Coordinates planning, control, and recovery behaviors | Action: `/navigate_to_pose`<br>Subscribes: `/diff_cont/odom`, `/tf` |
| **Local Costmap** | Maintains the robot's local obstacle representation | Subscribes: `/scan`, `/tf` (`odom -> base_link`)<br>Publishes: `/local_costmap/costmap`, `/local_costmap/costmap_updates` |
| **MPPI Local Controller** | Generates optimized velocity commands using sampled trajectories | Subscribes: `/plan`, `/local_costmap/costmap`, `/diff_cont/odom`<br>Publishes: `/local_plan`, controller velocity output |
| **Velocity Smoother** | Limits velocity and acceleration changes | Subscribes: controller output, `/diff_cont/odom`<br>Publishes: `/cmd_vel` (or smoothed velocity topic) |
| **Differential Drive Controller** | Converts velocity commands into wheel commands and publishes odometry | Subscribes: `/cmd_vel` (or remapped command topic)<br>Publishes: `/diff_cont/odom`, `/tf` (`odom -> base_link`) |

#### 3.2.3. Navigation Configuration and Parameter Setup
For the purpose of reproducibility, a consistent Nav2 configuration and paramter setting are used across all experiments. `Grid-based A*` and `model predictive path integral (MPPI)` are used as global and local planners, respectively. Some of the configuration and parameter settings are given below. The entire `Nav2` parameter file setup are found [`Nav2_params.yaml`](https://github.com/eyasuder/diff_drive_robot/blob/master/src/diff_drive_robot/config/nav2_params.yaml).

#### 3.2.3.1. A\* Global Planner & Global Costmap Parameters

| Parameter | Configured Value | Purpose |
| :--- | :--- | :--- |
| `planner_plugins` / `GridBased.plugin` | `nav2_navfn_planner/NavfnPlanner` | Implements global path search on the costmap grid |
| `GridBased.use_astar` | `true` | Enables A\* search over the grid |
| `GridBased.tolerance` | `0.5` | Goal search tolerance when exact goal cell is blocked |
| `GridBased.allow_unknown` | `true` | Allows planning through unknown costmap cells |
| `expected_planner_frequency` | `20.0` Hz | Target global planning loop rate |
| `resolution` / `footprint` | `0.05` m; `[[0.20, 0.11], [0.20, -0.11], [-0.065, -0.11], [-0.065, 0.11]]` | Global costmap grid cell size and robot geometry used for path clearance |
| `obstacle_layer` / `inflation_layer` | `inflation_radius: 0.25`, `cost_scaling_factor: 3.0`, `/scan` | Marks obstacles and inflates costs around hazards |

#### 3.2.3.2. MPPI Local Controller Parameters

| Parameter | Configured Value | Purpose |
| --- | --- | --- |
| `plugin` | `nav2_mppi_controller::MPPIController` | Selects MPPI as the local trajectory controller |
| `motion_model` | `"DiffDrive"` | Models differential drive kinematics for trajectory rollouts |
| `batch_size` | `2000` | Number of candidate control sequences sampled per cycle |
| `time_steps` | `36` | Number of prediction steps per rollout |
| `model_dt` | `0.05` s | Time step duration between rollout states |
| `vx_max`, `vx_min` | `0.5`, `0.0` m/s | Maximum forward and minimum linear X velocity limits |
| `vy_max` | `0.0` m/s | Maximum lateral velocity (zero for differential drive) |
| `wz_max` | `1.9` rad/s | Maximum angular Z yaw rate limit |
| `vx_std`, `vy_std`, `wz_std` | `0.2`, `0.0`, `1.0` | Sampling noise standard deviation for linear and angular controls |
| `temperature` | `0.25` | Controls cost-to-weight sharpness when averaging rollouts |
| `gamma` | `0.015` | Discount factor applied to trajectory costs over the horizon |

---
### 3.2.4. Navigation Experiment
#### 3.2.4.1. Straight-Line Tracking and Goal convergence
- The objective is to evaluate path tracking, and final orientation alignment.
- To keep consistency across multiple test trials, the initial pose is sent via `/initialpose` action instead of using rviz2 `pose estimate` tool:
  ```bash
  ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped "{header: {frame_id: 'map'}, pose: {pose: {position: {x: 0.264307, y: -0.00490808, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: -0.0163798, w: 0.999866}}, covariance: [0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0685]}}
  ```
- The `goal pose` is published as well via :
```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{
  pose: {
    header: {frame_id: 'map'},
    pose: {
      position: {x: -9.0, y: -0.5, z: 0.0},
      orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
    }
  }
}" --feedback
```


<table>
<tr>
<td align="center">
<img src="https://github.com/user-attachments/assets/dbc460bd-654b-44d0-85ac-031345445a2b" " width="600" height="600">
<b>Global cost map</b><br>
<td align="center">
<video src="https://github.com/user-attachments/assets/862e8930-c6b5-43fb-83f9-56a34aa55049" width="200" height="200" controls></video>
</td>
</td>
</tr>
</table>


### Performance metrics
| Navigation Experiment | Start → Goal (m, deg) | XY / Angle Tolerance | Number of Test Run | Final Goal Pose Error | Navigation Time | Navigation Status | Recoveries |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| Straight-line | `(0.2643, -0.0049, -1.877°)` → `(9.0, -0.5, 0.0°)` | `0.20 m, 0.25 rad`) | 2 | `≤ 0.2133 m / ≤ 0.2547 rad` | ≤ 18.70 s | ✅ Succeeded | 0 |

---

#### 3.2.4.2. Waypoints Tracking Experiment
- The robot is required to track multiple navigation waypoints. The navigation waypoints are summarized as follows: 

| Waypoint | X (m) | Y (m) | Yaw (rad) | Yaw (degrees) |
|:--------:|------:|------:|----------:|--------------:|
| 1 | 0.457978 | -7.73595 | -1.31703 | -75.45° |
| 2 | 6.57664 | 5.09924 | -0.02909 | -1.67° |
| 3 | -3.63189 | 6.78216 | 2.65315 | 152.05° |
| 4 | -5.86112 | -3.89665 | 3.10719 | 178.08° |

- The **Navigation order:** Waypoint 1 → Waypoint 2 → Waypoint 3 → Waypoint 4.
- The navigation waypoints are sent via `/navigate_through_poses` action command.

<table>
<tr>
<td align="center">
<img src="https://github.com/user-attachments/assets/47863c57-a7ba-4088-909d-ccce948c3bfa" " width="900" height="800">
<sub>Warehouse with waypoints marked by sphereical beacons</sub>
<td align="center">
<video src="https://github.com/user-attachments/assets/965895fb-9cd5-43f6-82e9-87f184d92eef" width="200" height="200" controls></video>
</td>
</td>
</tr>
</table>

### Performance metrics
| Navigation Experiment | Start → Goal (m, deg) | XY / Angle Tolerance | Number of Test Run | Final Goal Pose Error | Navigation Time | Navigation Status | Recoveries |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| Waypoint | |  | 3 |  |  | ✅ Succeeded | 0 |

#### 3.2.4.2. Obstacle avoidance Experiment

<table>
<tr>
<td align="center">
<img width="500" height="300" alt="Dynamic_environment_sim" src="https://github.com/user-attachments/assets/8dc8ff67-4cd5-430c-bcd5-f25d07fa9843" />
<sub>Dynamic simulation environment</sub>
<td align="center">
<video src="https://github.com/user-attachments/assets/1fc9733e-17c1-4803-a747-ce1a89230d49" width="200" height="200" controls></video>
</td>
</td>
</tr>
</table>

---

## 4. Real Robot Experiment 

### 🛠 4.1. Hardware Components

|Roll No.|           Component                |                 Image                                                                   |      Description   |
|--------|------------------------------------|-----------------------------------------------------------------------------------------|--------------------|
|    1   | Raspberry Pi 4                     | <img width="250" height="150" alt="Raspberry_pi_4" src="./src/diff_drive_robot/Files/images/hardware_components/Raspberry_pi_4.png" />| Main onboard computer |
|    2   | Arduino Mega 2560                  |  <img width="250" height="150" alt="Arduino_mega_2560" src="./src/diff_drive_robot/Files/images/hardware_components/Arduino_mega_2560.png" />| Low-level motor controller |
|    3   | 2D LiDAR                           |  <img width="250" height="200" alt="Rplidar_a1" src="./src/diff_drive_robot/Files/images/hardware_components/Rplidar_a1.png" />| Environment perception |
|    4   | L298N Motor Driver                 | <img width="250" height="150" alt="L298N_motor_driver" src="./src/diff_drive_robot/Files/images/hardware_components/L298N_motor_driver.png" />| DC motors controls |
|    5   | DC Geared Motors (with encoders)   | <img width="250" height="150" alt="Encoder_DC_motor" src="./src/diff_drive_robot/Files/images/hardware_components/Encoder_DC_motor.png" />| Two 12V 130rpm geared dc motors |
|    6   | Caster Wheel                       | <img width="100" height="100" alt="Castor_wheel" src="./src/diff_drive_robot/Files/images/hardware_components/Castor_wheel.png" /> | Robot support |
|    7   | 3S LiPo Battery                    | <img width="250" height="150" alt="Lipo_battery" src="./src/diff_drive_robot/Files/images/hardware_components/Lipo_battery.png" />| 5000 mAh 11.1v 3S Lipo battery for powering the robot |
|    8   | DC-DC Buck Converter               | <img width="250" height="250" alt="DC_to_DC_converter" src="./src/diff_drive_robot/Files/images/hardware_components/DC_to_DC_converter.png" />| High-power step-down XL4015 5A 75W variable DC converter 5v supply for electronics |
|    9   | Robot Chassis                      |                                                                                         | - |
|    10   |Gamepad controller                  | <img width="250" height="200" alt="Remote_controller" src="./src/diff_drive_robot/Files/images/hardware_components/Remote_controller.png" />| Xbox Microsoft 4th generation wireless controller for remote control |

---

### 4.2. Differential Drive Robot Hardware Platform

<!-- <table>
<tr>
<td align="center">
<b></b><br>
<img width="400" height="400" alt="Wiring_diagram" src="./src/diff_drive_robot/Files/images/hardware_components/Diff_robot_right.jpg" />
<img width="400" height="400" alt="Wiring_diagram" src="./src/diff_drive_robot/Files/images//hardware_components/Diff_robot_left.jpg" />
</td>
<td align="center">
<img width="400" height="400" alt="Wiring_diagram" src="./src/diff_drive_robot/Files/images//hardware_components/Diff_robot_back.jpg" />
<video src="https://github.com/user-attachments/assets/5a1af23a-5dcf-43fd-aae2-492f7fd122ab" width="200" height="200" controls></video>
</td>
</tr>
</table>-->

<table>
<tr>
<td align="center">
<b></b><br>
<img width="800" height="600" alt="Wiring_diagram" src="./src/diff_drive_robot/Files/images//hardware_components/Diff_robot_back.jpg" />
<td align="center">
<video src="https://github.com/user-attachments/assets/0c4dd308-184a-4c3b-8323-fc9707faef78" width="200" height="200" controls></video>
</td>
</tr>
</table>

---
### 4.3. Encoder Driver and Motor Driver Modification
This section describes the modification made to `encoder_driver` and `ROSArduinoBridge` sections of the [`ROSArduinoBridge`]( https://github.com/joshnewans/ros_arduino_bridge.git) repository to ensure compatibility  with Arduino Mega 2560. The original repository used Arduino Uno board, so modifications were made to adapt the motor and encoder driver to the Mega 2560.
- Download motor control code from [`ROSArduinoBridge`]( https://github.com/joshnewans/ros_arduino_bridge.git) repository.
- Modify the Interrupt routine encoder reading (`encoder_driver`) of `ROSArduinoBridge`:
  
  I. Interrupt routine for LEFT and RIGHT encoder, taking care of actual counting:
  ```bash
  ISR (PCINT2_vect){
   static uint8_t left_enc_last=0;
   static uint8_t right_enc_last=0;
   uint8_t port_pink = PINK;
  
   // Left motor encoder reading
   left_enc_last <<=2; //shift previous state two places
   left_enc_last |= (port_pink & 0x03); //read the current state
   left_enc_pos += ENC_STATES[(left_enc_last & 0x0f)];

   // Right motor encoder reading
   right_enc_last <<=2; //shift previous state two places
   right_enc_last |= (port_pink & 0x0C) >> 2; //read the current state into lowest 2 bits
   right_enc_pos += ENC_STATES[(right_enc_last & 0x0f)];
  }
  
  ```
  II. Also, modify the following in the `ROSArduinoBridge` serial communication section:
  
  ```bash
  // Initialize the motor controller if 
  #ifdef USE_BASE
  #ifdef ARDUINO_ENC_COUNTER
    //Configure the encoder channel pins as inputs
	DDRK &= ~(1<<LEFT_ENC_PIN_A);
	DDRK &= ~(1<<LEFT_ENC_PIN_B);
	DDRK &= ~(1<<RIGHT_ENC_PIN_A);
	DDRK &= ~(1<<RIGHT_ENC_PIN_B);
		
	//enable internal pull up resistors
	PORTK |= (1<<LEFT_ENC_PIN_A);
	PORTK |= (1<<LEFT_ENC_PIN_B);
	PORTK |= (1<<RIGHT_ENC_PIN_A);
	PORTK |= (1<<RIGHT_ENC_PIN_B);
	
	//  Unmask the pin-change interrupt for each encoder channel, so that any
	//  edge (rising or falling) on A or B triggers the PCINT2 ISR.
	PCMSK2 |= (1 << LEFT_ENC_PIN_A)  | (1 << LEFT_ENC_PIN_B);   // left encoder
	PCMSK2 |= (1 << RIGHT_ENC_PIN_A) | (1 << RIGHT_ENC_PIN_B);  // right encoder

  //Enable the PCINT2 interrupt group (PCINT16-23)
  PCICR |= (1 << PCIE2);
  #endif
  initMotorController();  // Set up motor driver pins and PWM
  resetPID();             // Zero PID state (targets, integrals, previous errors)
  #endif
  
  ```

- Port K port register pins (which are pin A8 to A15) of Arduino mega2560 are used for interrupt routine.
- Modify `encoder_driver.h` and `motor_driver.h` sections according to the following wiring diagram:

- **Wiring between  DC motor encoder terminals and Arduino Mega2560**

| DC Motor Encoder | Arduino Mega2560 | Description |
|---|---|---|
| Positive terminal | 3V pin | left motor encoder 3.3v power supply |
| Negative terminal | GND pin | left motor encoder ground |
| Phase A | Pin A8 | Left motor quadrature encoder signal a |
| Phase B | Pin A9 | Left motor quadrature encoder signal b |
| Phase A | Pin A11 | Right motor quadrature encoder signal a |
| Phase B | Pin A10 | Right motor quadrature encoder signal b |
| Positive terminal | 3V pin | Right motor encoder 3.3v power supply |
| Negative terminal | GND pin | Right motor encoder ground |

- **Wiring between L298N motor driver and DC motor power supply**

| DC Motor Terminal | L298N Output Port | Description |
|---|---|---|
| Positive terminal | OUT2 | Left Drive Motor (Terminal A) |
| Negative terminal | OUT1 | Left Drive Motor (Terminal B) |
| Positive terminal | OUT3 | Right Drive Motor (Terminal A) |
| Negative terminal | OUT4 | Right Drive Motor (Terminal B) |

- **Wiring between L298N motor driver and Arduino Mega2560**

| L298N Motor Driver | Arduino Mega2560 | Description |
|---|---|---|
| IN1 | Pin D9 | Left motor forward / reverse control (Direction A) |
| IN2 | Pin D5 | Left motor reverse / forward control (Direction B) |
| ENA | Pin D12 | Left motor PWM speed & enable control |
| IN3 | Pin D10 | Right motor forward / reverse control (Direction A) |
| IN4 | Pin D6 | Right motor reverse / rorward control (Direction B) |
| ENB | Pin A13 | Right motor PWM speed & enable control |

- The modified version for this project can be found [`here`]( https://github.com/eyasuder/ros_arduino_bridge)

---
### 4.4. Motor Experiment
This is to determined the encoder counts per revolution (CPR) of the dc motor and ensure that the encoder reading are persistent with their corresponding motors.  
- Upload [`ROSArduinoBridge`]( https://github.com/eyasuder/ros_arduino_bridge) to Arduino mega2560.
- Clone `serial motor demo` from https://github.com/joshnewans/serial_motor_demo.
- Install python pySerial using `sudo apt update && sudo apt install python3-serial` .
- Run `python3 -m serial.tools.miniterm /dev/tty* $baudrate` (set serial device path and baud-rate) to test both open loop and closed loop control.
- For closed loop control, experimental encoder revolution per count is approximately 1975 for GJA25-375 endoder dc motor.

<table>
<tr>
  <td align="center">
     <img width="600" height="600" src="./src/diff_drive_robot/Files/images/simulation_images/Wiring_diagram.png"/><br>
     <b>Wiring</b><br>
  </td>
  <td align= "center">
     <img src="./src/diff_drive_robot/Files/images/simulation_images/motor_wiring_demo.jpeg" width="600" height="600">
	 <b>Wiring demo</b>
  </td>
</tr>
	
<tr>
   <td align="center">
     <video src="https://github.com/user-attachments/assets/19398011-af18-4047-8f3f-b6f6d7177571" width="30%" controls></video>
     <b>Motor Experiment Demo</b>
   </td>
   <td align="center">
    <img width="550" height="600" alt="ROS_Arduino" src="https://github.com/user-attachments/assets/f36cc306-e795-43fa-8bd7-49df767a8932" />
     <b>ROS to Motor Communication Layer</b>
   </td>
</tr>
</table>

---

### 4.5. Indoor Mapping using SLAM toolbox
<table>
<tr>
<td align="center">
<video src="https://github.com/user-attachments/assets/c9f206b4-4b04-4274-a6d6-8404f87407d6" width="200" height="300" controls></video>
</td>
	
<td align="center">
<b>Map</b><br>
<img src="./src/diff_drive_robot/Files/images/simulation_images/Room_mapping.png"" width="600" height="600">
</td>
</tr>
</table>

---
### 4.6. Autonomous navigation using Nav2

<table>
<tr>
<td align="center">
<video src="https://github.com/user-attachments/assets/0adb078e-eddb-4591-8b14-67df9b7cd595" width="200" height="200" controls></video>
</td>

<td align="center">
<video src="https://github.com/user-attachments/assets/7e6ebb20-3414-49c0-9dde-ae4a87fb753e" width="200" height="200" controls></video>
</td>
</tr>
</table>

---
## To Do
- EKF-based Sensor Fusion (Wheel encoder and IMU for Odometry correction).

## 5. Repository Structure

```
src
    ├── bno08x-ros2-driver
    ├── diffdrive_arduino
    ├── diff_drive_robot
    │   ├── CMakeLists.txt
    │   ├── config
    │   │   ├── controller.yaml
    │   │   ├── diff_robot_slam.config.rviz
    │   │   ├── ekf.yaml
    │   │   ├── gz_bridge.yaml
    │   │   ├── joystick.yaml
    │   │   ├── lidar_scan.rviz
    │   │   ├── mapper_params_online_async.yaml
    │   │   ├── nav2_params.yaml
    │   │   ├── robot_drive.rviz
    │   │   ├── robot.rviz
    │   │   ├── slam_mapping.rviz
    │   │   ├── slam.rviz
    │   │   └── twist_mux.yaml
    │   ├── Files
    │   │   ├── images
    │   │   └── videos
    │   ├── .gitignore
    │   ├── launch
    │   │   ├── ekf.launch.py
    │   │   ├── joystick_controller.launch.py
    │   │   ├── localization_launch.py
    │   │   ├── my_launch.py
    │   │   ├── navigation_launch.py
    │   │   ├── online_async_launch.py
    │   │   ├── rplidar.launch.py
    │   │   └── sim.launch.py
    │   ├── package.xml
    │   ├── README.md
    │   ├── robot_urdf_description
    │   │   ├── camera_sensor.xacro
    │   │   ├── depth_camera.xacro
    │   │   ├── gazebo_control.xacro
    │   │   ├── imu.xacro
    │   │   ├── inertia.xacro
    │   │   ├── lidar_sensor.xacro
    │   │   ├── robot_description.xacro
    │   │   ├── robot_main_urdf.xacro
    │   │   ├── ros2_control.xacro
    │   │   └── wheel_macro.xacro
    │   └── worlds
    │       ├── demo_world_fortress.sdf
    │       ├── empty.world
    │       ├── gazebo_lidarSensor2
    │       ├── gazebo_lidarSensor.world
    │       ├── laser.world
    │       ├── obstacle
    │       ├── wall_obstacle.world
    │       ├── ware1_sample.sdf
    │       ├── warehouse_world.sdf
    │       └── ware_sample.sdf    
    └── serial_motor_demo

```

## 6. Future works

- Custom Motion planning and controller implementation. 
- Computer vision.
- Design using CAD software and scale it for mobile manipulations.

---
## 7. Acknowledgement
- [Articulated Robotics](https://articulatedrobotics.xyz/) by Josh Newans.
- [ROS2](https://www.ros.org/) - Robot Operating System 2.
- [ros2_control](https://control.ros.org/rolling/index.html) - Robot hardware and controller framework.
- [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) - 2D SLAM Implementation.
- [Nav2](https://docs.nav2.org/rolling/)- Autonomous navigation framework


### Author
Eyasu Derbew
