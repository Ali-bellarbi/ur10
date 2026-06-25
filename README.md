# Catheterbot UR10e ROS 2 Control System

[![ROS 2](https://img.shields.io/badge/ROS_2-Humble-3498db.svg)](https://docs.ros.org/en/humble/)
[![Robot](https://img.shields.io/badge/Robot-UR10e-blue.svg)](https://www.universal-robots.com/products/ur10-robot/)
[![License](https://img.shields.io/badge/License-MIT-green.svg)](https://opensource.org/licenses/MIT)

A complete digital twin and custom control architecture for a Universal Robots UR10e arm equipped with a custom **11.5kg magnetic actuation coil**, designed for medical catheter navigation.

## 📖 Overview

Standard UR10e controllers are insufficient for this project because the end-effector is extremely heavy, elongated (27.1cm), and operates in a highly constrained environment (directly above a glass operating table and a medical phantom).

This repository provides a highly accurate ROS 2 (Humble) simulation and real-time control interface. It introduces:
1. A custom kinematic and dynamic URDF model.
2. Strict environmental collision boundaries mapped to the physical lab space.
3. A Precision TCP Planner GUI that integrates directly with RViz and MoveIt 2.

---

## 🛠️ Hardware Setup

* **Robot:** Universal Robots UR10e
* **End-Effector:** Custom Electromagnetic Coil Assembly
  * **Weight:** 11.5 kg (0.5kg Plate + 7.5kg Copper Winding + Iron Cores + Aluminum Frame)
  * **Length:** 27.1 cm from the robot flange (`tool0`)
* **Environment:** Glass table located 49cm in front of the robot base, equipped with a 20cm tall medical phantom.

---

## 🚀 Installation & Setup

These instructions will guide you through setting up this repository from scratch on a new machine.

### Prerequisites
* **OS:** Ubuntu 22.04 LTS
* **ROS 2:** Humble Hawksbill
* **MoveIt 2:** `sudo apt install ros-humble-moveit`
* **UR Drivers:** Official Universal Robots ROS 2 packages (`ur_robot_driver`, `ur_simulation_gazebo`)

### 1. Create a Workspace & Clone
Open a terminal and create a new ROS 2 workspace (or use your existing one):
```bash
mkdir -p ~/ur_ws/src
cd ~/ur_ws/src
git clone [https://github.com/Ali-bellarbi/ur10.git](https://github.com/Ali-bellarbi/ur10.git) ur10e_simulation
```
### 2. Install Dependencies
```bash
cd ~/ur_ws
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```
### 3. Build the Package
```bash
colcon build --symlink-install
source install/setup.bash
```
## 🖥️ Launch Instructions
To boot up the complete Catheterbot Command Center, you will need three separate terminal windows. Remember to source your workspace (source install/setup.bash) in each terminal.
### Terminal 1: Launch the Physical Simulation (Gazebo)
Starts the Gazebo physics engine with the custom Catheterbot URDF, accurately simulating the 11.5kg payload inertia.
```bash
ros2 launch ur_simulation_gazebo ur_sim_control.launch.py \
  ur_type:=ur10e \
  description_package:=ur10e_simulation \
  description_file:=ur10e_with_coil.urdf.xacro
```
### Terminal 2: Launch the Brain (MoveIt 2 & RViz)
Starts the trajectory planner and 3D visualization. Wait for Gazebo to fully load before running this.
```bash
ros2 launch ur_simulation_gazebo ur_sim_control.launch.py \
  ur_type:=ur10e \
  description_package:=ur10e_simulation \
  description_file:=ur10e_with_coil.urdf.xacro
```
### Terminal 3: Launch Safety Boundaries and GUI
Injects the table constraints and opens the precision control dashboard.
```bash
# 1. Apply the restriction zone (Invisible forcefield around the table)
python3 src/ur10e_simulation/phantom_workspace.py
# 2. Launch the visual precision planner GUI
python3 src/ur10e_simulation/planner_gui.py
```
## 🎯 Using the Precision Planner
#### 1. To move the robot safely using the custom Tkinter GUI:
* **Enable the Target in RViz:** 

  * **In RViz, click Add (bottom left).** 
  * **Go to the By topic tab.**
  * * **Select /catheterbot_target/update -> InteractiveMarkers -> OK.**

#### 2. Set Target:
Grab the 3D arrows on the glowing orange sphere in RViz to drag your target. The GUI will automatically read the sphere's coordinates.

#### 3. TCP Offset:
The system automatically calculates the 27.1cm Tool Center Point offset. The very tip of the coil will move to the orange sphere, not the robot's wrist.

#### 4. Plan:
Click 1. PLAN PATH in the GUI. MoveIt will generate a ghostly, animated path showing exactly how the robot will bend to get there without hitting the table.

#### 5. Execute:
If the ghostly trajectory looks safe, click 2. EXECUTE PATH to move the physical/simulated robot.
