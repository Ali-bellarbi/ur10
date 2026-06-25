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
