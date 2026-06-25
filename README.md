Catheterbot UR10e ROS 2 Control System

A complete digital twin and custom control architecture for a Universal Robots UR10e arm equipped with a custom 11.5kg magnetic actuation coil, designed for medical catheter navigation.
\uD83D\uDCD6 Overview

Standard UR10e controllers are insufficient for this project because the end-effector is extremely heavy, elongated (27.1cm), and operates in a highly constrained environment (directly above a glass operating table and a medical phantom).

This repository provides a highly accurate ROS 2 (Humble) simulation and real-time control interface. It introduces:

    A custom kinematic and dynamic URDF model.

    Strict environmental collision boundaries mapped to the physical lab space.

    A Precision TCP Planner GUI that integrates directly with RViz and MoveIt 2.

\uD83D\uDEE0️ Hardware Setup

    Robot: Universal Robots UR10e

    End-Effector: Custom Electromagnetic Coil Assembly

        Weight: 11.5 kg (0.5kg Plate + 7.5kg Copper Winding + Iron Cores + Aluminum Frame)

        Length: 27.1 cm from the robot flange (tool0)

    Environment: Glass table located 49cm in front of the robot base, equipped with a 20cm tall medical phantom.

\uD83D\uDE80 Installation & Setup

These instructions will guide you through setting up this repository from scratch on a new machine.
Prerequisites

    OS: Ubuntu 22.04 LTS

    ROS 2: Humble Hawksbill

    MoveIt 2: sudo apt install ros-humble-moveit

    UR Drivers: Official Universal Robots ROS 2 packages (ur_robot_driver, ur_simulation_gazebo)

1. Create a Workspace & Clone

Open a terminal and create a new ROS 2 workspace (or use your existing one):

mkdir -p ~/ur_ws/src
cd ~/ur_ws/src
git clone [https://github.com/Ali-bellarbi/ur10.git](https://github.com/Ali-bellarbi/ur10.git) ur10e_simulation

2. Install Dependencies

Use rosdep to ensure all required ROS packages are installed:

cd ~/ur_ws
rosdep update
rosdep install --from-paths src --ignore-src -r -y

3. Build the Package

colcon build --symlink-install
source install/setup.bash

\uD83D\uDDA5️ Launch Instructions

To boot up the complete Catheterbot Command Center, you will need three separate terminal windows. Remember to source your workspace (source install/setup.bash) in each terminal.
Terminal 1: Launch the Physical Simulation (Gazebo)

Starts the Gazebo physics engine with the custom Catheterbot URDF, accurately simulating the 11.5kg payload inertia.

ros2 launch ur_simulation_gazebo ur_sim_control.launch.py \
  ur_type:=ur10e \
  description_package:=ur10e_simulation \
  description_file:=ur10e_with_coil.urdf.xacro

Terminal 2: Launch the Brain (MoveIt 2 & RViz)

Starts the trajectory planner and 3D visualization. Wait for Gazebo to fully load before running this.

ros2 launch ur_moveit_config ur_moveit.launch.py \
  ur_type:=ur10e \
  use_sim_time:=true \
  description_package:=ur10e_simulation \
  description_file:=ur10e_with_coil.urdf.xacro

Terminal 3: Launch Safety Boundaries and GUI

Injects the table constraints and opens the precision control dashboard.

# 1. Apply the restriction zone (Invisible forcefield around the table)
python3 src/ur10e_simulation/phantom_workspace.py

# 2. Launch the visual precision planner GUI
python3 src/ur10e_simulation/planner_gui.py

\uD83C\uDFAF Using the Precision Planner

To move the robot safely using the custom Tkinter GUI:

    Enable the Target in RViz:

        In RViz, click Add (bottom left).

        Go to the By topic tab.

        Select /catheterbot_target/update -> InteractiveMarkers -> OK.

    Set Target: Grab the 3D arrows on the glowing orange sphere in RViz to drag your target. The GUI will automatically read the sphere's coordinates.

    TCP Offset: The system automatically calculates the 27.1cm Tool Center Point offset. The very tip of the coil will move to the orange sphere, not the robot's wrist.

    Plan: Click 1. PLAN PATH in the GUI. MoveIt will generate a ghostly, animated path showing exactly how the robot will bend to get there without hitting the table.

    Execute: If the ghostly trajectory looks safe, click 2. EXECUTE PATH to move the physical/simulated robot.

\uD83D\uDCC1 Repository Structure

    urdf/ur10e_with_coil.urdf.xacro: The mathematical digital twin defining the visual geometry, collision boundaries, and inertial mass of the custom coil.

    phantom_workspace.py: A MoveIt Collision Object publisher that spawns a 1.2m x 1.18m x 1.5m bounding box to protect the glass table and phantom.

    planner_gui.py: The main Tkinter application featuring an Interactive Marker Server, TCP offset calculator, and MoveIt Action Client.

