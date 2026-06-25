#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MotionPlanRequest, Constraints, PositionConstraint, OrientationConstraint, BoundingVolume
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose
import tkinter as tk
from tkinter import messagebox
import threading

class RoboticControlApp(Node):
    def __init__(self):
        super().__init__('advanced_control_app')
        self.client = ActionClient(self, MoveGroup, 'move_action')
        
        # Internal state to track the robot's intended position
        self.current_x = -0.10
        self.current_y = -1.08
        self.current_z = 0.55

    def send_cartesian_goal(self, x, y, z):
        # Update internal state
        self.current_x = x
        self.current_y = y
        self.current_z = z
        
        self.get_logger().info(f'Moving to X:{x:.3f}, Y:{y:.3f}, Z:{z:.3f}')
        self.client.wait_for_server()

        goal_msg = MoveGroup.Goal()
        req = MotionPlanRequest()
        req.group_name = 'ur_manipulator'
        req.num_planning_attempts = 5
        req.allowed_planning_time = 2.0
        # Fast planning for video-game feel
        req.max_velocity_scaling_factor = 0.4 
        req.max_acceleration_scaling_factor = 0.4

        constraints = Constraints()

        # Position Target
        pc = PositionConstraint()
        pc.link_name = "tool0"
        pc.header.frame_id = "base_link"
        
        bv = BoundingVolume()
        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [0.01] 
        
        target_pose = Pose()
        target_pose.position.x = x
        target_pose.position.y = y
        target_pose.position.z = z

        bv.primitives.append(sphere)
        bv.primitive_poses.append(target_pose)
        pc.constraint_region = bv
        pc.weight = 1.0
        constraints.position_constraints.append(pc)

        # Keep tool pointing straight down
        oc = OrientationConstraint()
        oc.link_name = "tool0"
        oc.header.frame_id = "base_link"
        oc.orientation.x = 1.0 
        oc.orientation.y = 0.0
        oc.orientation.z = 0.0
        oc.orientation.w = 0.0
        oc.absolute_x_axis_tolerance = 0.1
        oc.absolute_y_axis_tolerance = 0.1
        oc.absolute_z_axis_tolerance = 0.1
        oc.weight = 1.0
        constraints.orientation_constraints.append(oc)

        req.goal_constraints.append(constraints)
        goal_msg.request = req

        self.client.send_goal_async(goal_msg)

# --- GUI Threading & Layout ---
def run_ros_node(node):
    rclpy.spin(node)

def start_gui():
    rclpy.init()
    ros_node = RoboticControlApp()
    threading.Thread(target=run_ros_node, args=(ros_node,), daemon=True).start()

    window = tk.Tk()
    window.title("Catheterbot Gamepad Controller")
    window.geometry("400x350")
    window.configure(bg="#2c3e50")

    # Step Size Selector
    step_frame = tk.Frame(window, bg="#2c3e50")
    step_frame.pack(pady=10)
    tk.Label(step_frame, text="Movement Step Size:", fg="white", bg="#2c3e50", font=("Arial", 10, "bold")).pack(side=tk.LEFT)
    
    step_var = tk.DoubleVar(value=0.05) # Default 5cm
    tk.Radiobutton(step_frame, text="1 cm", variable=step_var, value=0.01, bg="#2c3e50", fg="white", selectcolor="#34495e").pack(side=tk.LEFT)
    tk.Radiobutton(step_frame, text="5 cm", variable=step_var, value=0.05, bg="#2c3e50", fg="white", selectcolor="#34495e").pack(side=tk.LEFT)
    tk.Radiobutton(step_frame, text="10 cm", variable=step_var, value=0.10, bg="#2c3e50", fg="white", selectcolor="#34495e").pack(side=tk.LEFT)

    # Jogging Logic
    def jog(axis, direction):
        step = step_var.get()
        new_x = ros_node.current_x
        new_y = ros_node.current_y
        new_z = ros_node.current_z

        if axis == 'x': new_x += direction * step
        elif axis == 'y': new_y += direction * step
        elif axis == 'z': new_z += direction * step

        # Safety Check before sending!
        if new_z <= -0.35:
            messagebox.showwarning("Restricted Zone", "Cannot move lower! Phantom table in the way.")
            return

        ros_node.send_cartesian_goal(new_x, new_y, new_z)

    # D-Pad Layout
    dpad_frame = tk.Frame(window, bg="#2c3e50")
    dpad_frame.pack(pady=10)

    btn_config = {"font": ("Arial", 12, "bold"), "width": 8, "height": 2, "bg": "#3498db", "fg": "white"}
    btn_z_config = {"font": ("Arial", 12, "bold"), "width": 8, "height": 2, "bg": "#e67e22", "fg": "white"}

    # X/Y Controls (The Crosspad)
    tk.Button(dpad_frame, text="Forward\n(+Y)", command=lambda: jog('y', 1), **btn_config).grid(row=0, column=1, pady=5)
    tk.Button(dpad_frame, text="Left\n(+X)", command=lambda: jog('x', 1), **btn_config).grid(row=1, column=0, padx=5)
    tk.Button(dpad_frame, text="Right\n(-X)", command=lambda: jog('x', -1), **btn_config).grid(row=1, column=2, padx=5)
    tk.Button(dpad_frame, text="Back\n(-Y)", command=lambda: jog('y', -1), **btn_config).grid(row=2, column=1, pady=5)

    # Z Controls (The Triggers/Shoulder buttons)
    tk.Button(dpad_frame, text="Up\n(+Z)", command=lambda: jog('z', 1), **btn_z_config).grid(row=0, column=3, padx=20)
    tk.Button(dpad_frame, text="Down\n(-Z)", command=lambda: jog('z', -1), **btn_z_config).grid(row=2, column=3, padx=20)

    window.mainloop()
    rclpy.shutdown()

if __name__ == '__main__':
    start_gui()
