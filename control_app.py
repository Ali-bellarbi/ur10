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
        super().__init__('robotic_control_app')
        self.client = ActionClient(self, MoveGroup, 'move_action')

    def send_cartesian_goal(self, x, y, z):
        self.get_logger().info(f'Sending robot to X:{x}, Y:{y}, Z:{z}')
        self.client.wait_for_server()

        goal_msg = MoveGroup.Goal()
        req = MotionPlanRequest()
        req.group_name = 'ur_manipulator'
        req.num_planning_attempts = 10
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = 0.2
        req.max_acceleration_scaling_factor = 0.2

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

        self.future = self.client.send_goal_async(goal_msg)

# --- GUI Threading ---
def run_ros_node(node):
    rclpy.spin(node)

def start_gui():
    rclpy.init()
    ros_node = RoboticControlApp()
    
    # Run ROS 2 in the background so it doesn't freeze the GUI
    threading.Thread(target=run_ros_node, args=(ros_node,), daemon=True).start()

    # Create the App Window
    window = tk.Tk()
    window.title("Catheterbot Command Center")
    window.geometry("300x250")

    tk.Label(window, text="Target X (m):").pack(pady=2)
    entry_x = tk.Entry(window)
    entry_x.insert(0, "-0.10")
    entry_x.pack()

    tk.Label(window, text="Target Y (m):").pack(pady=2)
    entry_y = tk.Entry(window)
    entry_y.insert(0, "-1.08")
    entry_y.pack()

    tk.Label(window, text="Target Z (m):").pack(pady=2)
    entry_z = tk.Entry(window)
    entry_z.insert(0, "0.55")
    entry_z.pack()

    def execute_move():
        try:
            x = float(entry_x.get())
            y = float(entry_y.get())
            z = float(entry_z.get())
            
            # Simple UI safety check before sending to MoveIt
            if z <= -0.35:
                messagebox.showerror("Collision Risk", "Z-axis is too low! Risk of hitting the phantom table.")
                return
                
            ros_node.send_cartesian_goal(x, y, z)
        except ValueError:
            messagebox.showerror("Input Error", "Please enter valid numbers.")

    tk.Button(window, text="Send Command", command=execute_move, bg="green", fg="white", font=("Arial", 12, "bold")).pack(pady=20)

    window.mainloop()
    rclpy.shutdown()

if __name__ == '__main__':
    start_gui()
