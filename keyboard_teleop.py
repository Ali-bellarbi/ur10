#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MotionPlanRequest, Constraints, PositionConstraint, OrientationConstraint, BoundingVolume
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose
import tkinter as tk
import threading

class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__('keyboard_teleop_node')
        self.client = ActionClient(self, MoveGroup, 'move_action')
        
        # Start at the safe hover position over the table
        self.current_x = -0.10
        self.current_y = -1.08
        self.current_z = 0.55
        
        # Prevent spamming the robot with commands if a key is held down
        self.is_moving = False

    def jog_cartesian(self, dx, dy, dz):
        if self.is_moving:
            return  # Wait for current micro-step to finish

        new_x = self.current_x + dx
        new_y = self.current_y + dy
        new_z = self.current_z + dz

        # SAFETY RESTRICTION: Do not allow Z to go below -0.35m (Table limit)
        if new_z <= -0.35:
            self.get_logger().warn("COLLISION PREVENTED: Cannot move lower into table!")
            return

        self.current_x = new_x
        self.current_y = new_y
        self.current_z = new_z

        goal_msg = MoveGroup.Goal()
        req = MotionPlanRequest()
        req.group_name = 'ur_manipulator'
        # Optimized for maximum speed: only 1 attempt, 0.5s allowed
        req.num_planning_attempts = 1
        req.allowed_planning_time = 0.5
        req.max_velocity_scaling_factor = 0.5
        req.max_acceleration_scaling_factor = 0.5

        constraints = Constraints()

        # Position Target
        pc = PositionConstraint()
        pc.link_name = "tool0"
        pc.header.frame_id = "base_link"
        bv = BoundingVolume()
        sphere = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.01]) 
        target_pose = Pose()
        target_pose.position.x = self.current_x
        target_pose.position.y = self.current_y
        target_pose.position.z = self.current_z
        bv.primitives.append(sphere)
        bv.primitive_poses.append(target_pose)
        pc.constraint_region = bv
        pc.weight = 1.0
        constraints.position_constraints.append(pc)

        # Orientation Target (Always point straight down)
        oc = OrientationConstraint()
        oc.link_name = "tool0"
        oc.header.frame_id = "base_link"
        oc.orientation.x = 1.0 
        oc.orientation.y = 0.0
        oc.orientation.z = 0.0
        oc.orientation.w = 0.0
        oc.absolute_x_axis_tolerance = 0.15
        oc.absolute_y_axis_tolerance = 0.15
        oc.absolute_z_axis_tolerance = 0.15
        oc.weight = 1.0
        constraints.orientation_constraints.append(oc)

        req.goal_constraints.append(constraints)
        goal_msg.request = req

        self.is_moving = True
        self.future = self.client.send_goal_async(goal_msg)
        self.future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.is_moving = False
            return
        self.result_future = goal_handle.get_result_async()
        self.result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        self.is_moving = False

# --- GUI and Keyboard Capture ---
def start_gui():
    rclpy.init()
    node = KeyboardTeleop()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    win = tk.Tk()
    win.title("Catheterbot Keyboard Teleop")
    win.geometry("400x300")
    win.configure(bg="#2d3436")

    # Step size (2 cm)
    STEP = 0.02 

    # Key Bindings Mapping
    # W/S controls Y axis (Forward/Back)
    # A/D controls X axis (Left/Right)
    # Up/Down Arrows control Z axis (Height)
    def on_key_press(event):
        key = event.keysym.lower()
        if key == 'w': node.jog_cartesian(0, -STEP, 0)       # Forward (towards table)
        elif key == 's': node.jog_cartesian(0, STEP, 0)      # Backward (away from table)
        elif key == 'a': node.jog_cartesian(STEP, 0, 0)      # Left
        elif key == 'd': node.jog_cartesian(-STEP, 0, 0)     # Right
        elif key == 'up': node.jog_cartesian(0, 0, STEP)     # Up
        elif key == 'down': node.jog_cartesian(0, 0, -STEP)  # Down

    win.bind('<KeyPress>', on_key_press)

    tk.Label(win, text="KEYBOARD ACTIVE", fg="#00cec9", bg="#2d3436", font=("Arial", 16, "bold")).pack(pady=15)
    
    instructions = (
        "Keep this window selected/focused.\n\n"
        "[W] - Move Forward over Table\n"
        "[S] - Move Backward\n"
        "[A] - Move Left\n"
        "[D] - Move Right\n\n"
        "[UP ARROW] - Raise Coil\n"
        "[DOWN ARROW] - Lower Coil\n\n"
        "(Step Size: 2 cm)"
    )
    tk.Label(win, text=instructions, fg="white", bg="#2d3436", font=("Courier", 11), justify="left").pack(pady=10)

    win.mainloop()
    rclpy.shutdown()

if __name__ == '__main__':
    start_gui()
