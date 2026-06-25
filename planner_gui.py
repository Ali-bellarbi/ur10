#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.msg import MotionPlanRequest, Constraints, PositionConstraint, OrientationConstraint, BoundingVolume
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose
from interactive_markers.interactive_marker_server import InteractiveMarkerServer
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, InteractiveMarkerFeedback, Marker
import tkinter as tk
from tkinter import messagebox
import threading
import math

class PrecisionPlanner(Node):
    def __init__(self):
        super().__init__('precision_planner_node')
        self.plan_client = ActionClient(self, MoveGroup, 'move_action')
        self.exec_client = ActionClient(self, ExecuteTrajectory, 'execute_trajectory')
        
        self.current_trajectory = None
        self.exec_goal_handle = None
        self.ui_update_callback = None
        
        # Setup the 3D Interactive Marker for RViz
        self.setup_interactive_marker()

    def euler_to_quaternion(self, roll_deg, pitch_deg, yaw_deg):
        roll = math.radians(roll_deg)
        pitch = math.radians(pitch_deg)
        yaw = math.radians(yaw_deg)
        qx = math.sin(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) - math.cos(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        qy = math.cos(roll/2) * math.sin(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.cos(pitch/2) * math.sin(yaw/2)
        qz = math.cos(roll/2) * math.cos(pitch/2) * math.sin(yaw/2) - math.sin(roll/2) * math.sin(pitch/2) * math.cos(yaw/2)
        qw = math.cos(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        return qx, qy, qz, qw

    def quaternion_to_euler(self, x, y, z, w):
        t0 = +2.0 * (w * x + y * z)
        t1 = +1.0 - 2.0 * (x * x + y * y)
        roll = math.degrees(math.atan2(t0, t1))
        
        t2 = +2.0 * (w * y - z * x)
        t2 = +1.0 if t2 > +1.0 else t2
        t2 = -1.0 if t2 < -1.0 else t2
        pitch = math.degrees(math.asin(t2))
        
        t3 = +2.0 * (w * z + x * y)
        t4 = +1.0 - 2.0 * (y * y + z * z)
        yaw = math.degrees(math.atan2(t3, t4))
        return roll, pitch, yaw

    def setup_interactive_marker(self):
        self.server = InteractiveMarkerServer(self, 'catheterbot_target')
        
        int_marker = InteractiveMarker()
        int_marker.header.frame_id = "base_link"
        int_marker.name = "target_pose"
        int_marker.description = "Drag to Set Target"
        int_marker.scale = 0.2
        
        # Initial position
        int_marker.pose.position.x = -0.10
        int_marker.pose.position.y = -1.08
        int_marker.pose.position.z = 0.55
        qx, qy, qz, qw = self.euler_to_quaternion(180, 0, 0)
        int_marker.pose.orientation.x = qx
        int_marker.pose.orientation.y = qy
        int_marker.pose.orientation.z = qz
        int_marker.pose.orientation.w = qw

        # Add a visual orange sphere to the center
        visual_control = InteractiveMarkerControl()
        visual_control.always_visible = True
        sphere = Marker()
        sphere.type = Marker.SPHERE
        sphere.scale.x = 0.04
        sphere.scale.y = 0.04
        sphere.scale.z = 0.04
        sphere.color.r = 1.0
        sphere.color.g = 0.5
        sphere.color.b = 0.0
        sphere.color.a = 0.8
        visual_control.markers.append(sphere)
        int_marker.controls.append(visual_control)

        # 6-DOF controls (Red, Green, Blue arrows and rings)
        control = InteractiveMarkerControl()
        control.orientation.w = 1.0
        control.orientation.x = 1.0
        control.name = "move_x"
        control.interaction_mode = InteractiveMarkerControl.MOVE_AXIS
        int_marker.controls.append(control)
        control = InteractiveMarkerControl()
        control.orientation.w = 1.0
        control.orientation.x = 1.0
        control.name = "rotate_x"
        control.interaction_mode = InteractiveMarkerControl.ROTATE_AXIS
        int_marker.controls.append(control)

        control = InteractiveMarkerControl()
        control.orientation.w = 1.0
        control.orientation.y = 1.0
        control.name = "move_z"
        control.interaction_mode = InteractiveMarkerControl.MOVE_AXIS
        int_marker.controls.append(control)
        control = InteractiveMarkerControl()
        control.orientation.w = 1.0
        control.orientation.y = 1.0
        control.name = "rotate_z"
        control.interaction_mode = InteractiveMarkerControl.ROTATE_AXIS
        int_marker.controls.append(control)

        control = InteractiveMarkerControl()
        control.orientation.w = 1.0
        control.orientation.z = 1.0
        control.name = "move_y"
        control.interaction_mode = InteractiveMarkerControl.MOVE_AXIS
        int_marker.controls.append(control)
        control = InteractiveMarkerControl()
        control.orientation.w = 1.0
        control.orientation.z = 1.0
        control.name = "rotate_y"
        control.interaction_mode = InteractiveMarkerControl.ROTATE_AXIS
        int_marker.controls.append(control)

        self.server.insert(int_marker, feedback_callback=self.process_marker_feedback)
        self.server.applyChanges()

    def process_marker_feedback(self, feedback):
        if feedback.event_type == InteractiveMarkerFeedback.POSE_UPDATE:
            p = feedback.pose.position
            o = feedback.pose.orientation
            r, pitch, yaw = self.quaternion_to_euler(o.x, o.y, o.z, o.w)
            
            if self.ui_update_callback:
                self.ui_update_callback(p.x, p.y, p.z, r, pitch, yaw)

    def sync_marker_to_gui(self, x, y, z, roll, pitch, yaw):
        pose = Pose()
        pose.position.x = x
        pose.position.y = y
        pose.position.z = z
        qx, qy, qz, qw = self.euler_to_quaternion(roll, pitch, yaw)
        pose.orientation.x = qx
        pose.orientation.y = qy
        pose.orientation.z = qz
        pose.orientation.w = qw
        self.server.setPose("target_pose", pose)
        self.server.applyChanges()

    def plan_path(self, x, y, z, roll, pitch, yaw, ui_callback):
        self.sync_marker_to_gui(x, y, z, roll, pitch, yaw)
        self.current_trajectory = None
        self.get_logger().info('Planning path to dragged marker (Applying TCP Offset)...')
        self.plan_client.wait_for_server()

        goal_msg = MoveGroup.Goal()
        req = MotionPlanRequest()
        req.group_name = 'ur_manipulator'
        req.num_planning_attempts = 15
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = 0.2
        req.max_acceleration_scaling_factor = 0.2

        constraints = Constraints()
        
        # --- TOOL CENTER POINT (TCP) CALCULATOR ---
        # The entire coil assembly is 27.1 cm long (0.271 meters)
        TCP_OFFSET = 0.271 
        qx, qy, qz, qw = self.euler_to_quaternion(roll, pitch, yaw)
        
        # Calculate the 3D direction the tool is pointing based on the orientation you selected
        v_x = TCP_OFFSET * 2.0 * (qx * qz + qw * qy)
        v_y = TCP_OFFSET * 2.0 * (qy * qz - qw * qx)
        v_z = TCP_OFFSET * (1.0 - 2.0 * qx**2 - 2.0 * qy**2)

        # Shift the target location so the base of the coil ends up further back, 
        # allowing the TIP to sit exactly inside the orange sphere.
        pc = PositionConstraint()
        pc.link_name = "tool0"
        pc.header.frame_id = "base_link"
        bv = BoundingVolume()
        sphere = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.005]) 
        
        target_pose = Pose()
        target_pose.position.x = x - v_x
        target_pose.position.y = y - v_y
        target_pose.position.z = z - v_z
        # ------------------------------------------

        bv.primitives.append(sphere)
        bv.primitive_poses.append(target_pose)
        pc.constraint_region = bv
        pc.weight = 1.0
        constraints.position_constraints.append(pc)

        oc = OrientationConstraint()
        oc.link_name = "tool0"
        oc.header.frame_id = "base_link"
        oc.orientation.x = qx
        oc.orientation.y = qy
        oc.orientation.z = qz
        oc.orientation.w = qw
        oc.absolute_x_axis_tolerance = 0.05
        oc.absolute_y_axis_tolerance = 0.05
        oc.absolute_z_axis_tolerance = 0.05
        oc.weight = 1.0
        constraints.orientation_constraints.append(oc)

        req.goal_constraints.append(constraints)
        goal_msg.request = req
        goal_msg.planning_options.plan_only = True
        
        self.ui_callback_plan = ui_callback
        self.future = self.plan_client.send_goal_async(goal_msg)
        self.future.add_done_callback(self.plan_response_callback)

    def plan_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.ui_callback_plan(False, "Plan Rejected: Unreachable!")
            return
        self.plan_result_future = goal_handle.get_result_async()
        self.plan_result_future.add_done_callback(self.plan_result_callback)

    def plan_result_callback(self, future):
        result = future.result().result
        if result.error_code.val == 1:
            self.current_trajectory = result.planned_trajectory
            self.ui_callback_plan(True, "Plan Success! Check RViz ghost.")
        else:
            self.ui_callback_plan(False, f"Plan Failed! Error Code: {result.error_code.val}")

    def execute_path(self, ui_callback):
        if not self.current_trajectory:
            ui_callback("Error: No valid plan to execute.")
            return

        self.get_logger().info('Executing Planned Trajectory...')
        self.exec_client.wait_for_server()
        exec_msg = ExecuteTrajectory.Goal()
        exec_msg.trajectory = self.current_trajectory
        
        self.ui_callback_exec = ui_callback
        self.exec_future = self.exec_client.send_goal_async(exec_msg)
        self.exec_future.add_done_callback(self.exec_response_callback)

    def exec_response_callback(self, future):
        self.exec_goal_handle = future.result()
        if not self.exec_goal_handle.accepted:
            self.ui_callback_exec("Execution Rejected!")
            return
        self.exec_result_future = self.exec_goal_handle.get_result_async()
        self.exec_result_future.add_done_callback(self.exec_result_callback)

    def exec_result_callback(self, future):
        self.ui_callback_exec("Execution Complete.")
        self.current_trajectory = None

    def stop_robot(self):
        if self.exec_goal_handle:
            self.get_logger().warn('EMERGENCY STOP!')
            self.exec_goal_handle.cancel_goal_async()


# --- GUI Application ---
def start_gui():
    rclpy.init()
    node = PrecisionPlanner()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    win = tk.Tk()
    win.title("Catheterbot Visual Planner")
    win.geometry("350x550")
    win.configure(bg="#2c3e50")

    tk.Label(win, text="DRAG ARROWS IN RVIZ", fg="#00cec9", bg="#2c3e50", font=("Arial", 14, "bold")).pack(pady=10)

    frame = tk.Frame(win, bg="#2c3e50")
    frame.pack(pady=5)

    # String variables to link the UI to the Node
    var_x = tk.StringVar(value="-0.100")
    var_y = tk.StringVar(value="-1.080")
    var_z = tk.StringVar(value="0.550")
    var_roll = tk.StringVar(value="180.0")
    var_pitch = tk.StringVar(value="0.0")
    var_yaw = tk.StringVar(value="0.0")

    def update_ui_from_node(x, y, z, r, p, yw):
        def do_update():
            var_x.set(f"{x:.3f}")
            var_y.set(f"{y:.3f}")
            var_z.set(f"{z:.3f}")
            var_roll.set(f"{r:.1f}")
            var_pitch.set(f"{p:.1f}")
            var_yaw.set(f"{yw:.1f}")
        win.after(0, do_update)

    node.ui_update_callback = update_ui_from_node

    def create_input(label_text, str_var, row):
        tk.Label(frame, text=label_text, fg="white", bg="#2c3e50", font=("Arial", 10, "bold")).grid(row=row, column=0, sticky="e", padx=5, pady=5)
        entry = tk.Entry(frame, textvariable=str_var, width=10, font=("Arial", 12), justify="center")
        entry.grid(row=row, column=1, pady=5)
        return entry

    create_input("X (meters):", var_x, 0)
    create_input("Y (meters):", var_y, 1)
    create_input("Z (meters):", var_z, 2)
    
    tk.Label(frame, text="--- Angle (Degrees) ---", fg="#bdc3c7", bg="#2c3e50").grid(row=3, column=0, columnspan=2, pady=10)
    create_input("Roll:", var_roll, 4)
    create_input("Pitch:", var_pitch, 5)
    create_input("Yaw:", var_yaw, 6)

    status_lbl = tk.Label(win, text="Status: Ready", fg="#2ecc71", bg="#2c3e50", font=("Arial", 11, "bold"))
    status_lbl.pack(pady=10)

    def on_plan_result(success, message):
        def do_update():
            color = "#2ecc71" if success else "#e74c3c"
            status_lbl.config(text=message, fg=color)
            if success:
                btn_exec.config(state=tk.NORMAL, bg="#2ecc71")
        win.after(0, do_update)

    def cmd_plan():
        try:
            x, y, z = float(var_x.get()), float(var_y.get()), float(var_z.get())
            r, p, yw = float(var_roll.get()), float(var_pitch.get()), float(var_yaw.get())
            
            # The collision boundary now correctly protects the TIP of the coil!
            if z <= -0.35:
                messagebox.showerror("Collision Alert", "The TIP of the coil is below the safe limit (-0.35m)")
                return

            status_lbl.config(text="Calculating Path...", fg="#f1c40f")
            btn_exec.config(state=tk.DISABLED, bg="#7f8c8d")
            node.plan_path(x, y, z, r, p, yw, on_plan_result)
        except ValueError:
            messagebox.showerror("Input Error", "Please enter valid numbers.")

    def on_exec_result(message):
        def do_update():
            status_lbl.config(text=message, fg="#3498db")
            btn_exec.config(state=tk.DISABLED, bg="#7f8c8d")
        win.after(0, do_update)

    def cmd_exec():
        status_lbl.config(text="Moving Robot...", fg="#3498db")
        node.execute_path(on_exec_result)

    btn_plan = tk.Button(win, text="1. PLAN PATH", bg="#f39c12", fg="white", font=("Arial", 12, "bold"), width=20, command=cmd_plan)
    btn_plan.pack(pady=10)

    btn_exec = tk.Button(win, text="2. EXECUTE PATH", bg="#7f8c8d", fg="white", font=("Arial", 12, "bold"), width=20, state=tk.DISABLED, command=cmd_exec)
    btn_exec.pack(pady=5)

    btn_stop = tk.Button(win, text="STOP ALARM", bg="#c0392b", fg="white", font=("Arial", 10, "bold"), width=15, command=node.stop_robot)
    btn_stop.pack(pady=15)

    win.mainloop()
    rclpy.shutdown()

if __name__ == '__main__':
    start_gui()
