#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MotionPlanRequest, Constraints, JointConstraint

class MoveItAutomation(Node):
    def __init__(self):
        super().__init__('moveit_automation_node')
        # Connect directly to MoveIt's Action Server
        self.client = ActionClient(self, MoveGroup, 'move_action')

    def send_goal(self):
        self.get_logger().info('Waiting for MoveIt brain to connect...')
        self.client.wait_for_server()

        # 1. Create the Movement Request
        goal_msg = MoveGroup.Goal()
        req = MotionPlanRequest()
        req.group_name = 'ur_manipulator'
        req.num_planning_attempts = 10
        req.allowed_planning_time = 5.0
        
        # Slow down the physics to 20% speed for safety
        req.max_velocity_scaling_factor = 0.2
        req.max_acceleration_scaling_factor = 0.2

        # 2. Define the Target Motor Angles (in Radians)
        # Sequence: [Pan, Lift, Elbow, Wrist 1, Wrist 2, Wrist 3]
        joint_names = [
            'shoulder_pan_joint', 
            'shoulder_lift_joint', 
            'elbow_joint', 
            'wrist_1_joint', 
            'wrist_2_joint', 
            'wrist_3_joint'
        ]
        
        # Angles to safely hover over the phantom (-1.57 rad = -90 degrees)
        target_joints = [-1.57, -1.57, 1.57, -1.57, -1.57, 0.0]

        # 3. Package the angles into constraints
        constraints = Constraints()
        for i in range(len(joint_names)):
            jc = JointConstraint()
            jc.joint_name = joint_names[i]
            jc.position = target_joints[i]
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)

        req.goal_constraints.append(constraints)
        goal_msg.request = req

        # 4. Send the command
        self.get_logger().info('Calculating collision-free path...')
        self.future = self.client.send_goal_async(goal_msg)
        self.future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Path rejected! Target might be inside the table.')
            return
            
        self.get_logger().info('Path accepted! Moving robot...')
        self.result_future = goal_handle.get_result_async()
        self.result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        if result.error_code.val == 1: # 1 = SUCCESS in MoveIt
            self.get_logger().info('Hover Position Reached Successfully!')
        else:
            self.get_logger().error(f'Movement Failed. Error Code: {result.error_code.val}')
        rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = MoveItAutomation()
    node.send_goal()
    rclpy.spin(node)

if __name__ == '__main__':
    main()
