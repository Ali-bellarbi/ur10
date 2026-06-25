#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose

class WorkspaceConstraint(Node):
    def __init__(self):
        super().__init__('workspace_constraint_node')
        self.publisher_ = self.create_publisher(CollisionObject, '/collision_object', 10)
        self.timer = self.create_timer(0.5, self.publish_obstacle)

    def publish_obstacle(self):
        # Wait for MoveIt to connect
        if self.publisher_.get_subscription_count() == 0:
            self.get_logger().info("Waiting for MoveIt to connect...")
            return

        col_obj = CollisionObject()
        col_obj.id = "phantom_table"
        col_obj.header.frame_id = "base_link"
        col_obj.operation = CollisionObject.ADD

        # 1. Define the Box Geometry
        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        # UPDATED DIMENSIONS: [Width(X)=1.2m, Depth(Y)=1.18m, Height(Z)=1.5m]
        box.dimensions = [1.20, 1.18, 1.5]

        # 2. Define the Box Position
        pose = Pose()
        # UPDATED X-AXIS: Shifted 10cm to the right to create the 50cm/70cm split
        pose.position.x =-0.10  
        pose.position.y =-1.08  
        pose.position.z = -0.35 

        col_obj.primitives.append(box)
        col_obj.primitive_poses.append(pose)

        self.publisher_.publish(col_obj)
        self.get_logger().info("Asymmetrical workspace constraint (50cm left / 70cm right) applied!")
        
        self.timer.cancel()

def main(args=None):
    rclpy.init(args=args)
    node = WorkspaceConstraint()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
