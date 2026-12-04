#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

class GlobalPlannerNode(Node):
    def __init__(self):
        super().__init__('global_planner_node')

        self.declare_parameter('real', True)
        self.waypoint_publisher = self.create_publisher(
            Float32MultiArray, '/autonomy/target/local', 10
        )
        self.create_subscription(
            Float32MultiArray,
            '/autonomy/target/global',
            self.target_callback,
            10
        )
        self.get_logger().info("Global Planner Node initialized")

    def target_callback(self, msg: Float32MultiArray):
        if len(msg.data) >= 2:
            self.waypoint_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GlobalPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
