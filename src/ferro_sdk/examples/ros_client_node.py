#!/usr/bin/env python3
"""Example of YOUR OWN ROS 2 node using the FERRO API services (no SDK import needed - the same
interfaces work from C++, see ferro_examples_cpp).  python3 ros_client_node.py"""
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node

from ferro_msgs.msg import RobotState
from ferro_msgs.srv import MoveNamed, MovePose


class MyCell(Node):
    def __init__(self):
        super().__init__("my_cell")
        self.state = None
        self.create_subscription(RobotState, "/ferro/state", self.on_state, 10)
        self.named = self.create_client(MoveNamed, "/ferro/move_named")
        self.pose = self.create_client(MovePose, "/ferro/move_pose")

    def on_state(self, m):
        self.state = m

    def call(self, client, req):
        client.wait_for_service()
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        return fut.result()

    def run(self):
        r = self.call(self.named, MoveNamed.Request(name="ready", speed=0.4))
        self.get_logger().info("ready: %s %s" % (r.success, r.message))
        req = MovePose.Request(linear=True, relative=True, speed=0.2)
        req.target = PoseStamped()
        req.target.header.frame_id = "world"          # "tcp" -> offsets in tool axes
        req.target.pose.position.z = -0.05
        req.target.pose.orientation.w = 1.0
        r = self.call(self.pose, req)
        self.get_logger().info("5 cm down: %s %s" % (r.success, r.message))
        self.state = None                       # wait for a FRESH state message (after the move)
        end = self.get_clock().now().nanoseconds + 3e8
        while self.state is None or self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        p = self.state.tcp_pose.position
        self.get_logger().info("TCP now x=%.3f y=%.3f z=%.3f  moving=%s" % (p.x, p.y, p.z, self.state.moving))


def main():
    rclpy.init()
    n = MyCell()
    n.run()
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
