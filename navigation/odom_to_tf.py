"""Republish the robot's odometry as the odom -> base_link transform.

The robot's own TF arrives at the Jetson corrupted ("sequence size exceeds
remaining buffer"), while its nav_msgs/Odometry arrives reliably. This node
turns every Odometry message into a TF, so the Jetson's TF tree has a steady
odom -> base_link. It only publishes TF; it never commands the robot.

Parameters:
  odom_frame (str, default ""):       parent frame; "" = use header.frame_id of the message
  base_frame (str, default ""):       child frame;  "" = use child_frame_id of the message
  publish_2d (bool, default False):   force z = 0 and drop roll/pitch

Topics:
  sub  odom (nav_msgs/Odometry)       remap to the robot's odometry, e.g. /group_4/odom
  pub  /tf                            remap to the Jetson's own TF topic
"""

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster


class OdomToTf(Node):

    def __init__(self):
        super().__init__('odom_to_tf')
        self.odom_frame = self.declare_parameter('odom_frame', '').value
        self.base_frame = self.declare_parameter('base_frame', '').value
        self.publish_2d = self.declare_parameter('publish_2d', False).value

        self.broadcaster = TransformBroadcaster(self)
        # Best effort matches the robot's publisher and also works with reliable ones.
        self.sub = self.create_subscription(
            Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.received = 0
        self.timer = self.create_timer(5.0, self.report)

    def on_odom(self, msg: Odometry):
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = self.odom_frame or msg.header.frame_id
        t.child_frame_id = self.base_frame or msg.child_frame_id

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        t.transform.translation.x = p.x
        t.transform.translation.y = p.y
        t.transform.translation.z = 0.0 if self.publish_2d else p.z

        if self.publish_2d:
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            t.transform.rotation.z = math.sin(yaw / 2.0)
            t.transform.rotation.w = math.cos(yaw / 2.0)
        else:
            t.transform.rotation = q

        self.broadcaster.sendTransform(t)
        self.received += 1

    def report(self):
        if self.received == 0:
            self.get_logger().warn('No odometry received in the last 5 s')
        else:
            self.get_logger().debug(f'Published {self.received} transforms in the last 5 s')
        self.received = 0


def main(args=None):
    rclpy.init(args=args)
    node = OdomToTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
