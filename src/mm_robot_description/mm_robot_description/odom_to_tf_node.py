import rclpy
from rclpy.node import Node

from std_msgs.msg import String
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster, TransformStamped

class odom_to_tf(Node):

    def __init__(self):
        super().__init__('odom_to_tf')
        self.get_logger().info('odom_to_tf node started')
        self.subscription = self.create_subscription(
            Odometry,
            '/odom',
            self.listener_callback,
            10)
        self.subscription  # prevent unused variable warning

        self.broadcaster = TransformBroadcaster(self)
    def listener_callback(self, msg:Odometry):
        # self.get_logger().info('I heard: "%s"' % msg.pose.pose.position.x)
        odom_tf = TransformStamped()
        odom_tf.header.stamp = self.get_clock().now().to_msg()
        odom_tf.header.frame_id = "odom"
        odom_tf.child_frame_id = "base_link"
        odom_tf.transform.translation.x = msg.pose.pose.position.x
        odom_tf.transform.translation.y = msg.pose.pose.position.y
        odom_tf.transform.translation.z = 0.0
        odom_tf.transform.rotation = msg.pose.pose.orientation
        self.broadcaster.sendTransform

        self.broadcaster.sendTransform(odom_tf)

def main(args=None):
    rclpy.init(args=args)

    odom_to_tf_node = odom_to_tf()

    rclpy.spin(odom_to_tf_node)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    odom_to_tf_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()