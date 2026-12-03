"""Monitor the health of the ZED depth stream."""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool


class ZedHealthMonitor(Node):
    """Report whether the ZED depth stream is producing recent messages."""

    def __init__(self):
        """Initialize the ZED health monitor."""
        super().__init__('zed_health_monitor')

        self.declare_parameter(
            'depth_topic',
            '/zed/zed_node/depth/depth_registered',
        )
        self.declare_parameter('timeout_sec', 1.0)
        self.declare_parameter('check_period_sec', 0.2)

        depth_topic = self.get_parameter('depth_topic').value
        self.timeout_sec = self.get_parameter('timeout_sec').value
        check_period_sec = self.get_parameter('check_period_sec').value

        self.last_depth_time = None
        self.previous_health = None

        self.depth_subscription = self.create_subscription(
            Image,
            depth_topic,
            self.depth_callback,
            qos_profile_sensor_data,
        )

        self.health_publisher = self.create_publisher(
            Bool,
            '/atlas/zed/healthy',
            10,
        )

        self.health_timer = self.create_timer(
            check_period_sec,
            self.check_health,
        )

    def depth_callback(self, _message):
        """Record the arrival time of a depth image."""
        self.last_depth_time = self.get_clock().now()

    def check_health(self):
        """Publish whether the most recent depth image is still fresh."""
        healthy = False

        if self.last_depth_time is not None:
            elapsed = self.get_clock().now() - self.last_depth_time
            elapsed_sec = elapsed.nanoseconds / 1e9
            healthy = elapsed_sec <= self.timeout_sec

        self.health_publisher.publish(Bool(data=healthy))

        if healthy != self.previous_health:
            self.get_logger().info(f'ZED depth health changed: {healthy}')
            self.previous_health = healthy


def main(args=None):
    """Run the ZED health monitor node."""
    rclpy.init(args=args)
    zed_health_monitor = ZedHealthMonitor()

    try:
        rclpy.spin(zed_health_monitor)
    finally:
        zed_health_monitor.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
