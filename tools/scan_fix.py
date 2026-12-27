import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

N = 400


class ScanFix(Node):
    def __init__(self):
        super().__init__('scan_fix')
        self.pub = self.create_publisher(LaserScan, '/scan_fixed', qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.cb, qos_profile_sensor_data)

    def cb(self, msg):
        r = list(msg.ranges)[:N]
        r += [float('inf')] * (N - len(r))
        msg.ranges = r
        msg.intensities = []
        msg.angle_max = msg.angle_min + (N - 1) * msg.angle_increment
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ScanFix()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
