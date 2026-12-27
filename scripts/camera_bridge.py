import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CompressedImage
from cv_bridge import CvBridge
import cv2


class CameraBridge(Node):
    def __init__(self):
        super().__init__('camera_bridge')
        self.declare_parameter('url', 'tcp://127.0.0.1:8888')
        self.pub = self.create_publisher(Image, '/image_raw', qos_profile_sensor_data)
        self.comp_pub = self.create_publisher(
            CompressedImage, '/image_raw/compressed', qos_profile_sensor_data)
        self.bridge = CvBridge()
        self.cap = None
        self.create_timer(0.03, self.tick)

    def open(self):
        url = self.get_parameter('url').value
        self.cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.isOpened():
            self.get_logger().warn(f'스트림 연결 실패: {url}', throttle_duration_sec=3.0)
            self.cap = None

    def tick(self):
        if self.cap is None:
            self.open()
            return
        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn('프레임 읽기 실패, 재연결 시도')
            self.cap.release()
            self.cap = None
            return

        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera'
        self.pub.publish(msg)

        ok2, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok2:
            cmsg = CompressedImage()
            cmsg.header = msg.header
            cmsg.format = 'jpeg'
            cmsg.data = buf.tobytes()
            self.comp_pub.publish(cmsg)


def main():
    rclpy.init()
    node = CameraBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
