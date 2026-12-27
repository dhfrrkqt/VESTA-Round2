import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CompressedImage
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2
import numpy as np


class TrafficLightDetector(Node):
    def __init__(self):
        super().__init__('traffic_light_detector')
        self.declare_parameter('min_ratio_red', 0.02)
        self.declare_parameter('min_ratio_green', 0.02)
        self.declare_parameter('confirm_frames', 3)
        self.declare_parameter('roi', [0.0, 0.0, 1.0, 1.0])
        # 빨강
        self.declare_parameter('r_h1', [0, 10])
        self.declare_parameter('r_h2', [170, 180])
        self.declare_parameter('r_s_min', 120)
        self.declare_parameter('r_v_min', 100)
        # 초록
        self.declare_parameter('g_h', [40, 85])
        self.declare_parameter('g_s_min', 100)
        self.declare_parameter('g_v_min', 70)

        self.create_subscription(
            Image, '/image_raw', self.image_callback, qos_profile_sensor_data)
        self.pub = self.create_publisher(String, '/traffic_signal', 10)
        self.dbg_pub = self.create_publisher(
            CompressedImage, '/signal_debug/compressed', qos_profile_sensor_data)
        self.bridge = CvBridge()
        self.kernel = np.ones((5, 5), np.uint8)
        self.state = 'NONE'
        self.cand = 'NONE'
        self.streak = 0

    def p(self, name):
        return self.get_parameter(name).value

    def make_mask(self, hsv, ranges, s_min, v_min):
        m = None
        for lo, hi in ranges:
            part = cv2.inRange(hsv, (int(lo), int(s_min), int(v_min)),
                               (int(hi), 255, 255))
            m = part if m is None else (m | part)
        return cv2.morphologyEx(m, cv2.MORPH_OPEN, self.kernel)

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'이미지 변환 에러: {e}')
            return

        h, w = frame.shape[:2]
        x0f, y0f, x1f, y1f = self.p('roi')
        x0, x1 = int(w * x0f), int(w * x1f)
        y0, y1 = int(h * y0f), int(h * y1f)
        roi = frame[y0:y1, x0:x1]
        if roi.size == 0:
            return

        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        red_mask = self.make_mask(
            hsv, [self.p('r_h1'), self.p('r_h2')], self.p('r_s_min'), self.p('r_v_min'))
        green_mask = self.make_mask(
            hsv, [self.p('g_h')], self.p('g_s_min'), self.p('g_v_min'))

        red_ratio = cv2.countNonZero(red_mask) / red_mask.size
        green_ratio = cv2.countNonZero(green_mask) / green_mask.size

        # 빨강 우선: 둘 다 보이면 RED
        if red_ratio > self.p('min_ratio_red'):
            raw = 'RED'
        elif green_ratio > self.p('min_ratio_green'):
            raw = 'GREEN'
        else:
            raw = 'NONE'

        # 디바운스: 연속 N프레임 같은 판정일 때만 상태 변경
        if raw == self.state:
            self.streak = 0
            self.cand = raw
        else:
            if raw == self.cand:
                self.streak += 1
            else:
                self.cand = raw
                self.streak = 1
            if self.streak >= int(self.p('confirm_frames')):
                self.state = raw
                self.streak = 0
                self.get_logger().info(
                    f'신호 변경: {self.state} (R={red_ratio:.3f}, G={green_ratio:.3f})')

        self.pub.publish(String(data=self.state))
        self.get_logger().info(
            f'R={red_ratio:.3f} G={green_ratio:.3f} state={self.state}',
            throttle_duration_sec=1.0)

        # 디버그 영상: 원본(ROI 박스) + 마스크(빨강=빨강, 초록=초록)
        vis = frame.copy()
        color = {'RED': (0, 0, 255), 'GREEN': (0, 255, 0), 'NONE': (200, 200, 200)}[self.state]
        cv2.rectangle(vis, (x0, y0), (x1, y1), color, 2)
        cv2.putText(vis, f'{self.state} R{red_ratio:.3f} G{green_ratio:.3f}', (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
        mvis = np.zeros((h, w, 3), np.uint8)
        mvis[y0:y1, x0:x1][red_mask > 0] = (0, 0, 255)
        mvis[y0:y1, x0:x1][green_mask > 0] = (0, 255, 0)
        both = np.hstack([vis, mvis])
        ok, buf = cv2.imencode('.jpg', both, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            c = CompressedImage()
            c.header = msg.header
            c.format = 'jpeg'
            c.data = buf.tobytes()
            self.dbg_pub.publish(c)


def main(args=None):
    rclpy.init(args=args)
    node = TrafficLightDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
