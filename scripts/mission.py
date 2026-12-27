import math
import time
import rclpy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

START = (-0.787, 0.011, 3.122)
GOAL = (-5.48, -0.473, -0.00143)
CONFIRM_GREEN_SEC = 1.0             # 초록이 이만큼 연속 확인돼야 출발
IGNORE_RED_AFTER_GO_SEC = 4.0       # 재출발 직후 빨강 무시 시간
STALE_SEC = 2.0                     # 신호가 이만큼 끊기면 정지
MAX_RETRIES = 3


def make_pose(nav, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x = x
    p.pose.position.y = y
    p.pose.orientation.z = math.sin(yaw / 2.0)
    p.pose.orientation.w = math.cos(yaw / 2.0)
    return p


class Mission:
    def __init__(self):
        rclpy.init()
        self.nav = BasicNavigator()
        self.signal = 'NONE'
        self.last_msg = 0.0
        self.nav.create_subscription(String, '/traffic_signal', self.on_signal, 10)

    def on_signal(self, msg):
        self.signal = msg.data
        self.last_msg = time.time()

    def fresh(self):
        return (time.time() - self.last_msg) < STALE_SEC

    def spin(self, sec=0.1):
        rclpy.spin_once(self.nav, timeout_sec=sec)

    def wait_for_signal_node(self):
        print('신호 노드 대기 중...')
        while rclpy.ok() and not self.fresh():
            self.spin()
        print('신호 수신 확인')

    def wait_for_green(self):
        print('정지. 초록 신호 대기')
        green_since = None
        while rclpy.ok():
            self.spin()
            if self.signal == 'GREEN' and self.fresh():
                if green_since is None:
                    green_since = time.time()
                if time.time() - green_since >= CONFIRM_GREEN_SEC:
                    print('초록 확인, 출발')
                    return
            else:
                green_since = None

    def drive(self, x, y, yaw):
        ignore_red_until = 0.0
        retries = 0
        while rclpy.ok():
            self.nav.goToPose(make_pose(self.nav, x, y, yaw))
            must_stop = False
            while not self.nav.isTaskComplete():
                self.spin(0.05)
                red = self.signal == 'RED' and time.time() >= ignore_red_until
                if red or not self.fresh():
                    print('빨간불(또는 신호 끊김): 정지')
                    self.nav.cancelTask()
                    must_stop = True
                    break

            # 취소가 끝날 때까지 잠깐 대기
            t0 = time.time()
            while not self.nav.isTaskComplete() and time.time() - t0 < 3.0:
                self.spin(0.1)

            if must_stop:
                self.wait_for_green()
                ignore_red_until = time.time() + IGNORE_RED_AFTER_GO_SEC
                continue  # 같은 목표 재전송

            result = self.nav.getResult()
            if result == TaskResult.SUCCEEDED:
                return True
            retries += 1
            print(f'주행 실패({result}), 재시도 {retries}/{MAX_RETRIES}')
            if retries >= MAX_RETRIES:
                return False
            self.nav.clearAllCostmaps()

    def run(self):
        self.nav.setInitialPose(make_pose(self.nav, *START))
        self.nav.waitUntilNav2Active()
        self.wait_for_signal_node()
        ok = self.drive(*GOAL)
        print('도착 완료' if ok else '미션 실패')
        self.nav.lifecycleShutdown()
        rclpy.shutdown()


if __name__ == '__main__':
    Mission().run()
