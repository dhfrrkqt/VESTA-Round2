#!/bin/bash
# 로봇 컨테이너에서 실행: 서버 → bringup → Nav2 → 변환 노드 → 초기 위치 → 노드 활성화 → 카메라/신호 감지
LOG=~/logs; mkdir -p $LOG
trap 'echo "종료 중..."; kill 0' SIGINT SIGTERM

source /opt/ros/jazzy/setup.bash
[ -f ~/turtlebot3_ws/install/setup.bash ] && source ~/turtlebot3_ws/install/setup.bash
export ROS_DOMAIN_ID=70
export ROS_DISCOVERY_SERVER=127.0.0.1:11811
SRC=~/turtlebot3_ws/src
MAP=$HOME/maps/real_world_map_v2.yaml

wait_for_topic() {   # $1=토픽, $2=최대 초
  for i in $(seq 1 $2); do
    ROS_SUPER_CLIENT=True ros2 topic list --no-daemon 2>/dev/null | grep -qx "$1" && return 0
    sleep 1
  done
  return 1
}

echo "[1/5] 디스커버리 서버"
fast-discovery-server -i 0 -p 11811 > $LOG/discovery.log 2>&1 &
sleep 2

echo "[2/5] bringup"
ros2 launch turtlebot3_bringup robot.launch.py > $LOG/bringup.log 2>&1 &
wait_for_topic /scan 40 || { echo "/scan이 안 나옵니다. $LOG/bringup.log 확인"; kill 0; }

echo "[3/5] Nav2 + 변환 노드"
ros2 launch nav2_bringup bringup_launch.py map:=$MAP use_sim_time:=False > $LOG/nav2.log 2>&1 &
python3 $SRC/cmd_vel_relay.py > $LOG/relay.log 2>&1 &
sleep 25

echo "[4/5] 초기 위치 지정 (3회)"
ROS_SUPER_CLIENT=True ros2 topic pub -t 3 -r 1 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
"{header: {frame_id: map}, pose: {pose: {position: {x: -0.787, y: 0.011}, orientation: {z: 0.99995, w: 0.00988}}, covariance: [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.07]}}" > $LOG/initialpose.log 2>&1
sleep 3

echo "[5/5] 카메라 브리지 + 신호 감지"
python3 $SRC/camera_bridge.py > $LOG/camera.log 2>&1 &
sleep 3
python3 $SRC/traffic_light_detector.py > $LOG/detector.log 2>&1 &

echo
echo "준비 완료. 다른 쉘에서 노드 상태(active)를 확인한 뒤:"
echo "  python3 ~/turtlebot3_ws/src/mission.py"
echo "종료는 이 쉘에서 Ctrl+C. 로그: $LOG/*.log"
wait
