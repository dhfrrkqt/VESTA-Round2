# TurtleBot3 신호 인식 자율주행

VESTA Labs Round 2 교육 프로젝트의 코드 및 지도 정리본입니다. TurtleBot3로 실내 지도를 작성하고, 지정된 목적지까지 자율주행하면서 카메라에 인식되는 빨간 블록에 정지하고 초록 블록에 재출발하도록 구성했습니다.

## 개발 환경

| 구분 | 구성 |
| --- | --- |
| 하드웨어 | TurtleBot3 Waffle Pi / Burger, Raspberry Pi 5, IMX500 카메라, LDS-03 LiDAR |
| 소프트웨어 | ROS 2 Jazzy, Python, OpenCV, Nav2, SLAM Toolbox, Docker |
| 통신 | ROS 2 Topic / Action, TCP 영상 스트리밍, Fast DDS Discovery Server |

## 주요 기능

- **SLAM 및 자율주행**: LiDAR로 실내 지도를 생성하고, 저장된 지도에서 AMCL 위치 추정과 Nav2 경로 계획을 이용해 목표 지점까지 주행합니다.
- **카메라 연동**: Raspberry Pi OS 호스트의 `rpicam-vid` 영상을 TCP로 수신하여 ROS 2 이미지 메시지로 변환합니다.
- **신호 인식**: HSV 색상 범위와 픽셀 비율을 이용해 빨강·초록을 판별합니다. 같은 판정이 3프레임 연속 발생하면 상태를 변경합니다.
- **미션 제어**: 빨간 신호 또는 신호 수신 중단 시 주행 목표를 취소합니다. 초록 신호가 1초 연속 유지되면 동일 목적지로 다시 출발합니다.

## 시스템 구조

```text
Raspberry Pi OS (호스트)
  IMX500 → rpicam-vid (TCP :8888, MJPEG 640×480, 15fps)
                           │
ROS 2 Jazzy (Docker, host network)
  camera_bridge.py ←───────┘
         │ /image_raw
  traffic_light_detector.py
         │ /traffic_signal (RED / GREEN / NONE)
  mission.py → Nav2 → TurtleBot3
         ↑             ↑
  저장 지도       LiDAR / odometry

PC (ROS 2 Jazzy): RViz2로 지도, 위치 및 주행 상태 확인
```

## 파일 구성

| 경로 | 설명 |
| --- | --- |
| `host/host_camera_stream.sh` | 호스트에서 카메라 TCP 스트리밍 실행 |
| `scripts/camera_bridge.py` | 영상 수신 및 ROS 이미지 메시지 발행 |
| `scripts/traffic_light_detector.py` | HSV 기반 신호 판별 및 디버그 영상 발행 |
| `scripts/mission.py` | Nav2 목표 설정, 정지 및 재출발 제어 |
| `scripts/start_robot.sh` | ROS 2 노드 및 주행 환경 일괄 실행 |
| `scripts/cmd_vel_relay.py` | Twist → TwistStamped 메시지 변환 |
| `maps/` | 주행 지도(PGM, YAML) |
| `tools/` | 지도 작성용 SLAM 설정 및 스캔 보정 |

## 실행 환경 구성

기존 프로젝트 환경에서 사용한 구성입니다. 다른 로봇이나 ROS 2 패키지 버전에서는 토픽, 장치 설정 및 실행 환경을 확인해야 합니다.

### 1. Raspberry Pi 호스트에서 ROS 2 컨테이너 준비

저장소 루트에서 실행합니다. OpenCR 장치 권한 및 호스트 카메라 드라이버 설정이 선행되어야 합니다.

```bash
mkdir -p "$HOME/tb3_maps"
cp maps/real_world_map_v2.* "$HOME/tb3_maps/"

docker run -it --name turtlebot --net=host --privileged \
  -v /dev:/dev -v "$HOME/tb3_maps:/root/maps" \
  robotis/turtlebot3:jazzy-latest bash
```

별도 호스트 터미널에서 파일을 복사합니다.

```bash
docker cp scripts/. turtlebot:/root/turtlebot3_ws/src/
docker cp scripts/start_robot.sh turtlebot:/root/start_robot.sh
docker cp tools/scan_fix.py turtlebot:/root/
docker cp tools/slam_params.yaml turtlebot:/root/
```

컨테이너 내부에서 필요한 패키지 및 환경변수를 준비합니다.

```bash
apt update && apt install -y ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox ros-jazzy-cv-bridge python3-opencv
source /opt/ros/jazzy/setup.bash

export TURTLEBOT3_MODEL=waffle_pi
export LDS_MODEL=LDS-03
export ROS_DOMAIN_ID=70
export ROS_DISCOVERY_SERVER=127.0.0.1:11811
```

실제 하드웨어 모델에 맞춰 설정하며, 재접속 후에도 필요한 환경변수를 설정합니다.

### 2. PC에서 주행 상태 확인

PC에서도 ROS 2 Jazzy 환경을 사용합니다. 컨테이너 실행 시 호스트 네트워크와 RViz2 화면 출력을 위한 환경을 설정하고, Discovery Server 주소를 로봇의 실제 IP로 지정합니다.

```bash
export ROS_DOMAIN_ID=70
export ROS_DISCOVERY_SERVER=192.168.0.100:11811  # 예시: 실제 로봇 IP로 변경
export ROS_SUPER_CLIENT=True
ros2 run rviz2 rviz2 -d /opt/ros/jazzy/share/nav2_bringup/rviz/nav2_default_view.rviz
```

### 3. 주행 미션 실행

1. Pi 호스트에서 `bash host/host_camera_stream.sh`로 카메라 스트림 시작
2. 로봇 컨테이너에서 `bash ~/start_robot.sh`로 Discovery Server, bringup, Nav2 및 신호 인식 노드 실행
3. RViz2에서 지도와 로봇 위치 확인. 필요 시 2D Pose Estimate 사용
4. Nav2 lifecycle 노드의 활성 상태 확인
5. `mission.py`의 `START`, `GOAL` 확인 후 실행

```bash
python3 ~/turtlebot3_ws/src/mission.py
```

**초기 위치 주의:** 현재 코드는 `start_robot.sh`의 초기 위치 발행 및 `mission.py`의 `setInitialPose()`를 사용합니다. 실제 시작 위치가 달라지는 경우 양쪽 설정을 함께 수정하거나 중복 초기 위치 설정을 제거해야 합니다.

### 4. 지도 작성 (필요 시)

Nav2를 정지한 환경에서 LiDAR와 SLAM Toolbox를 실행합니다. 원본 SLAM 설정은 `/scan_fixed`를 구독하므로 보정 노드가 필요합니다.

```bash
python3 ~/scan_fix.py
# 별도 터미널
ros2 launch slam_toolbox online_async_launch.py slam_params_file:=$HOME/slam_params.yaml use_sim_time:=false
# 지도 저장
ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map
```

## 확인 및 테스트 방법

| 확인 항목 | 확인 방법 |
| --- | --- |
| 위치 추정 및 경로 | RViz2에서 지도, 추정 위치, 계획 경로 확인 |
| 신호 인식 | `ros2 topic echo /traffic_signal` 및 `/signal_debug/compressed` 영상 확인 |
| 주행 제어 | 빨간 블록 표시 후 목표 취소, 초록 블록 유지 후 같은 목표로 재출발 확인 |
| 노드 상태 | `ros2 lifecycle get /bt_navigator` 등의 명령으로 활성 상태 확인 |
| 실행 로그 | 로봇 컨테이너의 `~/logs/` 확인 |

## 알려진 한계

- 조명이나 배경 색상에 따라 HSV 인식이 달라질 수 있어 현장에 맞춘 임계값 조정이 필요합니다.
- 원본 미션 코드에는 재출발 후 4초 동안 RED 판단을 무시하는 구간이 있습니다. 해당 구간에도 신호 수신 중단 여부는 확인하지만 새로운 빨간 신호를 즉시 반영하지 못할 수 있습니다.
- 속도 변환 노드는 `/cmd_vel_smoothed`를 직접 사용하므로 collision monitor를 우회합니다. 스캔 배열의 자르기 및 무한대 채우기 또한 원본 지도 작성 과정의 임시 보정이며, 장애물 정보를 손실할 수 있습니다.
- 교육용 시연 코드로서 안전 인증이나 정량적 정지 거리·성공률 검증을 대신하지 않습니다. 실기 재현은 통제된 환경에서 물리적 비상 정지 수단을 준비한 뒤 진행해야 합니다.

원본 프로젝트: [VESTA Labs](https://github.com/yujun3158/VESTA_Labs)
