# ROS 2 기반 자율 주차 시스템

**2391007 인공지능학과 김민정 · 2391017 인공지능학과 이윤지**

주차 슬롯 유형(일반/장애인 전용) 분류와 사용자 자격 기반 필터링을 자율 주행·주차 파이프라인에 통합한 ROS 2 시뮬레이션 프로젝트입니다.

> ROS 2 Humble, `ament_python`, Python 노드, `colcon build --symlink-install`, `source install/setup.bash` 흐름을 따릅니다. 시뮬레이션은 Gazebo Classic(`gazebo_ros`) + `parking_lot.world` 기반이며, 경로 계획·추종에 **Nav2**를 사용합니다.

---

## 환경

| 항목 | 버전/방식 |
|------|-----------|
| OS | Ubuntu 22.04 |
| ROS | ROS 2 Humble |
| 빌드 시스템 | `ament_python` |
| 시뮬레이터 | Gazebo Classic (`gazebo_ros`) |
| Python | 3.10 |
| 내비게이션 | Nav2 (NavigateToPose action) |
| 비전 | YOLOv8 선택 사용, 없으면 YAML fallback |

---

## 구조

```text
IL/
├── autonomous_parking/
│   ├── autonomous_parking/
│   │   ├── parking_node.py        # 상태 머신 기반 주차 컨트롤러 (Nav2 통합)
│   │   ├── vision_node.py         # 카메라/라이다 기반 슬롯 상태 발행
│   │   ├── decision_node.py       # 사용자 자격 기반 슬롯 선택
│   │   └── cmd_vel_relay.py       # Nav2 /cmd_vel → /ego/cmd_vel 릴레이
│   ├── config/
│   │   ├── slot_metadata.yaml     # 슬롯 좌표, 유형, ROI, 초기 점유 상태
│   │   └── nav2_params.yaml       # Nav2 전체 스택 파라미터
│   ├── launch/
│   │   └── parking_sim.launch.py  # Gazebo + Nav2 + 전체 파이프라인
│   ├── models/                    # ego_hatchback, 주차 차량, 방지턱 모델
│   ├── worlds/
│   │   └── parking_lot.world
│   ├── media/                     # ISA 마커 텍스처
│   ├── setup.py
│   └── package.xml
├── build/                         # colcon 산출물
├── docs/
│   └── images/                    # README 이미지
├── install/                       # colcon 산출물
└── log/                           # 빌드 로그
```

---

## 빌드 및 실행

```bash
cd ~/IL
colcon build --symlink-install
source install/setup.bash
```

전체 파이프라인 실행:

```bash
ros2 launch autonomous_parking parking_sim.launch.py
```

실행하면 설정 GUI가 열리고, 일반 슬롯 또는 장애인 전용 슬롯 우선 배정을 선택합니다.

GUI 없이 바로 실행:

```bash
# 일반 슬롯
ros2 launch autonomous_parking parking_sim.launch.py \
  show_config_gui:=false user_credential:=general

# 장애인 전용 슬롯 우선
ros2 launch autonomous_parking parking_sim.launch.py \
  show_config_gui:=false user_credential:=handicapped
```

YOLOv8 모델 사용:

```bash
ros2 launch autonomous_parking parking_sim.launch.py \
  yolo_model:=/path/to/best.pt
```

---

## Launch 인자

| 인자 | 기본값 | 설명 |
|------|--------|------|
| `user_credential` | `general` | `general` 또는 `handicapped` |
| `yolo_model` | `""` | YOLOv8 `.pt` 경로. 비어 있으면 YAML 메타데이터 사용 |
| `show_config_gui` | `true` | 실행 전 설정 GUI 표시 여부 |

---

## 아키텍처

### 전체 흐름

```
Gazebo (ego_hatchback)
  └─ planar_move plugin
       ├─ publishes: /ego/odom, TF(odom→chassis)
       └─ subscribes: /ego/cmd_vel

Nav2 Stack
  ├─ bt_navigator       ← NavigateToPose action server
  ├─ planner_server     ← NavFn (A*)
  ├─ controller_server  ← Regulated Pure Pursuit
  ├─ behavior_server    ← spin / backup / wait
  └─ publishes: /cmd_vel

cmd_vel_relay           ← /cmd_vel → /ego/cmd_vel

lidar_link_tf           ← static TF chassis→lidar_link (z=1.5m)

parking_node  ──Nav2 goal──▶ bt_navigator (ENTER_LOT / OBS_DRIVE / LANE_DRIVE)
              ──direct cmd──▶ /ego/cmd_vel (TURN_TO_SLOT / X_ALIGN / PARK_REVERSE)
```

### cmd_vel 흐름

```
[Nav2 상태] controller_server → /cmd_vel → cmd_vel_relay → /ego/cmd_vel
[직접 제어] parking_node                               → /ego/cmd_vel
```

Nav2가 경로 추종 중일 때는 controller_server가 `/cmd_vel`을 발행하고, 정밀 기동(회전·후진 주차) 시에는 parking_node가 `/ego/cmd_vel`에 직접 씁니다. 두 구간은 서로 겹치지 않습니다.

---

## 노드

### `parking_node`

상태 머신으로 관측, 슬롯 접근, 후방 주차를 수행합니다. **ENTER_LOT / OBS_DRIVE / LANE_DRIVE**는 Nav2 `NavigateToPose` action을 통해 이동하고, 이후 단계는 직접 cmd_vel을 발행합니다.

```text
INIT → ENTER_LOT → OBS_DRIVE → OBS_WAIT
     → LANE_DRIVE → TURN_TO_SLOT → X_ALIGN → PARK_REVERSE → DONE
```

| 상태 | 제어 | 설명 |
|------|------|------|
| `INIT` | — | 첫 odometry 수신 대기 |
| `ENTER_LOT` | **Nav2** | 진입점 `(-10.5, 0.0)`으로 이동 |
| `OBS_DRIVE` | **Nav2** | 관측 포인트로 이동 후 카메라 스캔 트리거 |
| `OBS_WAIT` | — | vision/decision 결과 대기 |
| `LANE_DRIVE` | **Nav2** | y=0 레인 위 목표 슬롯 x좌표까지 이동 |
| `TURN_TO_SLOT` | 직접 | 후진 주차를 위해 슬롯 반대 방향으로 회전 |
| `X_ALIGN` | 직접 | 슬롯 중심 x좌표 정렬 확인, 오차 초과 시 LANE_DRIVE 재시도 |
| `PARK_REVERSE` | 직접 | `linear.x < 0`으로 후진 진입, 방지턱 접촉 시 완료 |
| `DONE` | — | 정지 유지 |

| 방향 | 토픽 | 타입 |
|------|------|------|
| Subscribe | `/ego/odom` | `nav_msgs/Odometry` |
| Subscribe | `/ego/scan` | `sensor_msgs/LaserScan` |
| Subscribe | `/parking/target_slot` | `std_msgs/String` |
| Subscribe | `/parking/no_slot` | `std_msgs/Bool` |
| Publish | `/ego/cmd_vel` | `geometry_msgs/Twist` |
| Publish | `/parking/obs_trigger` | `std_msgs/Bool` |
| Action | `navigate_to_pose` | `nav2_msgs/NavigateToPose` |

### `vision_node`

관측 트리거를 받으면 슬롯 상태를 발행합니다. YOLOv8 모델이 있으면 LiDAR로 점유 여부를 갱신하고 ISA 마크를 감지하며, 모델이 없으면 `slot_metadata.yaml`의 슬롯 유형과 점유 상태를 그대로 사용합니다.

| 방향 | 토픽 | 타입 |
|------|------|------|
| Subscribe | `/ego/camera/image_raw` | `sensor_msgs/Image` |
| Subscribe | `/ego/camera_left/image_raw` | `sensor_msgs/Image` |
| Subscribe | `/ego/camera_right/image_raw` | `sensor_msgs/Image` |
| Subscribe | `/ego/scan` | `sensor_msgs/LaserScan` |
| Subscribe | `/ego/odom` | `nav_msgs/Odometry` |
| Subscribe | `/parking/obs_trigger` | `std_msgs/Bool` |
| Publish | `/parking/slot_states` | `std_msgs/String` JSON |

### `decision_node`

`/parking/slot_states`를 받아 사용자 자격에 맞는 빈 슬롯을 선택합니다.

| 방향 | 토픽 | 타입 |
|------|------|------|
| Subscribe | `/parking/slot_states` | `std_msgs/String` JSON |
| Publish | `/parking/target_slot` | `std_msgs/String` |
| Publish | `/parking/no_slot` | `std_msgs/Bool` |

선택 순서:

1. 점유 슬롯 제외
2. `general` 사용자는 장애인 전용 슬롯 제외
3. `handicapped` 사용자는 장애인 전용 슬롯 우선
4. 진입점 `x=-10.5`와 가까운 슬롯 선택

### `cmd_vel_relay`

Nav2 controller_server가 발행하는 `/cmd_vel`을 로봇이 구독하는 `/ego/cmd_vel`로 중계합니다. `PARK_REVERSE` 등 직접 제어 구간에는 Nav2 goal이 없으므로 충돌 없이 동작합니다.

---

## 노드/토픽 시각화

```bash
source ~/IL/install/setup.bash
ros2 run rqt_graph rqt_graph
```

![rqt graph](docs/images/rqt_graph.png)

터미널에서 토픽 확인:

```bash
ros2 topic list
ros2 topic info /parking/target_slot
ros2 topic echo /parking/target_slot
```

Nav2 상태 확인:

```bash
ros2 lifecycle list
ros2 topic hz /cmd_vel
```

---

## 차량 및 센서

`ego_hatchback`은 `/ego/cmd_vel`을 받는 planar 이동 차량 모델입니다. `planar_move` 플러그인이 `odom → chassis` TF와 `/ego/odom`을 발행하며, `lidar_link_tf` 노드가 `chassis → lidar_link` 정적 TF를 발행합니다.

| 센서 | 위치 | 토픽 |
|------|------|------|
| 2D LiDAR | 지붕, 360도 | `/ego/scan` |
| 전방 카메라 | 전방, 하향 틸트 | `/ego/camera/image_raw` |
| 좌측 카메라 | 좌측면 | `/ego/camera_left/image_raw` |
| 우측 카메라 | 우측면 | `/ego/camera_right/image_raw` |
| IMU | 차체 중앙 | `/ego/imu` |

---

## 슬롯 구성

- 총 16개 슬롯: A1-A8, B1-B8
- 장애인 전용: A1, A2, B1, B2
- 일반: A3-A8, B3-B8
- 초기 점유: A4, A7, B3, B6

```text
     A1   A2   A3   A4   A5   A6   A7   A8
     HC   HC   GN  [GN]  GN   GN  [GN]  GN
 ←━━━━━━━━━━━━━━━ 레인 (y=0) ━━━━━━━━━━━━━━━→
     HC   HC  [GN]  GN   GN  [GN]  GN   GN
     B1   B2   B3   B4   B5   B6   B7   B8
```

`HC` = 장애인 전용, `GN` = 일반, `[GN]` = 초기 점유

---

## 자주 쓰는 명령

```bash
cd ~/IL
colcon build --symlink-install
source install/setup.bash
ros2 launch autonomous_parking parking_sim.launch.py user_credential:=general
```

```bash
ros2 topic echo /ego/cmd_vel
ros2 topic echo /ego/odom
ros2 topic echo /parking/target_slot
```

```bash
pkill -f gazebo
pkill -f gzserver
pkill -f gzclient
```

---

## 작성자

- Yoonji Lee (yoonjileedev@gmail.com)
- Minjeong Kim (laputais@ewhain.net)
