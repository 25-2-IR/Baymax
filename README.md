# ROS 2 기반 자율 주차 시스템

## 프로젝트 정보

| 항목 | 내용 |
|------|------|
| 팀명 | Baymax |
| 팀원 | 2391007 인공지능학과 김민정, 2391017 인공지능학과 이윤지 |
| 간단한 프로젝트 설명 | 주차 슬롯 유형(일반/장애인 전용) 분류와 사용자 자격 기반 필터링을 자율 주행 및 주차 파이프라인에 통합한 ROS 2 시뮬레이션 프로젝트 |
| 역할 분담 | 김민정: YOLOv8 기반 차량 감지/점유 판단 및 학습 데이터 관리, 문서 정리 / 이윤지: ROS 2-Gazebo-Nav2 연동, 주차 상태 머신 및 launch 구성, 시뮬레이션 환경 구축 |
| AI 사용 여부 및 사용 내용 | 사용함. YOLOv8을 활용해 카메라 이미지에서 차량을 감지하고 슬롯 점유 여부를 판단했으며, ChatGPT를 README 정리와 코드 점검 보조에 사용 |
| 참고한 자료 링크 | [ROS 2 Humble Docs](https://docs.ros.org/en/humble/), [Navigation2 Docs](https://docs.nav2.org/), [Gazebo Classic Tutorials](https://classic.gazebosim.org/tutorials), [Ultralytics YOLO Docs](https://docs.ultralytics.com/) |
| 유튜브 링크 |  |
| 깃허브 링크 | [26-1-IR/Baymax-IR](https://github.com/26-1-IR/Baymax-IR) |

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
| 비전 | YOLOv8 차량 감지 (점유 판단) + YAML 슬롯 타입 |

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
│   │   ├── slot_metadata.yaml     # 슬롯 좌표, 유형, ROI, 초기 점유 상태 (기본)
│   │   ├── nav2_params.yaml       # Nav2 전체 스택 파라미터
│   │   ├── parking.rviz           # RViz2 설정
│   │   └── maps/                  # 맵별 슬롯 메타데이터
│   │       ├── default.yaml       # 기본 (4/16 점유)
│   │       ├── sparse.yaml        # 한산 (2/16 점유)
│   │       ├── crowded.yaml       # 혼잡 (12/16 점유)
│   │       ├── alternating.yaml   # 체커 (8/16 점유)
│   │       ├── compact.yaml       # 소형 6칸 (6/12 점유)
│   │       └── complex.yaml       # 지하미로 (14/16 점유)
│   ├── launch/
│   │   └── parking_sim.launch.py  # Gazebo + Nav2 + 전체 파이프라인
│   ├── models/
│   │   ├── best.pt                # YOLOv8 가중치 (차량·ISA 마크 감지)
│   │   ├── ego_hatchback/         # 자아 차량 모델
│   │   ├── hatchback/             # 주차 차량 모델 (흰색)
│   │   ├── hatchback_blue/        # 주차 차량 모델 (파란색)
│   │   ├── hatchback_red/         # 주차 차량 모델 (빨간색)
│   │   └── wheel_stopper/         # 방지턱 모델
│   ├── worlds/
│   │   ├── parking_lot.world      # 기본/sparse/crowded/alternating 맵용
│   │   ├── compact_lot.world      # compact 맵용
│   │   └── complex_lot.world      # complex 맵용
│   ├── media/                     # ISA 마커 텍스처
│   ├── requirements.txt
│   ├── setup.py
│   └── package.xml
├── tools/
│   └── save_ros_images_multi.py   # 다중 카메라 이미지 수집 도구 (학습 데이터용)
├── build/                         # colcon 산출물
├── install/                       # colcon 산출물
└── log/                           # 빌드 로그
```

---

## 실행 방법

### 1. 의존성 설치

처음 한 번만 실행합니다.

```bash
cd ~/IL
rosdep install --from-paths autonomous_parking --ignore-src -r -y
pip install -r autonomous_parking/requirements.txt
```

### 2. 빌드

```bash
cd ~/IL
colcon build --symlink-install --packages-select autonomous_parking
source install/setup.bash
```

> 새 터미널을 열 때마다 `source ~/IL/install/setup.bash`를 실행해야 합니다.
> `~/.bashrc`에 추가해두면 편합니다.

### 3. 실행

#### GUI 모드 (기본)

```bash
ros2 launch autonomous_parking parking_sim.launch.py
```

실행하면 설정 창이 열립니다. 슬롯 유형(일반/장애인 우선)과 주차장 맵을 선택한 뒤 **시뮬레이션 시작**을 누르면 Gazebo + Nav2 + RViz2가 함께 뜹니다.

#### CLI 모드 (GUI 없이)

```bash
# 일반 슬롯, 기본 맵
ros2 launch autonomous_parking parking_sim.launch.py \
  show_config_gui:=false \
  user_credential:=general

# 장애인 슬롯 우선, 한산한 맵
ros2 launch autonomous_parking parking_sim.launch.py \
  show_config_gui:=false \
  user_credential:=handicapped \
  map_config:=sparse
```

#### 전체 옵션 한 번에

```bash
ros2 launch autonomous_parking parking_sim.launch.py \
  show_config_gui:=false \
  user_credential:=general \
  map_config:=crowded \
  show_rqt_graph:=true
```

---

## Launch 인자

| 인자 | 기본값 | 설명 |
|------|--------|------|
| `user_credential` | `general` | `general` 또는 `handicapped` |
| `map_config` | `default` | 아래 맵 목록 참고 |
| `yolo_model` | `""` | YOLOv8 `.pt` 경로. 비어 있으면 `models/best.pt` 자동 탐지, 없으면 YAML 점유 상태만 사용 |
| `show_config_gui` | `true` | 실행 전 설정 GUI 표시 여부 |
| `show_rqt_graph` | `false` | 시뮬과 함께 rqt_graph 자동 실행 여부 (5초 딜레이 후 실행) |

### 맵 종류

| `map_config` 값 | 설명 |
|----------------|------|
| `default` | 기본 (16칸 중 4칸 점유) |
| `sparse` | 한산 (16칸 중 2칸 점유) |
| `crowded` | 혼잡 (16칸 중 12칸 점유) |
| `alternating` | 체커보드 패턴 (16칸 중 8칸 점유) |
| `compact` | 소형 주차장 6칸 (12칸 중 6칸 점유) |
| `complex` | 지하 미로형, S자+막다른 골목 (16칸 중 14칸 점유) |

---

## 디버깅

#### 토픽 확인

```bash
ros2 topic echo /parking/target_slot   # 선택된 목표 슬롯
ros2 topic echo /parking/slot_states   # vision_node 슬롯 상태 JSON
ros2 topic echo /ego/cmd_vel           # 로봇 속도 명령
ros2 topic echo /ego/odom              # 로봇 위치
ros2 topic hz /cmd_vel                 # Nav2 제어 주기 확인
```

#### Nav2 상태 확인

```bash
ros2 lifecycle list                    # 모든 Nav2 노드 lifecycle 상태
ros2 lifecycle get /bt_navigator       # bt_navigator 상태 (active여야 정상)
```

#### rqt 시각화

```bash
# 실행 중인 시뮬과 별도 터미널에서
ros2 run rqt_graph rqt_graph
```

#### 프로세스 종료

```bash
pkill -f gzserver; pkill -f gzclient; pkill -f gazebo
```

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
| `OBS_DRIVE` | **Nav2** | 관측 포인트로 이동 후 양쪽 카메라로 슬롯 스캔 트리거 |
| `OBS_WAIT` | — | vision/decision 결과 대기 (10초 timeout 시 다음 관측 포인트로) |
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

관측 트리거를 받으면 슬롯 상태(유형·점유 여부)를 JSON으로 발행합니다.

- **슬롯 유형**: 항상 `slot_metadata.yaml` 기준 (YAML 우선). YOLO ISA 마크 감지는 사용하지 않습니다.
- **점유 판단**: `use_lidar_occupancy=false`(기본)이면 YAML 초기값 사용. `true`이면 LiDAR 거리로 실시간 판단. YOLOv8 모델이 로드된 경우 카메라로 **차량**을 감지해 점유 표시를 추가합니다.
- **이미지 처리**: NumPy로 직접 ROS `Image` 메시지를 BGR 배열로 변환합니다.

| 방향 | 토픽 | 타입 |
|------|------|------|
| Subscribe | `/ego/camera/image_raw` | `sensor_msgs/Image` |
| Subscribe | `/ego/camera_left/image_raw` | `sensor_msgs/Image` |
| Subscribe | `/ego/camera_right/image_raw` | `sensor_msgs/Image` |
| Subscribe | `/ego/scan` | `sensor_msgs/LaserScan` |
| Subscribe | `/ego/odom` | `nav_msgs/Odometry` |
| Subscribe | `/parking/obs_trigger` | `std_msgs/Bool` |
| Publish | `/parking/slot_states` | `std_msgs/String` JSON |

| 파라미터 | 기본값 | 설명 |
|----------|--------|------|
| `yolo_model` | `""` | YOLOv8 `.pt` 경로 |
| `use_lidar_occupancy` | `false` | LiDAR 기반 점유 판단 활성화 여부 |

### `decision_node`

`/parking/slot_states`를 받아 사용자 자격에 맞는 빈 슬롯을 선택합니다. `/parking/obs_trigger`를 수신하면 다음 관측 사이클을 위해 선택 상태를 초기화합니다.

| 방향 | 토픽 | 타입 |
|------|------|------|
| Subscribe | `/parking/slot_states` | `std_msgs/String` JSON |
| Subscribe | `/parking/obs_trigger` | `std_msgs/Bool` |
| Publish | `/parking/target_slot` | `std_msgs/String` |
| Publish | `/parking/no_slot` | `std_msgs/Bool` |

선택 순서:
1. 점유 슬롯 제외
2. `general` 사용자는 장애인 전용 슬롯 제외
3. `handicapped` 사용자는 장애인 전용 슬롯 우선
4. 진입점 `x=-10.5`와 가까운 슬롯 선택

### `cmd_vel_relay`

Nav2 controller_server가 발행하는 `/cmd_vel`을 로봇이 구독하는 `/ego/cmd_vel`로 중계합니다.

---

## 차량 및 센서

`ego_hatchback`은 `/ego/cmd_vel`을 받는 planar 이동 차량 모델입니다. `planar_move` 플러그인이 `odom → chassis` TF와 `/ego/odom`을 발행하며, `lidar_link_tf` 노드가 `chassis → lidar_link` 정적 TF를 발행합니다. 후진 주차 단계에서는 `parking_node`가 `linear.x < 0`을 발행하고, 측면 보정은 `linear.y`(lateral)로 처리합니다.

| 센서 | 위치 | 토픽 |
|------|------|------|
| 2D LiDAR | 지붕, 360도 | `/ego/scan` |
| 전방 카메라 | 전방, 하향 틸트 | `/ego/camera/image_raw` |
| 좌측 카메라 | 좌측면 | `/ego/camera_left/image_raw` |
| 우측 카메라 | 우측면 | `/ego/camera_right/image_raw` |
| IMU | 차체 중앙 | `/ego/imu` |

---

## 슬롯 구성

- 총 16개 슬롯: A1-A8 (북쪽, y≈+6.25), B1-B8 (남쪽, y≈-6.25)
- 장애인 전용: A1, A2, B1, B2
- 일반: A3-A8, B3-B8
- 기본 맵 초기 점유: A4, A7, B3, B6

```text
     A1   A2   A3   A4   A5   A6   A7   A8
     HC   HC   GN  [GN]  GN   GN  [GN]  GN
 ←━━━━━━━━━━━━━━━ 레인 (y=0) ━━━━━━━━━━━━━━━→
     HC   HC  [GN]  GN   GN  [GN]  GN   GN
     B1   B2   B3   B4   B5   B6   B7   B8
```

`HC` = 장애인 전용, `GN` = 일반, `[GN]` = 초기 점유

---

## YOLO 학습 데이터 수집

새 학습 데이터를 수집할 때는 `tools/save_ros_images_multi.py`를 사용합니다.

```bash
# 시뮬레이션 실행 상태에서 별도 터미널로
python3 tools/save_ros_images_multi.py
# ENTER: 세 카메라 동시 저장 / q + ENTER: 종료
```

저장 경로는 스크립트 내 `save_dir` 값을 직접 수정해 사용합니다.

학습된 가중치는 `autonomous_parking/models/best.pt`에 덮어쓰면 다음 launch 시 자동으로 로드됩니다.

---

## 작성자

- Yoonji Lee (yoonjileedev@gmail.com)
- Minjeong Kim (laputais@ewhain.net)
