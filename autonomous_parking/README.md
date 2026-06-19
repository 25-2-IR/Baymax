# autonomous_parking 패키지

## 프로젝트 정보

| 항목 | 내용 |
|------|------|
| 팀명 | Baymax |
| 팀원 | 2391007 인공지능학과 김민정, 2391017 인공지능학과 이윤지 |
| 간단한 프로젝트 설명 | 주차 슬롯 유형(일반/장애인 전용) 분류와 사용자 자격 기반 필터링을 자율 주행 및 주차 파이프라인에 통합한 ROS 2 시뮬레이션 프로젝트 |
| 역할 분담 | 김민정: YOLOv8 기반 차량 감지/점유 판단 및 학습 데이터 관리, 문서 정리 / 이윤지: ROS 2-Gazebo-Nav2 연동, 주차 상태 머신 및 launch 구성, 시뮬레이션 환경 구축 |
| AI 사용 여부 및 사용 내용 | 사용함. YOLOv8을 활용해 카메라 이미지에서 차량을 감지하고 슬롯 점유 여부를 판단했으며, ChatGPT/Codex를 README 정리와 코드 점검 보조에 사용 |
| 참고한 자료 링크 | [ROS 2 Humble Docs](https://docs.ros.org/en/humble/), [Navigation2 Docs](https://docs.nav2.org/), [Gazebo Classic Tutorials](https://classic.gazebosim.org/tutorials), [Ultralytics YOLO Docs](https://docs.ultralytics.com/) |
| 유튜브 링크 |  |
| 깃허브 링크 | [26-1-IR/Baymax-IR](https://github.com/26-1-IR/Baymax-IR) |

---

ROS 2 Humble `ament_python` 기반 자율 주차 패키지입니다. 루트 [README.md](../README.md)에 전체 실행 방법과 노드 설명이 정리되어 있습니다.

## 실제 실행 파일

`setup.py`의 `console_scripts` 기준으로 아래 모듈이 빌드됩니다.

| 실행 이름 | 실제 파일 |
|-----------|-----------|
| `parking_node` | `autonomous_parking/parking_node.py` |
| `vision_node` | `autonomous_parking/vision_node.py` |
| `decision_node` | `autonomous_parking/decision_node.py` |


## 실행

```bash
cd ~/IL
colcon build --symlink-install --packages-select autonomous_parking
source install/setup.bash
ros2 launch autonomous_parking parking_sim.launch.py
```

기본 실행에서는 시작 전에 설정 GUI가 열립니다. GUI에서 일반 슬롯 주차와 장애인 전용 슬롯 우선 배정 중 하나를 고를 수 있고, YOLOv8 `.pt` 모델 경로도 직접 입력하거나 파일 선택으로 지정할 수 있습니다. 모델 경로를 비워두면 패키지 내 `models/best.pt`를 자동 탐지하고, 없으면 `slot_metadata.yaml`의 메타데이터를 사용합니다.

터미널에서 바로 조건을 넘기고 싶으면 GUI를 끄고 실행합니다.

```bash
ros2 launch autonomous_parking parking_sim.launch.py \
  show_config_gui:=false \
  user_credential:=general
```

```bash
ros2 launch autonomous_parking parking_sim.launch.py \
  show_config_gui:=false \
  user_credential:=handicapped
```

Gazebo + 노드 3개 + rqt_graph를 한 번에 실행 (`show_rqt_graph:=true`):

```bash
ros2 launch autonomous_parking parking_sim.launch.py \
  show_config_gui:=false \
  show_rqt_graph:=true \
  user_credential:=general
```

rqt_graph는 노드가 모두 연결된 뒤 5초 후 자동으로 열립니다. 창 좌상단 ↺ 버튼으로 언제든 새로고침할 수 있습니다.

월드만 확인할 때:

```bash
ros2 launch autonomous_parking world_only.launch.py
```

## 상태 흐름

```text
INIT → ENTER_LOT → OBS_DRIVE → OBS_WAIT
→ LANE_DRIVE → TURN_TO_SLOT → X_ALIGN → PARK_REVERSE → DONE
```

`OBS_DRIVE` 단계는 관측 지점 도착 즉시 양쪽 카메라 기준으로 슬롯을 스캔합니다. `X_ALIGN` 단계에서 x/yaw 오차를 확인한 뒤, `PARK_REVERSE` 단계에서 `/ego/cmd_vel`의 `linear.x`를 음수로 발행해 후진합니다. 주차 완료는 방지턱 접촉 지점에 도달했을 때만 처리합니다.
