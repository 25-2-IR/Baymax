
import json
import math
import os
from collections import deque

import cv2
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32, Bool
from sensor_msgs.msg import Image, LaserScan
from nav_msgs.msg import Odometry
from ament_index_python.packages import get_package_share_directory
from visualization_msgs.msg import Marker, MarkerArray

try:
    from ultralytics import YOLO
    YOLO_OK = True
    YOLO_IMPORT_ERROR = ''
except ImportError as e:
    YOLO_OK = False
    YOLO_IMPORT_ERROR = str(e)

OCCUPANCY_MARGIN = 0.8  # m — 슬롯 중심까지 거리에서 차감하는 hit 판정 여유
_N_LIDAR_RAYS  = 7     # 슬롯 너비 방향으로 샘플링할 ray 수
_HIT_RATIO     = 0.35  # 이 비율 이상이 hit이면 점유로 판정
_VOTE_WINDOW    = 5    # 시간 평활화: 최근 N 프레임 투표
_VOTE_THRESHOLD = 0.5  # 과반 이상이면 점유로 확정
# 이 거리(m) 초과인 슬롯은 LiDAR 점유 판정 스킵 — 원거리에서는 벽/장애물이
# 슬롯 ray를 모두 차단해 false positive가 발생하므로
_MAX_LIDAR_SLOT_DIST = 10.0
# YOLO 슬롯 매칭 거리 범위 — 너무 가까우면 투영 오차 + 인접 차량 오매칭,
# 너무 멀면 카메라 해상도 부족
_MIN_YOLO_SLOT_DIST = 4.0   # m 이하는 close-range false positive 가능성 높음
_MAX_YOLO_SLOT_DIST = 25.0  # m 초과는 픽셀 크기가 너무 작아 신뢰도 낮음

# ── 레인 감지 파라미터 ─────────────────────────────────────────────────────
# 전방 카메라 이미지에서 ROI로 잘라낼 세로 범위 (비율, 0.0=상단 / 1.0=하단)
_LANE_ROI_TOP    = 0.55   # 상단 55%는 하늘/주차장 상부 → 제외
_LANE_ROI_BOTTOM = 0.85   # 하단 85% 아래는 차체 후드 → 제외
# Hough 파라미터
_LANE_CANNY_LO   = 40
_LANE_CANNY_HI   = 120
_LANE_HOUGH_THR  = 40     # 최소 교차점 수
_LANE_MIN_LEN    = 40     # 최소 선분 길이 (px)
_LANE_MAX_GAP    = 20     # 최대 선분 간격 (px)
# 유효 기울기 범위: 너무 수평(차선 외 잡음) 또는 수직(기둥 등) 제외
_LANE_SLOPE_MIN  = 0.25
_LANE_SLOPE_MAX  = 3.0

# Camera parameters from ego_hatchback/model.sdf
# pos_robot: (x, y, z) in robot/chassis frame
# cam_yaw: camera yaw relative to robot (front=0, left=+90°, right=-90°)
# pitch: downward tilt (rad)
# hfov: horizontal field of view (rad)
_CAM_CFG = {
    'front': {
        'pos_robot': (2.0, 0.0, 1.0),
        'cam_yaw':   0.0,
        'pitch':     0.35,
        'hfov':      1.3962634,
    },
    'left': {
        'pos_robot': (0.0, 0.95, 1.1),
        'cam_yaw':   math.pi / 2,
        'pitch':     0.15,
        'hfov':      math.pi / 2,
    },
    'right': {
        'pos_robot': (0.0, -0.95, 1.1),
        'cam_yaw':   -math.pi / 2,
        'pitch':     0.15,
        'hfov':      math.pi / 2,
    },
}
_IMG_W, _IMG_H = 640, 480
_MAX_MATCH_PX  = 80    # 감지 픽셀과 투영 픽셀의 최대 허용 거리 (px)


class VisionNode(Node):
    def __init__(self):
        super().__init__('vision_node')

        self.declare_parameter('yolo_model', '')
        self.declare_parameter('slot_metadata_file', '')
        self.declare_parameter('use_lidar_occupancy', True)

        model_path = self.get_parameter('yolo_model').value
        self.use_lidar_occupancy = bool(self.get_parameter('use_lidar_occupancy').value)

        pkg = get_package_share_directory('autonomous_parking')
        metadata_file = self.get_parameter('slot_metadata_file').value
        if not metadata_file:
            metadata_file = os.path.join(pkg, 'config', 'slot_metadata.yaml')
        self.get_logger().info(f'슬롯 메타데이터: {metadata_file}')
        with open(metadata_file) as f:
            data = yaml.safe_load(f)

        self.base_slots = {s['id']: dict(s) for s in data['slots']}
        self.slots = {sid: dict(s) for sid, s in self.base_slots.items()}


        self.model = None
        self.get_logger().info(f'yolo_model parameter: "{model_path}"')
        self.get_logger().info(f'YOLO_OK: {YOLO_OK}')
        self.get_logger().info(f'use_lidar_occupancy: {self.use_lidar_occupancy}')

        if not YOLO_OK:
            self.get_logger().warning(f'ultralytics import 실패: {YOLO_IMPORT_ERROR}')
        elif not model_path:
            self.get_logger().warning('yolo_model 파라미터가 비어 있음')
        elif not os.path.isfile(model_path):
            self.get_logger().warning(f'모델 파일이 존재하지 않음: {model_path}')
        else:
            try:
                self.model = YOLO(model_path)
                self.get_logger().info(f'YOLOv8 model 로드 완료: {model_path}')
            except Exception as e:
                self.get_logger().error(f'YOLO model 로드 실패: {e}')
                self.model = None

        self.images = {
            'front': None,
            'left': None,
            'right': None,
        }
        self._last_auto_pub = 0.0
        self._occ_votes = {sid: deque(maxlen=_VOTE_WINDOW) for sid in self.base_slots}

        self.ranges = None
        self.angle_min = -math.pi
        self.angle_inc = 2 * math.pi / 360.0
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.odom_ok = False

        self.create_subscription(Image, '/ego/camera/image_raw', self._mk_image_cb('front'), 10)
        self.create_subscription(Image, '/ego/camera_left/image_raw', self._mk_image_cb('left'), 10)
        self.create_subscription(Image, '/ego/camera_right/image_raw', self._mk_image_cb('right'), 10)
        self.create_subscription(LaserScan, '/ego/scan', self._scan_cb, 10)
        self.create_subscription(Odometry, '/ego/odom', self._odom_cb, 10)

        self.pub = self.create_publisher(String, '/parking/slot_states', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/parking/slot_markers', 10)
        self.lane_offset_pub = self.create_publisher(Float32, '/parking/lane_offset', 10)
        self.lane_valid_pub  = self.create_publisher(Bool,    '/parking/in_lane', 10)
        self._slot_id_map = {sid: i for i, sid in enumerate(sorted(self.slots.keys()))}
        self._parking_done = False
        self.create_subscription(String, '/parking/result', self._result_cb, 10)
        self.create_timer(0.02, self._tick)
        # 레인 감지는 카메라 프레임마다 실행 (슬롯 1초 주기와 분리)
        self.create_timer(0.1, self._tick_lane)

        self.get_logger().info('Vision node 시작')

    def _mk_image_cb(self, key):
        def _cb(msg):
            self.images[key] = msg
        return _cb

    def _scan_cb(self, msg):
        self.ranges = list(msg.ranges)
        self.angle_min = msg.angle_min
        self.angle_inc = msg.angle_increment

    def _odom_cb(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.robot_yaw = math.atan2(siny, cosy)
        self.odom_ok = True

    def _result_cb(self, msg):
        if self._parking_done:
            return
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        self._parking_done = True
        sep = '=' * 52
        self.get_logger().info(sep)
        self.get_logger().info('  [vision_node] 주차 완료 — 발행 중단')
        occupied = [sid for sid, s in self.slots.items() if s.get('occupied')]
        self.get_logger().info(f'  점유 슬롯: {sorted(occupied)}')
        self.get_logger().info(f'  결과: {data}')
        self.get_logger().info(sep)

    def _tick(self):
        if self._parking_done:
            return
        now = self.get_clock().now().nanoseconds / 1e9

        # 1초마다 자동 발행 (YAML·YOLO 공통)
        if now - self._last_auto_pub < 1.0:
            return
        self._last_auto_pub = now

        # 매 관측마다 YAML 기본 상태로 초기화
        self.slots = {sid: dict(s) for sid, s in self.base_slots.items()}

        available = [k for k, v in self.images.items() if v is not None]

        # YOLO가 있으면 1차, LiDAR는 보조(OR-only)
        # YOLO가 없으면 LiDAR가 단독 1차 (기존 동작 유지)
        yolo_ran = False
        if self.model is not None and available:
            self._run_yolo(available)
            yolo_ran = True

        if self.use_lidar_occupancy:
            self._check_occupancy_lidar(supplement=yolo_ran)
        else:
            self.get_logger().debug('LiDAR occupancy 비활성화 — YAML occupied 사용')

        # 투표 기반 평활화: 프레임 단위 노이즈 제거
        for sid, slot in self.slots.items():
            self._occ_votes[sid].append(slot['occupied'])
            votes = self._occ_votes[sid]
            slot['occupied'] = (sum(votes) / len(votes)) >= _VOTE_THRESHOLD

        self._publish(self.slots)

    def _image_msg_to_bgr(self, msg: Image):
        enc = msg.encoding.lower()

        if enc in ('bgr8', 'rgb8'):
            channels = 3
        elif enc in ('bgra8', 'rgba8'):
            channels = 4
        elif enc in ('mono8', '8uc1'):
            channels = 1
        else:
            raise ValueError(f'지원하지 않는 image encoding: {msg.encoding}')

        raw = np.frombuffer(msg.data, dtype=np.uint8)

        row_stride = msg.step
        expected = msg.height * row_stride
        if raw.size < expected:
            raise ValueError(f'이미지 버퍼 크기 부족: got={raw.size}, expected>={expected}')

        raw = raw[:expected].reshape((msg.height, row_stride))
        pixel_bytes = msg.width * channels
        raw = raw[:, :pixel_bytes]

        if channels == 1:
            img = raw.reshape((msg.height, msg.width))
            return np.stack([img, img, img], axis=-1)

        img = raw.reshape((msg.height, msg.width, channels))

        if enc == 'bgr8':
            return img.copy()
        if enc == 'rgb8':
            return img[:, :, ::-1].copy()
        if enc == 'bgra8':
            return img[:, :, :3].copy()
        if enc == 'rgba8':
            return img[:, :, [2, 1, 0]].copy()

        raise ValueError(f'처리하지 못한 encoding: {msg.encoding}')

    def _lidar_range(self, robot_angle):
        if not self.ranges:
            return float('inf')
        idx = round((robot_angle - self.angle_min) / self.angle_inc)
        idx = max(0, min(len(self.ranges) - 1, idx))
        r = self.ranges[idx]
        return float('inf') if (math.isnan(r) or math.isinf(r)) else r

    def _check_occupancy_lidar(self, supplement: bool = False):
        """LiDAR로 슬롯 점유 판정.

        supplement=True(YOLO 보조 모드): LiDAR가 occupied로 판정할 때만
        슬롯 상태를 갱신하고, YOLO가 이미 occupied로 표시한 슬롯은 건드리지 않음.
        supplement=False(LiDAR 단독 모드): 결과를 그대로 덮어씀.
        """
        if not self.odom_ok or self.ranges is None:
            self.get_logger().warning('LiDAR 점유 확인 불가 — odometry 또는 scan 미수신')
            return

        for sid, slot in self.slots.items():
            dist_to_slot = math.hypot(
                slot['center_x'] - self.robot_x,
                slot['center_y'] - self.robot_y,
            )
            if dist_to_slot > _MAX_LIDAR_SLOT_DIST:
                self.get_logger().debug(
                    f'LiDAR 스킵 [{sid}]: 슬롯까지 거리 {dist_to_slot:.1f}m > {_MAX_LIDAR_SLOT_DIST}m'
                )
                continue

            w = float(slot.get('width', 2.8))
            slot_yaw = float(slot.get('yaw', 0.0))

            # slot yaw는 depth(진입) 방향 → 너비 방향은 +90°
            lat_x = math.cos(slot_yaw + math.pi / 2)
            lat_y = math.sin(slot_yaw + math.pi / 2)

            hits = 0
            for i in range(_N_LIDAR_RAYS):
                # 너비 방향으로 -0.5w ~ +0.5w 균등 샘플
                t = i / (_N_LIDAR_RAYS - 1) - 0.5
                sx = slot['center_x'] + t * w * lat_x
                sy = slot['center_y'] + t * w * lat_y

                dx = sx - self.robot_x
                dy = sy - self.robot_y
                d_to_point = math.hypot(dx, dy)

                angle_world = math.atan2(dy, dx)
                angle_robot = math.atan2(
                    math.sin(angle_world - self.robot_yaw),
                    math.cos(angle_world - self.robot_yaw),
                )
                lidar_d = self._lidar_range(angle_robot)

                # 샘플 포인트 앞에 장애물이 있으면 hit (차량 앞면이 슬롯 중심보다 로봇 쪽에 가까움)
                if lidar_d < (d_to_point - OCCUPANCY_MARGIN):
                    hits += 1

            occupied = (hits / _N_LIDAR_RAYS) >= _HIT_RATIO

            if supplement:
                # 보조 모드: LiDAR가 occupied일 때만 추가, YOLO 결과(occupied=True)는 유지
                self.slots[sid]['occupied'] = self.slots[sid]['occupied'] or occupied
            else:
                self.slots[sid]['occupied'] = occupied

            self.get_logger().debug(
                f'LiDAR occupancy [{sid}]: {hits}/{_N_LIDAR_RAYS} hits → '
                f'{"occupied" if occupied else "free"}'
                + (' (supplement)' if supplement else '')
            )

    def _run_yolo(self, camera_keys):
        for key in camera_keys:
            msg = self.images[key]
            if msg is None:
                continue

            try:
                bgr = self._image_msg_to_bgr(msg)
                results = self.model.predict(source=bgr, conf=0.50, imgsz=960, verbose=False)
            except Exception as e:
                self.get_logger().error(f'YOLO 처리 실패 [{key}]: {e}')
                continue

            for r in results:
                for box in r.boxes:
                    cls = int(box.cls[0])
                    conf = float(box.conf[0])
                    cx = float((box.xyxy[0][0] + box.xyxy[0][2]) / 2.0)
                    cy = float((box.xyxy[0][1] + box.xyxy[0][3]) / 2.0)

                    if cls == 0:  # ISA mark — 타입은 YAML 메타데이터 사용
                        self.get_logger().debug(
                            f'ISA mark 스킵 (YAML 타입 우선): camera={key}, conf={conf:.2f}'
                        )
                        continue

                    # 차량 감지 → 슬롯 점유 표시
                    slot_id = self._match_object_to_slot(key, cx, cy)
                    if slot_id is None:
                        self.get_logger().debug(
                            f'vehicle 미매칭: camera={key}, conf={conf:.2f}, '
                            f'cx={cx:.1f}, cy={cy:.1f}'
                        )
                        continue

                    self.slots[slot_id]['occupied'] = True
                    self.get_logger().info(
                        f'YOLO vehicle 감지: slot {slot_id} → occupied '
                        f'(camera={key}, conf={conf:.2f}, cx={cx:.1f}, cy={cy:.1f})'
                    )

    def _project_slot_to_pixel(self, camera_key, slot):
        """슬롯 중심 3D 좌표를 카메라 픽셀로 투영. 화면 밖이면 None."""
        cfg = _CAM_CFG[camera_key]

        # 카메라 월드 위치 (robot frame offset → world frame)
        cr, sr = math.cos(self.robot_yaw), math.sin(self.robot_yaw)
        px, py, pz = cfg['pos_robot']
        cam_wx = self.robot_x + cr * px - sr * py
        cam_wy = self.robot_y + sr * px + cr * py
        cam_wz = pz

        # 카메라→슬롯 벡터 (world frame, 슬롯은 z=0 지면)
        dx = slot['center_x'] - cam_wx
        dy = slot['center_y'] - cam_wy
        dz = -cam_wz

        # 카메라 기저 벡터 (world frame)
        ty = self.robot_yaw + cfg['cam_yaw']
        p  = cfg['pitch']
        fwd   = ( math.cos(ty) * math.cos(p),  math.sin(ty) * math.cos(p), -math.sin(p))
        right = ( math.sin(ty),               -math.cos(ty),                0.0)
        down  = (-math.cos(ty) * math.sin(p), -math.sin(ty) * math.sin(p), -math.cos(p))

        depth = dx * fwd[0] + dy * fwd[1] + dz * fwd[2]
        if depth <= 0.3:
            return None

        f = (_IMG_W / 2) / math.tan(cfg['hfov'] / 2)
        u = int(_IMG_W / 2 + f * (dx * right[0] + dy * right[1] + dz * right[2]) / depth)
        v = int(_IMG_H / 2 + f * (dx * down[0]  + dy * down[1]  + dz * down[2])  / depth)

        return (u, v) if (0 <= u < _IMG_W and 0 <= v < _IMG_H) else None

    def _match_object_to_slot(self, camera_key, cx, cy):
        """감지된 픽셀(cx, cy)과 투영된 슬롯 중심 중 가장 가까운 슬롯 반환.

        거리 범위 필터:
          < _MIN_YOLO_SLOT_DIST → 너무 가까워 투영 오차 크고 인접 차량 오매칭 빈번
          > _MAX_YOLO_SLOT_DIST → 너무 멀어 픽셀 해상도 부족
        """
        best_id, best_dist = None, float('inf')
        for slot in self.slots.values():
            robot_to_slot = math.hypot(
                slot['center_x'] - self.robot_x,
                slot['center_y'] - self.robot_y,
            )
            if not (_MIN_YOLO_SLOT_DIST <= robot_to_slot <= _MAX_YOLO_SLOT_DIST):
                continue

            proj = self._project_slot_to_pixel(camera_key, slot)
            if proj is None:
                continue
            d = math.hypot(cx - proj[0], cy - proj[1])
            if d < best_dist:
                best_dist, best_id = d, slot['id']
        return best_id if best_dist <= _MAX_MATCH_PX else None

    def _publish(self, slots):
        occupied_ids = [sid for sid, s in slots.items() if s['occupied']]
        self.get_logger().info(f'occupied slots: {occupied_ids}')

        payload = [
            {
                'id': sid,
                'type': s['type'],
                'occupied': s['occupied'],
                'center_x': s['center_x'],
                'center_y': s['center_y'],
                'yaw': s['yaw'],
            }
            for sid, s in slots.items()
        ]
        msg = String()
        msg.data = json.dumps(payload)
        self.pub.publish(msg)
        self.get_logger().info(
            f'slot_states 발행: {sum(1 for s in slots.values() if s["occupied"])}개 점유'
        )
        self._publish_slot_markers(slots)


    def _publish_slot_markers(self, slots):
        array = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for sid, slot in slots.items():
            idx = self._slot_id_map.get(sid, 0)
            occupied = slot.get('occupied', False)

            m = Marker()
            m.header.frame_id = 'odom'
            m.header.stamp = stamp
            m.ns = 'slots'
            m.id = idx
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x = float(slot['center_x'])
            m.pose.position.y = float(slot['center_y'])
            m.pose.position.z = 0.05
            m.pose.orientation.w = 1.0
            m.scale.x = float(slot.get('width', 2.8))
            m.scale.y = float(slot.get('depth', 4.5))
            m.scale.z = 0.1
            if occupied:
                m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.2, 0.2, 0.5
            else:
                m.color.r, m.color.g, m.color.b, m.color.a = 0.2, 1.0, 0.2, 0.4
            array.markers.append(m)

            t = Marker()
            t.header.frame_id = 'odom'
            t.header.stamp = stamp
            t.ns = 'slot_labels'
            t.id = idx
            t.type = Marker.TEXT_VIEW_FACING
            t.action = Marker.ADD
            t.pose.position.x = float(slot['center_x'])
            t.pose.position.y = float(slot['center_y'])
            t.pose.position.z = 0.8
            t.pose.orientation.w = 1.0
            t.scale.z = 0.6
            t.color.r = t.color.g = t.color.b = t.color.a = 1.0
            t.text = f"{sid}\n{'점유' if occupied else '빈칸'}"
            array.markers.append(t)

        self.marker_pub.publish(array)

    # ── 레인 감지 ─────────────────────────────────────────────────────────

    def _detect_lane_offset(self, img_bgr) -> tuple[bool, float]:
        """전방 카메라로 레인 중심 오프셋 계산.

        Args:
            img_bgr: numpy uint8 BGR 이미지

        Returns:
            (in_lane, offset_px):
              in_lane   — True: 좌/우 레인 선 중 하나 이상 감지됨
              offset_px — 이미지 중심 대비 레인 중심 (양수=우측 치우침, 음수=좌측)
        """
        h, w = img_bgr.shape[:2]

        # ROI 잘라내기 (지면 구간만)
        y1 = int(h * _LANE_ROI_TOP)
        y2 = int(h * _LANE_ROI_BOTTOM)
        roi = img_bgr[y1:y2, :]

        gray  = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        blur  = cv2.GaussianBlur(gray, (7, 7), 0)
        edges = cv2.Canny(blur, _LANE_CANNY_LO, _LANE_CANNY_HI)

        lines = cv2.HoughLinesP(
            edges,
            rho=1, theta=np.pi / 180,
            threshold=_LANE_HOUGH_THR,
            minLineLength=_LANE_MIN_LEN,
            maxLineGap=_LANE_MAX_GAP,
        )

        if lines is None:
            return False, 0.0

        cx = w / 2.0
        left_xs: list[float] = []
        right_xs: list[float] = []

        for line in lines:
            x1, y1_, x2, y2_ = line[0]
            if x2 == x1:
                continue
            slope = (y2_ - y1_) / (x2 - x1)
            if not (_LANE_SLOPE_MIN <= abs(slope) <= _LANE_SLOPE_MAX):
                continue
            mid_x = (x1 + x2) / 2.0
            # 기울기 부호 + 화면 위치로 좌/우 구분
            if slope < 0 and mid_x < cx:
                left_xs.append(mid_x)
            elif slope > 0 and mid_x > cx:
                right_xs.append(mid_x)

        if not left_xs and not right_xs:
            return False, 0.0

        if left_xs and right_xs:
            lane_cx = (float(np.mean(left_xs)) + float(np.mean(right_xs))) / 2.0
        elif left_xs:
            # 우측 선 미감지 → 왼쪽 선 기준으로 레인 폭 30% 오프셋 추정
            lane_cx = float(np.mean(left_xs)) + w * 0.30
        else:
            lane_cx = float(np.mean(right_xs)) - w * 0.30

        offset_px = lane_cx - cx  # 양수=로봇이 레인 중심보다 왼쪽에 있음
        return True, offset_px

    def _tick_lane(self):
        """10 Hz로 전방 카메라 레인 감지 실행 후 결과 발행."""
        if self._parking_done:
            return
        msg_img = self.images.get('front')
        if msg_img is None:
            return
        try:
            bgr = self._image_msg_to_bgr(msg_img)
        except Exception:
            return

        in_lane, offset_px = self._detect_lane_offset(bgr)

        valid_msg = Bool()
        valid_msg.data = in_lane
        self.lane_valid_pub.publish(valid_msg)

        offset_msg = Float32()
        offset_msg.data = float(offset_px)
        self.lane_offset_pub.publish(offset_msg)

        self.get_logger().debug(
            f'레인 감지: {"OK" if in_lane else "MISS"} '
            f'offset={offset_px:+.1f}px'
        )

def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
