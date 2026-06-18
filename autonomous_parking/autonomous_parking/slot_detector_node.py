#!/usr/bin/env python3
"""슬롯 탐지 노드 — OccupancyGrid 기반 점유 분석.

slam_toolbox (매핑 중) 또는 map_server (AMCL 주행 중) 가 발행하는
/map OccupancyGrid를 분석해 각 주차 슬롯이 비어있는지 점유됐는지 판단한다.

슬롯 위치/치수는 slot_metadata_file 에서 읽고,
점유 여부만 그리드에서 실시간으로 판단한다 (YAML의 occupied 필드 무시).

발행하는 /parking/slot_states 는 vision_node 와 동일한 JSON 포맷이므로
decision_node 는 별도 수정 없이 이 노드의 결과를 사용할 수 있다.

점유 판정 알고리즘:
  - 슬롯 ROI(width × depth) 내 셀을 순회
  - OccupancyGrid 셀: 0=free, 100=occupied, -1=unknown
  - occupied_ratio = occupied_cells / (free + occupied)
  - occupied_ratio >= OCCUPIED_RATIO_THRESH → 점유
  - map 프레임과 odom 프레임 오프셋은 TF로 보정
    (TF 없으면 map ≈ odom 가정)
"""

import json
import math
import os

import yaml
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Bool, String
from geometry_msgs.msg import PointStamped
from ament_index_python.packages import get_package_share_directory

import tf2_ros
import tf2_geometry_msgs  # noqa: F401 — PointStamped 변환 등록

# 점유 판정 임계값
_OCCUPIED_RATIO_THRESH = 0.25  # occupied_cells / known_cells 가 이 이상이면 점유
# 그리드 샘플링: 슬롯 ROI에서 이 간격(m)으로 샘플 포인트를 뽑음
_SAMPLE_SPACING = 0.3


class SlotDetectorNode(Node):
    def __init__(self):
        super().__init__('slot_detector')

        self.declare_parameter('slot_metadata_file', '')
        self.declare_parameter('publish_period', 2.0)

        pkg = get_package_share_directory('autonomous_parking')
        meta_file = self.get_parameter('slot_metadata_file').value
        if not meta_file:
            meta_file = os.path.join(pkg, 'config', 'slot_metadata.yaml')

        with open(meta_file) as f:
            data = yaml.safe_load(f)

        # YAML에서 슬롯 위치/치수만 가져옴 — occupied는 그리드에서 판단
        self.slots = {}
        for s in data['slots']:
            self.slots[s['id']] = {
                'id':       s['id'],
                'type':     s['type'],
                'center_x': float(s['center_x']),
                'center_y': float(s['center_y']),
                'yaw':      float(s.get('yaw', 0.0)),
                'width':    float(s.get('width', 2.8)),
                'depth':    float(s.get('depth', 4.5)),
            }

        self.map_msg: OccupancyGrid | None = None
        self._map_received_once = False

        # TF: odom → map 변환용
        self._tf_buffer   = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self.create_subscription(OccupancyGrid, '/map', self._map_cb, 1)
        self.create_subscription(Bool, '/parking/obs_trigger', self._trigger_cb, 10)

        self.pub = self.create_publisher(String, '/parking/slot_states', 10)

        period = float(self.get_parameter('publish_period').value)
        self.create_timer(period, self._periodic_pub)

        self.get_logger().info(
            f'SlotDetector 시작 — {len(self.slots)}개 슬롯, /map 대기 중'
        )

    # ── Callbacks ─────────────────────────────────────────────────────────

    def _map_cb(self, msg: OccupancyGrid):
        self.map_msg = msg
        if not self._map_received_once:
            self._map_received_once = True
            self.get_logger().info(
                f'/map 첫 수신 — {msg.info.width}×{msg.info.height} cells, '
                f'res={msg.info.resolution:.3f} m/cell'
            )
            # 첫 맵 수신 즉시 탐지 실행 (vision_node 자동 발행보다 빠르게)
            self._run_detection()

    def _trigger_cb(self, msg: Bool):
        if msg.data:
            self._run_detection()

    def _periodic_pub(self):
        if self.map_msg is not None:
            self._run_detection()

    # ── TF 보정 ───────────────────────────────────────────────────────────

    def _odom_to_map(self, ox: float, oy: float):
        """odom 프레임 좌표를 map 프레임으로 변환.

        AMCL 이 map→odom TF를 발행하면 그걸 사용하고,
        TF가 없으면(매핑 초반 또는 AMCL 초기화 전) odom ≈ map으로 가정한다.
        """
        try:
            pt = PointStamped()
            pt.header.frame_id = 'odom'
            pt.header.stamp    = Time().to_msg()
            pt.point.x = ox
            pt.point.y = oy
            pt.point.z = 0.0
            result = self._tf_buffer.transform(
                pt, 'map', timeout=Duration(seconds=0.05)
            )
            return result.point.x, result.point.y
        except Exception:
            return ox, oy  # TF 없으면 identity 가정

    # ── 그리드 샘플링 ──────────────────────────────────────────────────────

    def _world_to_grid(self, wx: float, wy: float):
        """map 프레임 좌표 → OccupancyGrid 픽셀 (col, row). 범위 밖이면 None."""
        info = self.map_msg.info
        col = int((wx - info.origin.position.x) / info.resolution)
        row = int((wy - info.origin.position.y) / info.resolution)
        if 0 <= col < info.width and 0 <= row < info.height:
            return col, row
        return None

    def _cell_value(self, col: int, row: int) -> int:
        """OccupancyGrid 셀 값 반환. 범위 밖이면 -1."""
        info = self.map_msg.info
        if not (0 <= col < info.width and 0 <= row < info.height):
            return -1
        return self.map_msg.data[row * info.width + col]

    def _sample_slot(self, slot: dict) -> bool:
        """슬롯 ROI를 격자 샘플링해 점유 여부 반환.

        슬롯 yaw 방향(depth 축)과 수직 방향(width 축)으로 고른 간격으로
        샘플 포인트를 뽑고, 각 셀의 occupancy를 집계한다.

        샘플 마진: 슬롯 경계에서 약간 안쪽(0.2 m)만 사용해
        인접 슬롯 경계선의 벽 셀이 섞이는 걸 방지한다.
        """
        margin  = 0.2
        cx, cy  = slot['center_x'], slot['center_y']
        yaw     = slot['yaw']
        half_w  = slot['width'] / 2.0  - margin
        half_d  = slot['depth'] / 2.0  - margin

        # depth 방향 단위 벡터 (슬롯 진입 방향)
        d_ux, d_uy =  math.cos(yaw), math.sin(yaw)
        # width 방향 단위 벡터 (슬롯 좌우)
        w_ux, w_uy = -math.sin(yaw), math.cos(yaw)

        spacing = _SAMPLE_SPACING
        d_steps = max(1, int(2 * half_d / spacing))
        w_steps = max(1, int(2 * half_w / spacing))

        free_cnt     = 0
        occupied_cnt = 0

        for di in range(d_steps + 1):
            t_d = -half_d + di * (2 * half_d / d_steps) if d_steps > 0 else 0.0
            for wi in range(w_steps + 1):
                t_w = -half_w + wi * (2 * half_w / w_steps) if w_steps > 0 else 0.0

                # odom 프레임 좌표
                ox = cx + t_d * d_ux + t_w * w_ux
                oy = cy + t_d * d_uy + t_w * w_uy

                # map 프레임으로 변환
                mx, my = self._odom_to_map(ox, oy)

                pix = self._world_to_grid(mx, my)
                if pix is None:
                    continue
                val = self._cell_value(pix[0], pix[1])
                if val == 0:
                    free_cnt += 1
                elif val == 100:
                    occupied_cnt += 1
                # -1(unknown) 은 무시

        known = free_cnt + occupied_cnt
        if known == 0:
            self.get_logger().debug(
                f'[{slot["id"]}] 그리드 데이터 없음 → 점유로 처리'
            )
            return True  # 데이터 없으면 안전하게 점유로 처리

        ratio = occupied_cnt / known
        is_occ = ratio >= _OCCUPIED_RATIO_THRESH
        self.get_logger().debug(
            f'[{slot["id"]}] free={free_cnt} occ={occupied_cnt} '
            f'ratio={ratio:.2f} → {"occupied" if is_occ else "free"}'
        )
        return is_occ

    # ── 탐지 실행 ──────────────────────────────────────────────────────────

    def _run_detection(self):
        if self.map_msg is None:
            return

        states = []
        for slot in self.slots.values():
            is_occ = self._sample_slot(slot)
            states.append({
                'id':       slot['id'],
                'type':     slot['type'],
                'occupied': is_occ,
                'center_x': slot['center_x'],
                'center_y': slot['center_y'],
                'yaw':      slot['yaw'],
            })

        occupied_ids = [s['id'] for s in states if s['occupied']]
        self.get_logger().info(f'[SlotDetector] 점유: {occupied_ids}')

        msg = String()
        msg.data = json.dumps(states)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SlotDetectorNode()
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
