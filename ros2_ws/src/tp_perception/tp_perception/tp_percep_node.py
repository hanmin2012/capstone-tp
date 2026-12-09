#!/usr/bin/env python3
"""tp_percep_node — 텀프로젝트 인지 노드 (ROS 2 Humble)

하는 일은 인지뿐임. PID·추력·요 제어 같은 명령 계산은 하나도 없음 (채점 C2).
결과는 std_msgs/Float64MultiArray 네 토픽으로 내보내고, 판단·유도·제어는 Simulink 가 함.

  /tp/gate     [valid, brg_center, brg_red, brg_green, size_px]          게이트 적·녹 한 쌍
  /tp/placard  [n, c1, s1, b1, c2, s2, b2, c3, s3, b3]                    도킹 표식 (색·모양·방위)
  /tp/search   [valid, color, brg, size_px]                               가장 큰 탐색 부표
  /tp/obstacle [r_0 ... r_71]                                             라이다 섹터별 최근접 [m]

  방위 brg 는 라디안, 선수 기준 우현이 + (NED 와 같은 부호).
  색 코드: 1 빨강 2 초록 3 파랑 4 주황 5 노랑     모양 코드: 0 모름 1 삼각형 2 원형 3 네모
  섹터: 72 칸(5°), 0 번 칸이 선미 쪽 -180°, 36 번 칸이 선수 0°~+5°

HSV 범위는 [추측] 값임 — 제공된 tp_percep.py 의 HSV 표가 있으면 그 값으로 바꿀 것 (COLORS 사전).
실행:  source /opt/ros/humble/setup.bash && python3 tp_percep_node.py
       (ROS_DOMAIN_ID=7, cv_bridge 를 쓰지 않으므로 NumPy 2 문제를 피함)
"""
import math
import os
import sys

import numpy as np

try:
    import cv2
except ImportError:  # pragma: no cover
    print('OpenCV(cv2) 가 없음 — sudo apt install python3-opencv', file=sys.stderr)
    raise

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
from std_msgs.msg import Float64MultiArray

TOPIC_CAM = '/wamv/sensors/cameras/front_camera_sensor/image_raw'
TOPIC_CAMINFO = '/wamv/sensors/cameras/front_camera_sensor/camera_info'
TOPIC_LIDAR = '/wamv/sensors/lidars/lidar_wamv_sensor/points'

from tp_cv import detect_all, RED, GREEN, BLUE, ORANGE, YELLOW  # noqa: E402,F401  (OpenCV 규칙 — tp_cv.py)

NSEC = 72


class TpPercep(Node):
    def __init__(self):
        super().__init__('tp_percep')
        self.declare_parameter('sky_cut', 0.35)     # 표식 찾는 띠 위쪽 (세로 비율) — 가까우면 0.15
        self.declare_parameter('water_cut', 0.75)   # 띠 아래쪽 — 가까우면 0.8
        self.declare_parameter('min_area', 40)
        self.fx, self.cx0 = 381.4, 320.0           # camera_info 가 오면 덮어씀 (요구조건 7-5-4)
        self.pub_gate = self.create_publisher(Float64MultiArray, '/tp/gate', 10)
        self.pub_plac = self.create_publisher(Float64MultiArray, '/tp/placard', 10)
        self.pub_srch = self.create_publisher(Float64MultiArray, '/tp/search', 10)
        self.pub_obs = self.create_publisher(Float64MultiArray, '/tp/obstacle', 10)
        self.create_subscription(CameraInfo, TOPIC_CAMINFO, self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, TOPIC_CAM, self.on_image, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, TOPIC_LIDAR, self.on_cloud, qos_profile_sensor_data)
        self.vlm = None
        if os.environ.get('TP_VLM', '0') == '1':      # F2 가산 — 기본 꺼짐
            try:
                sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', '..', 'ai', 'f2_vlm'))
                from tp_vlm_online import VlmWorker
                self.vlm = VlmWorker(self.get_logger())
            except Exception as e:  # noqa: BLE001  키·망이 없어도 OpenCV 로 그대로 돎
                self.get_logger().warn('VLM 을 못 켬 (%s) — OpenCV 만 씀' % e)
        self.get_logger().info('tp_percep 시작 — 인지만 함 (제어 없음), VLM %s' % ('켬' if self.vlm else '끔'))

    # ------------------------------------------------------------ 카메라
    def on_info(self, msg):
        if msg.k[0] > 0:
            self.fx, self.cx0 = float(msg.k[0]), float(msg.k[2])

    def brg(self, px):
        return math.atan2(px - self.cx0, self.fx)   # 우현 +

    def on_image(self, msg):
        img = np.frombuffer(msg.data, np.uint8)
        try:
            img = img.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        except ValueError:
            return
        if msg.encoding.lower().startswith('rgb'):
            img = img[:, :, ::-1]
        gate, plac, srch = detect_all(
            img, self.fx, self.cx0, float(self.get_parameter('sky_cut').value),
            float(self.get_parameter('water_cut').value), int(self.get_parameter('min_area').value))
        if self.vlm is not None:
            self.vlm.offer(img)
            pv = self.vlm.placard(self.fx, self.cx0)
            if pv is not None:          # F2: VLM 판정이 새것(8 s 안)이면 표식은 VLM 것을 씀
                plac = pv
        self.pub(self.pub_gate, gate)
        self.pub(self.pub_plac, plac)
        self.pub(self.pub_srch, srch)

    # ------------------------------------------------------------ 라이다
    def on_cloud(self, msg):
        pts = cloud_xyz(msg)
        if pts is None or len(pts) == 0:
            return
        x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]
        # 수면(라이다 아래 약 1.8 m) 과 자기 배를 뺌. 라이다는 선체 중심 앞 0.7 m (요구조건 7-1)
        keep = (z > -1.75) & (z < 1.5)
        self_box = (x > -3.3) & (x < 1.9) & (np.abs(y) < 1.45)
        keep &= ~self_box
        rng = np.hypot(x, y)
        keep &= (rng > 0.3) & (rng < 40.0)
        x, y, rng = x[keep], y[keep], rng[keep]
        sec = np.full(NSEC, 40.0)
        if len(rng):
            b = -np.arctan2(y, x)                       # FLU(좌현 +) → 우현 +
            idx = np.clip(((b + math.pi) / (2 * math.pi / NSEC)).astype(int), 0, NSEC - 1)
            np.minimum.at(sec, idx, rng)
        self.pub(self.pub_obs, sec.tolist())

    @staticmethod
    def pub(p, data):
        m = Float64MultiArray()
        m.data = [float(v) for v in data]
        p.publish(m)


def cloud_xyz(msg):
    """PointCloud2 → N×3 (x,y,z float32). sensor_msgs_py 없이 오프셋으로 읽음"""
    off = {f.name: f.offset for f in msg.fields}
    if not all(k in off for k in ('x', 'y', 'z')):
        return None
    n = msg.width * msg.height
    buf = np.frombuffer(msg.data, np.uint8)
    if len(buf) < n * msg.point_step:
        return None
    rec = buf[:n * msg.point_step].reshape(n, msg.point_step)
    out = np.empty((n, 3), np.float32)
    for i, k in enumerate(('x', 'y', 'z')):
        out[:, i] = rec[:, off[k]:off[k] + 4].copy().view(np.float32).ravel()
    out = out[np.isfinite(out).all(axis=1)]
    return out


def main():
    rclpy.init()
    node = TpPercep()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
