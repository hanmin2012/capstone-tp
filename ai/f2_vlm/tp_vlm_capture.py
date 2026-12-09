#!/usr/bin/env python3
"""tp_vlm_capture — F2 데이터 모으기: 주행 중 전방 카메라 사진과 배 자세를 1 초마다 저장 (ROS 2, 인지·제어 없음)

  source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=7
  python3 ai/f2_vlm/tp_vlm_capture.py /tmp/tp_cap        # run_all.sh 뒤, Simulink Run 전에 켜 둠. Ctrl+C 로 끝
저장: <폴더>/img/000123.jpg + <폴더>/poses.jsonl  {"f": "000123.jpg", "t": .., "n": 북, "e": 동, "psi": 선수각rad}
정답(어떤 표식·부표가 화각에 있었나)은 tp_vlm_eval.py 가 이 자세와 월드 좌표로 계산함 → 손으로 표시할 필요 없음
"""
import json
import math
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, NavSatFix

LAT0, LON0, RM, RN, ANT_X = 35.1862095, 128.5665903, 6356622.0, 6385238.0, -0.85   # core/tp_params.m


class Cap(Node):
    def __init__(self, out, every):
        super().__init__('tp_vlm_capture')
        self.out, self.every = out, every
        os.makedirs(os.path.join(out, 'img'), exist_ok=True)
        self.fh = open(os.path.join(out, 'poses.jsonl'), 'a', encoding='utf-8')
        self.lat = self.lon = None; self.psi = None; self.t_last = 0.0
        self.k = len(os.listdir(os.path.join(out, 'img')))
        self.create_subscription(NavSatFix, '/wamv/sensors/gps/gps/fix', self.on_gps, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/wamv/sensors/position/ground_truth_odometry', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Image, '/wamv/sensors/cameras/front_camera_sensor/image_raw', self.on_img, qos_profile_sensor_data)
        self.get_logger().info('사진을 %s 에 %.1f s 마다 저장' % (out, every))

    def on_gps(self, m):
        self.lat, self.lon = m.latitude, m.longitude

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.psi = (math.pi / 2 - yaw + math.pi) % (2 * math.pi) - math.pi

    def on_img(self, m):
        now = time.time()
        if now - self.t_last < self.every or self.lat is None or self.psi is None:
            return
        img = np.frombuffer(m.data, np.uint8)
        try:
            img = img.reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        except ValueError:
            return
        if m.encoding.lower().startswith('rgb'):
            img = img[:, :, ::-1]
        self.t_last = now
        n = (self.lat - LAT0) * math.pi / 180 * RM - ANT_X * math.cos(self.psi)
        e = (self.lon - LON0) * math.pi / 180 * RN * math.cos(LAT0 * math.pi / 180) - ANT_X * math.sin(self.psi)
        f = '%06d.jpg' % self.k; self.k += 1
        cv2.imwrite(os.path.join(self.out, 'img', f), img, [cv2.IMWRITE_JPEG_QUALITY, 90])
        self.fh.write(json.dumps(dict(f=f, t=now, n=round(n, 3), e=round(e, 3), psi=round(self.psi, 4), w=m.width, h=m.height)) + '\n')
        self.fh.flush()
        if self.k % 30 == 0:
            self.get_logger().info('%d 장' % self.k)


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else '/tmp/tp_cap'
    every = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
    rclpy.init(); node = Cap(out, every)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.fh.close(); node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
