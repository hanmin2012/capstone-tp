#!/usr/bin/env python3
"""접촉(/vrx/contacts)과 가재보 시계(GPS 헤더 시각)만 적는 가벼운 기록기.
   끝내기: touch <out>/STOP  또는 --max-sec 지남
"""
import argparse, os, time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import NavSatFix

ap = argparse.ArgumentParser()
ap.add_argument('--out', default='/tmp/tp_rec')
ap.add_argument('--max-sec', type=float, default=1500)
a = ap.parse_args()
os.makedirs(a.out, exist_ok=True)
stop = os.path.join(a.out, 'STOP')
if os.path.exists(stop):
    os.remove(stop)
rclpy.init()
node = rclpy.create_node('tp_rec_contacts_lite')
fc = open(os.path.join(a.out, 'contacts.csv'), 'w'); fc.write('wall_ms,gz_t,c1,c2\n')
fk = open(os.path.join(a.out, 'clock.csv'), 'w'); fk.write('wall_ms,gz_t,lat,lon\n')
last = [0.0]

def on_c(m):
    for c in m.contacts:
        n1, n2 = c.collision1.name, c.collision2.name
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 if hasattr(m, 'header') else float('nan')
        fc.write('%d,%.3f,%s,%s\n' % (time.time() * 1000, st, n1, n2))
    fc.flush()

def on_g(m):
    w = time.time()
    if w - last[0] < 0.5:
        return
    last[0] = w
    fk.write('%d,%.3f,%.8f,%.8f\n' % (w * 1000, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.latitude, m.longitude))
    fk.flush()

node.create_subscription(Contacts, '/vrx/contacts', on_c, qos_profile_sensor_data)
node.create_subscription(NavSatFix, '/wamv/sensors/gps/gps/fix', on_g, qos_profile_sensor_data)
t0 = time.time()
print('rec start', flush=True)
while rclpy.ok() and not os.path.exists(stop) and time.time() - t0 < a.max_sec:
    rclpy.spin_once(node, timeout_sec=0.2)
fc.close(); fk.close()
print('rec end', flush=True)
