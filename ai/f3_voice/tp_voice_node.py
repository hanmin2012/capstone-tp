#!/usr/bin/env python3
"""tp_voice_node — F3: 음성 명령 노드 (ROS 2). 녹음 파일이 폴더에 들어오면 인식해 /tp/voice 로 냄. 제어 계산 없음.

  WSL 은 마이크가 잘 안 잡혀서, 녹음은 Windows MATLAB 의 tools/tp_voice_ptt.m (버튼 하나)이 하고
  이 노드는 같은 폴더(저장소의 voice_in/)를 지켜봄. 다른 녹음기로 만든 16 kHz wav 를 넣어도 됨.
  source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=7
  python3 ai/f3_voice/tp_voice_node.py [폴더]          # 기본 <저장소>/voice_in
/tp/voice = std_msgs/Float64MultiArray [seq, 명령, 색, 모양, 신뢰도]  (명령 1 시작 2 중단 3 목표변경 9 거부)
Simulink VoiceIn 블록(core/tp_voice_step.m) 이 받아 Stateflow Run/Paused 와 BaySelect 로 넘김 (setup 의 TP_USE_VOICE = true)
로그: results/f3_voice/tp_voice_log.jsonl (파일·인식 글자·신뢰도·판정·까닭·지연)
"""
import json
import os
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

import tp_voice_core as V

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


class VoiceNode(Node):
    def __init__(self, folder):
        super().__init__('tp_voice')
        self.folder = folder; os.makedirs(os.path.join(folder, 'done'), exist_ok=True)
        self.pub = self.create_publisher(Float64MultiArray, '/tp/voice', 10)
        self.seq = 0
        self.last = [0.0] * 5
        os.makedirs(os.path.join(ROOT, 'results', 'f3_voice'), exist_ok=True)
        self.logf = os.path.join(ROOT, 'results', 'f3_voice', 'tp_voice_log.jsonl')
        self.create_timer(0.3, self.poll)
        self.create_timer(1.0, self.repub)      # 마지막 명령을 5 s 동안 1 Hz 로 다시 냄 (메시지 유실 대비. seq 가 같으면 다시 실행 안 됨)
        self.t_last = 0.0
        self.get_logger().info('음성 명령 폴더 %s 를 지켜봄 (엔진 %s) — 인지·명령만, 제어 없음' % (folder, os.environ.get('TP_ASR', 'whisper')))

    def poll(self):
        fs = sorted(f for f in os.listdir(self.folder) if f.lower().endswith('.wav') and '.part' not in f)
        for f in fs:
            p = os.path.join(self.folder, f)
            if time.time() - os.path.getmtime(p) < 0.5:   # 아직 쓰는 중
                continue
            t0 = time.time()
            try:
                txt, conf = V.transcribe(p)
                cmd, col, shp, why = V.decide(txt, conf)
            except Exception as e:  # noqa: BLE001  인식기 오류도 "거부" — 배 상태는 그대로
                txt, conf, cmd, col, shp, why = '', {'error': repr(e)}, 9, 0, 0, '인식기 오류 %r' % e
            self.seq += 1
            c = conf.get('logp')
            self.last = [float(self.seq), float(cmd), float(col), float(shp), float(c if c is not None else 0.0)]
            self.publish(); self.t_last = time.time()
            rec = dict(time=time.strftime('%H:%M:%S'), file=f, text=txt, conf=conf, cmd=cmd, col=col, shp=shp,
                       reason=why, latency_s=round(time.time() - t0, 2), seq=self.seq)
            with open(self.logf, 'a', encoding='utf-8') as fh:
                fh.write(json.dumps(rec, ensure_ascii=False) + '\n')
            name = {1: '시작', 2: '중단', 3: '목표 변경', 9: '거부'}[cmd]
            self.get_logger().info('[%s] "%s" → %s %s (%s, %.1f s)' % (f, txt, name, (col, shp) if cmd == 3 else '', why, rec['latency_s']))
            os.replace(p, os.path.join(self.folder, 'done', f))

    def publish(self):
        m = Float64MultiArray(); m.data = self.last; self.pub.publish(m)

    def repub(self):
        if self.seq > 0 and time.time() - self.t_last < 5.0:   # 오래된 명령은 다시 안 냄 (다음 주행에 끼어들지 않게)
            self.publish()


def main():
    folder = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, 'voice_in')
    os.makedirs(folder, exist_ok=True)
    rclpy.init(); n = VoiceNode(folder)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
