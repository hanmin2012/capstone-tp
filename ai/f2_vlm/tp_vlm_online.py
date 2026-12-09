"""tp_vlm_online — F2: 인지 노드 안에서 VLM 을 뒤에서(스레드) 부름. TP_VLM=1 일 때만 켜짐.

- 카메라는 10 Hz 지만 VLM 은 TP_AI_MIN_GAP(기본 6.5 s) 에 한 번만 부름 (무료 한도)
- 결과가 8 s 보다 오래되면 버림 → 노드는 OpenCV 결과를 씀 (키 없음·망 끊김·응답 이상도 같음)
- 부를 때마다 프롬프트·원문 출력·지연을 $TP_LOG_DIR/vlm_online.jsonl 에 남김
"""
import json
import os
import threading
import time

import cv2

import tp_vlm_common as V

FRESH_S = 8.0


class VlmWorker:
    def __init__(self, log):
        if not V.AI.available():
            raise RuntimeError('API 키 없음 (GEMINI_API_KEY)')
        self.log = log
        self.img = None
        self.res = None
        self.t_res = 0.0
        self.lock = threading.Lock()
        d = os.environ.get('TP_LOG_DIR', '/tmp/tp_run'); os.makedirs(d, exist_ok=True)
        self.fn = os.path.join(d, 'vlm_online.jsonl')
        threading.Thread(target=self.loop, daemon=True).start()

    def offer(self, bgr):
        with self.lock:
            self.img = bgr

    def placard(self, fx, cx0):
        with self.lock:
            if self.res is None or time.time() - self.t_res > FRESH_S:
                return None
            v, w = self.res
        if not v['placards']:
            return None
        plac, _ = V.to_msgs(v, w, fx, cx0)
        return plac

    def loop(self):
        while True:
            with self.lock:
                img = self.img
            if img is None:
                time.sleep(0.5); continue
            ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 85])
            v, txt, meta = V.ask(jpg.tobytes())
            if v is not None:
                with self.lock:
                    self.res = (v, img.shape[1]); self.t_res = time.time()
            with open(self.fn, 'a', encoding='utf-8') as fh:
                fh.write(json.dumps(dict(t=time.time(), prompt=V.SYSTEM[:80] + '…', output=txt, parsed=v, **meta),
                                    ensure_ascii=False) + '\n')
            if meta.get('error'):
                self.log.warn('VLM 실패: %s — OpenCV 로 계속' % meta['error'][:120])
