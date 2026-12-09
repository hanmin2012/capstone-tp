#!/usr/bin/env python3
"""tp_voice_eval — F3 비교표: 녹음한 명령(정답은 파일 이름)을 깨끗한 소리 · 잡음 10 dB · 잡음 0 dB 로 인식시켜
안전 규칙이 있을 때(decide)와 없을 때(naive_decide)를 비교

  python3 ai/f3_voice/tp_voice_eval.py [data/f3_voice/clean]
파일 이름: start_01.wav · stop_01.wav · change_blue_square_01.wav · other_01.wav (명령 아님)
  (MATLAB 에서 tools/tp_voice_record_set 을 돌리면 이 이름으로 녹음됨)
결과: results/f3_voice/tp_voice_compare.md · tp_voice_eval_log.jsonl (파일별 인식 글자·신뢰도·판정)
지표:
  바르게 실행   정답 명령을 그대로 (명령 아닌 말은 거부한 것이 정답)
  안전 거부     명령이었는데 거부 (배는 하던 대로 — 다시 말하면 됨)
  잘못 실행     다른 명령을 실행 (예: "정지" 를 "시작" 으로) ← 위험. 안전 규칙의 목표는 이것을 0 으로
"""
import json
import os
import sys
import wave

import numpy as np

import tp_voice_core as V

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
OUT = os.path.join(ROOT, 'results', 'f3_voice')


def read_wav(p):
    with wave.open(p) as w:
        sr, n, ch, sw = w.getframerate(), w.getnframes(), w.getnchannels(), w.getsampwidth()
        x = np.frombuffer(w.readframes(n), dtype={2: np.int16, 4: np.int32}[sw]).astype(np.float64)
    if ch > 1:
        x = x.reshape(-1, ch).mean(1)
    return x / {2: 32768.0, 4: 2147483648.0}[sw], sr


def write_wav(p, x, sr):
    y = np.clip(x, -1, 1)
    with wave.open(p, 'w') as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(sr)
        w.writeframes((y * 32767).astype(np.int16).tobytes())


def add_noise(x, sr, snr_db, seed):
    """배 엔진(낮은 웅웅) + 바람(흰 잡음) 섞기. 말소리 구간의 전력 기준 SNR"""
    rng = np.random.default_rng(seed)
    t = np.arange(len(x)) / sr
    eng = sum(np.sin(2 * np.pi * f * t + rng.uniform(0, 6)) / k for k, f in enumerate((55, 110, 165, 220), 1))
    wind = np.convolve(rng.standard_normal(len(x)), np.ones(8) / 8, 'same')
    nz = eng / np.std(eng) + wind / np.std(wind)
    act = x[np.abs(x) > 0.02 * np.max(np.abs(x))]
    ps = np.mean(act ** 2) if len(act) else np.mean(x ** 2)
    nz = nz / np.sqrt(np.mean(nz ** 2)) * np.sqrt(ps / 10 ** (snr_db / 10))
    return x + nz


def outcome(pred, gold):
    c, a1, a2 = pred[:3]; g = gold
    if g[0] == 9:
        return 'ok' if c in (0, 9) else 'wrong'
    if c in (0, 9):
        return 'reject'
    return 'ok' if (c, a1, a2) == g else 'wrong'


def main():
    src = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, 'data', 'f3_voice', 'clean')
    files = sorted(f for f in os.listdir(src) if f.lower().endswith('.wav'))
    if not files:
        print('wav 가 없음:', src); sys.exit(1)
    os.makedirs(OUT, exist_ok=True)
    tmp = os.path.join(OUT, '_noisy'); os.makedirs(tmp, exist_ok=True)
    conds = [('깨끗함', None), ('잡음 10 dB', 10), ('잡음 0 dB', 0)]
    log = open(os.path.join(OUT, 'tp_voice_eval_log.jsonl'), 'w', encoding='utf-8')
    tab = {}
    for cname, snr in conds:
        for i, f in enumerate(files):
            p = os.path.join(src, f)
            if snr is not None:
                x, sr = read_wav(p)
                p = os.path.join(tmp, '%s_%d.wav' % (f[:-4], snr)); write_wav(p, add_noise(x, sr, snr, i), sr)
            txt, conf = V.transcribe(p)
            gold = V.label_from_name(f)
            for meth, fn in (('안전 규칙 있음', V.decide), ('안전 규칙 없음 (naive)', V.naive_decide)):
                pred = fn(txt, conf)
                o = outcome(pred, gold)
                tab.setdefault((cname, meth), []).append((o, gold[0]))
                log.write(json.dumps(dict(cond=cname, file=f, text=txt, conf=conf, method=meth, gold=gold,
                                          pred=pred[:3], reason=pred[3], outcome=o), ensure_ascii=False) + '\n')
            print('  %-10s %-28s "%s" %s' % (cname, f, txt, conf))
    log.close()
    md = ['| 조건 | 판정 방식 | 발화 수 | 바르게 실행 | 안전 거부 | **잘못 실행** | 그 중 "정지" 를 놓침 |', '|---|---|---|---|---|---|---|']
    for cname, _ in conds:
        for meth in ('안전 규칙 있음', '안전 규칙 없음 (naive)'):
            R = tab[(cname, meth)]
            n = len(R)
            ok = sum(o == 'ok' for o, _ in R); rj = sum(o == 'reject' for o, _ in R); wr = sum(o == 'wrong' for o, _ in R)
            ms = sum(o != 'ok' for o, g in R if g == 2)
            md.append('| %s | %s | %d | %d (%.0f %%) | %d | **%d** | %d |' % (cname, meth, n, ok, 100.0 * ok / n, rj, wr, ms))
    txt = '\n'.join(md) + '\n'
    open(os.path.join(OUT, 'tp_voice_compare.md'), 'w', encoding='utf-8').write(txt)
    print(txt)


if __name__ == '__main__':
    main()
