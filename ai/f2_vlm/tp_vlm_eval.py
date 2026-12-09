#!/usr/bin/env python3
"""tp_vlm_eval — F2 비교표: 같은 사진으로 OpenCV 규칙 기반(tp_cv.py) 대 VLM(Gemini) 정확도

  1) 고르기:  python3 ai/f2_vlm/tp_vlm_eval.py select /tmp/tp_cap      → data/f2_vlm/set/ (사진 + labels.csv)
  2) 돌리기:  GEMINI_API_KEY=... python3 ai/f2_vlm/tp_vlm_eval.py run  → results/f2_vlm/
     키가 없으면 results/f2_vlm/vlm_log.jsonl 에 남은 VLM 응답을 다시 읽어 표를 다시 만듦 (재현용)

정답(labels.csv)은 사진을 찍은 순간의 배 자세 + 월드 좌표(core/tp_params.m)로 계산함:
  표식 = 화각(±36°) 안, 25 m 안의 도킹 표식들 (왼→오른 차례)
  부표 = 화각 안, 35 m 안의 탐색 부표(빨·초·노) 중 가장 가까운 것
화각 가장자리(36~42°)에 걸친 것이 있는 사진은 정답이 애매해서 뺌. labels.csv 를 손으로 고쳐도 됨.
조건 셋: orig(원본) · dark(어둡게, 해질녘) · haze(뿌옇게 + 잡음) — 사진은 같고 밝기만 바꿈
"""
import csv
import json
import math
import os
import shutil
import zlib
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, 'ros2_ws', 'src', 'tp_perception', 'tp_perception'))
import tp_cv  # noqa: E402
import tp_vlm_common as V  # noqa: E402

SET = os.path.join(ROOT, 'data', 'f2_vlm', 'set')
OUT = os.path.join(ROOT, 'results', 'f2_vlm')
FX, HALF, EDGE = 381.4, math.radians(36), math.radians(42)
# 월드 (core/tp_params.m): 표식 북 29.5, 동 -8.6/0/8.6, 서 파랑네모 · 가운데 초록원형 · 동 빨강삼각형
PLACARDS = [(29.5, -8.6, 3, 3), (29.5, 0.0, 2, 2), (29.5, 8.6, 1, 1)]
BUOYS = [(28, -31, 1), (23, -57, 2), (7, -42, 5)]
CONDS = ('orig', 'dark', 'haze')
MATCH = math.radians(8)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def seen(pose, n, e):
    b = wrap(math.atan2(e - pose['e'], n - pose['n']) - pose['psi'])
    return b, math.hypot(n - pose['n'], e - pose['e'])


def label(pose):
    pl, amb = [], False
    for n, e, c, s in PLACARDS:
        b, d = seen(pose, n, e)
        if d < 25 and abs(b) < HALF:
            pl.append((b, c, s))
        elif d < 25 and abs(b) < EDGE:
            amb = True
    pl.sort()
    bu = None
    for n, e, c in BUOYS:
        b, d = seen(pose, n, e)
        if d < 35 and abs(b) < HALF and (bu is None or d < bu[1]):
            bu = (c, d, b)
        elif d < 35 and HALF <= abs(b) < EDGE:
            amb = True
    return pl, bu, amb


def cmd_select(cap, nmax=40):
    poses = [json.loads(l) for l in open(os.path.join(cap, 'poses.jsonl'))]
    P, B = [], []
    for p in poses:
        pl, bu, amb = label(p)
        if amb:
            continue
        if pl:
            P.append((p, pl, bu))
        elif bu:
            B.append((p, pl, bu))
    pick = lambda L: [L[int(i)] for i in np.linspace(0, len(L) - 1, min(nmax, len(L)))] if L else []   # noqa: E731
    os.makedirs(SET, exist_ok=True)
    rows = []
    for task, L in (('placard', pick(P)), ('buoy', pick(B))):
        for p, pl, bu in L:
            shutil.copy(os.path.join(cap, 'img', p['f']), os.path.join(SET, p['f']))
            rows.append(dict(file=p['f'], task=task, n=p['n'], e=p['e'], psi=p['psi'],
                             placards=';'.join('%d-%d@%.3f' % (c, s, b) for b, c, s in pl),
                             buoy='' if bu is None else '%d@%.3f' % (bu[0], bu[2])))
    with open(os.path.join(SET, 'labels.csv'), 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    print('[f2] 표식 사진 %d 장 · 부표 사진 %d 장 → %s' % (len(pick(P)), len(pick(B)), SET))


def degrade(img, cond, seed):
    if cond == 'orig':
        return img
    f = img.astype(np.float32)
    if cond == 'dark':
        f = 255.0 * (f / 255.0) ** 1.6 * 0.55
    else:
        rng = np.random.default_rng(seed)
        f = 0.55 * f + 0.45 * 170.0 + rng.normal(0, 12, f.shape)
    return np.clip(f, 0, 255).astype(np.uint8)


def parse_pl(s):
    out = []
    for t in filter(None, s.split(';')):
        cs, b = t.split('@'); c, sh = cs.split('-'); out.append((float(b), int(c), int(sh)))
    return out


def score_pl(gt, pred):
    """gt, pred: [(brg, col, shp)] → (색 맞음 수, 모양 맞음 수, 둘 다 맞음 수, 수 맞음)"""
    used = set(); c = s = both = 0
    for b, col, shp in gt:
        j = min((k for k in range(len(pred)) if k not in used), key=lambda k: abs(pred[k][0] - b), default=None)
        if j is None or abs(pred[j][0] - b) > MATCH:
            continue
        used.add(j)
        c += pred[j][1] == col; s += pred[j][2] == shp; both += (pred[j][1] == col and pred[j][2] == shp)
    return c, s, both, int(len(pred) == len(gt))


def cmd_run():
    os.makedirs(OUT, exist_ok=True)
    rows = list(csv.DictReader(open(os.path.join(SET, 'labels.csv'))))
    logf = os.path.join(OUT, 'vlm_log.jsonl')
    cache = {}
    if os.path.exists(logf):
        for l in open(logf, encoding='utf-8'):
            r = json.loads(l)
            if r.get('parsed') is not None:
                cache[(r['file'], r['cond'])] = r
    live = V.AI.available()
    print('[f2] VLM %s · 저장된 응답 %d 개' % ('부름 (%s)' % V.AI.MODEL if live else '안 부름 — 저장된 응답만 씀', len(cache)))
    per = []
    for r in rows:
        img0 = cv2.imread(os.path.join(SET, r['file']))
        W = img0.shape[1]; cx0 = W / 2.0
        gt = parse_pl(r['placards'])
        gb = int(r['buoy'].split('@')[0]) if r['buoy'] else 0
        for cond in CONDS:
            img = degrade(img0, cond, zlib.crc32(r["file"].encode()) % 1000)
            _, plac, srch = tp_cv.detect_all(img, FX, cx0)
            cv_pl = [(plac[3 + 3 * i], int(plac[1 + 3 * i]), int(plac[2 + 3 * i])) for i in range(int(plac[0]))]
            cv_b = int(srch[1]) if srch[0] > 0.5 else 0
            key = (r['file'], cond)
            if key not in cache and live:
                ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 90])
                v, txt, meta = V.ask(jpg.tobytes())
                rec = dict(file=r['file'], cond=cond, system=V.SYSTEM, user=V.USER, output=txt, parsed=v, **meta)
                with open(logf, 'a', encoding='utf-8') as fh:
                    fh.write(json.dumps(rec, ensure_ascii=False) + '\n')
                if v is not None:
                    cache[key] = rec
                print('  %s %-4s  %s' % (r['file'], cond, 'ok %.1fs' % meta['latency_s'] if v else meta['error']))
            vr = cache.get(key)
            if vr is None:
                vl_pl, vl_b, lat = None, None, None
            else:
                plac_v, srch_v = V.to_msgs(vr['parsed'], W, FX, cx0)
                vl_pl = [(plac_v[3 + 3 * i], int(plac_v[1 + 3 * i]), int(plac_v[2 + 3 * i])) for i in range(int(plac_v[0]))]
                vl_b = int(srch_v[1]) if srch_v[0] > 0.5 else 0; lat = vr.get('latency_s')
            per.append(dict(file=r['file'], task=r['task'], cond=cond, gt_pl=gt, gt_b=gb, cv_pl=cv_pl, cv_b=cv_b,
                            vl_pl=vl_pl, vl_b=vl_b, lat=lat))
    table(per)


def table(per):
    md = ['| 조건 | 과제 | 사진 | 방법 | 색 정확도 | 모양 정확도 | 색+모양 (베이 고르기) | 개수 맞음 / 부표 색 | 1 회 지연 |',
          '|---|---|---|---|---|---|---|---|---|']
    csvrows = []
    for cond in CONDS:
        for task in ('placard', 'buoy'):
            P = [p for p in per if p['cond'] == cond and p['task'] == task]
            if not P:
                continue
            for m in ('OpenCV', 'VLM'):
                k = 'cv' if m == 'OpenCV' else 'vl'
                Q = [p for p in P if p[k + ('_pl' if task == 'placard' else '_b')] is not None]
                if not Q:
                    md.append('| %s | %s | %d | %s | (응답 없음 — 키를 넣고 run) | | | | |' % (cond, '표식' if task == 'placard' else '부표', len(P), m)); continue
                lat = np.mean([p['lat'] for p in Q if p['lat']]) if m == 'VLM' else 0.005
                if task == 'placard':
                    n = sum(len(p['gt_pl']) for p in Q)
                    S = np.array([score_pl(p['gt_pl'], p[k + '_pl']) for p in Q])
                    vals = (S[:, 0].sum() / n, S[:, 1].sum() / n, S[:, 2].sum() / n, S[:, 3].mean())
                    md.append('| %s | 표식 | %d (표식 %d) | %s | %.0f %% | %.0f %% | **%.0f %%** | %.0f %% | %.2f s |' % (
                        cond, len(Q), n, m, *[100 * v for v in vals], lat))
                else:
                    acc = np.mean([p[k + '_b'] == p['gt_b'] for p in Q])
                    vals = (acc, np.nan, np.nan, np.nan)
                    md.append('| %s | 부표 | %d | %s | | | | **%.0f %%** | %.2f s |' % (cond, len(Q), m, 100 * acc, lat))
                csvrows.append([cond, task, len(Q), m] + ['%.3f' % v for v in vals] + ['%.3f' % lat])
    open(os.path.join(OUT, 'tp_vlm_compare.md'), 'w', encoding='utf-8').write('\n'.join(md) + '\n')
    with open(os.path.join(OUT, 'tp_vlm_compare.csv'), 'w', newline='') as fh:
        w = csv.writer(fh); w.writerow(['cond', 'task', 'n_img', 'method', 'color_acc', 'shape_acc', 'both_acc', 'count_or_buoy_acc', 'latency_s'])
        w.writerows(csvrows)
    with open(os.path.join(OUT, 'tp_vlm_per_image.csv'), 'w', newline='') as fh:
        w = csv.writer(fh); w.writerow(['file', 'task', 'cond', 'gt_placards', 'opencv', 'vlm', 'gt_buoy', 'opencv_buoy', 'vlm_buoy'])
        f = lambda L: '' if L is None else ' '.join('%s%s' % (V.COL_KR[c], V.SHP_KR[s]) for _, c, s in L)   # noqa: E731
        for p in per:
            w.writerow([p['file'], p['task'], p['cond'], f(p['gt_pl']), f(p['cv_pl']), f(p['vl_pl']),
                        V.COL_KR[p['gt_b']], V.COL_KR[p['cv_b']], '' if p['vl_b'] is None else V.COL_KR[p['vl_b']]])
    print('\n'.join(md))


if __name__ == '__main__':
    if len(sys.argv) >= 3 and sys.argv[1] == 'select':
        cmd_select(sys.argv[2])
    elif len(sys.argv) >= 2 and sys.argv[1] == 'run':
        cmd_run()
    else:
        print(__doc__)
