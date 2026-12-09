"""tp_cv — 인지 노드의 OpenCV 규칙 기반 판정만 떼어 낸 것 (ROS 없이도 import 됨)

tp_percep_node.py(실시간)와 ai/f2_vlm/tp_vlm_eval.py(VLM 비교표)가 같은 함수를 씀 → 비교가 공정함.
"""
import math

import cv2
import numpy as np

RED, GREEN, BLUE, ORANGE, YELLOW = 1, 2, 3, 4, 5
# OpenCV HSV (H 0~180). [추측] — 가재보 조명에서 맞춰 볼 것
COLORS = {
    RED:    [((0, 120, 70), (8, 255, 255)), ((170, 120, 70), (180, 255, 255))],
    ORANGE: [((9, 140, 90), (20, 255, 255))],
    YELLOW: [((21, 120, 90), (35, 255, 255))],
    GREEN:  [((40, 90, 50), (85, 255, 255))],
    BLUE:   [((100, 160, 60), (125, 255, 255))],   # 물빛과 겹침 — 채도 하한을 높게 둠
}
NSEC = 72


def color_mask(hsv, code):
    m = None
    for lo, hi in COLORS[code]:
        mm = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        m = mm if m is None else cv2.bitwise_or(m, mm)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    return m


def blobs(mask, min_area, max_frac=0.08):
    """색 덩어리 (면적, 중심 x, 중심 y, 윤곽). 너무 큰 것(물·하늘)과 띠 가장자리에 걸친 것은 버림"""
    cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    hh, ww = mask.shape[:2]
    out = []
    for c in cs:
        a = cv2.contourArea(c)
        if a >= min_area and a <= max_frac * hh * ww:
            x, y, w, h = cv2.boundingRect(c)
            if y <= 0 or y + h >= hh or w > 0.5 * ww:
                continue
            out.append((a, x + w / 2.0, y + h / 2.0, c))
    out.sort(key=lambda b: -b[0])
    return out


def shape_of(contour):
    """1 삼각형 2 원형 3 네모 0 모름 — 꼭짓점 수와 둥근 정도로 가름"""
    peri = cv2.arcLength(contour, True)
    if peri <= 0:
        return 0
    area = cv2.contourArea(contour)
    circ = 4 * math.pi * area / (peri * peri)
    ap = cv2.approxPolyDP(contour, 0.04 * peri, True)
    nv = len(ap)
    if nv == 3:
        return 1
    if nv == 4 and circ < 0.85:
        return 3
    if circ > 0.80 and nv >= 6:
        return 2
    return 0


def detect_all(bgr, fx=381.4, cx0=320.0, sky_cut=0.35, water_cut=0.75, min_area=40):
    """BGR 한 장 → (gate[5], plac[10], srch[4])  — 노드가 내보내는 것과 같은 꼴"""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    H = hsv.shape[0]
    brg = lambda px: math.atan2(px - cx0, fx)   # noqa: E731  우현 +
    band = hsv[int(0.40 * H):int(0.85 * H)]
    r = blobs(color_mask(band, RED), min_area)
    g = blobs(color_mask(band, GREEN), min_area)
    gate = [0.0, 0.0, 0.0, 0.0, 0.0]
    if r and g:
        br, bg = brg(r[0][1]), brg(g[0][1])
        gate = [1.0, 0.5 * (br + bg), br, bg, float(r[0][0] + g[0][0])]
    s0, s1 = int(sky_cut * H), int(water_cut * H)
    pb = hsv[s0:s1]
    cand = []
    for code in (RED, GREEN, BLUE, ORANGE, YELLOW):
        for a, x, y, c in blobs(color_mask(pb, code), min_area)[:2]:
            cand.append((a, code, shape_of(c), brg(x)))
    cand.sort(key=lambda q: -q[0])
    cand = sorted(cand[:3], key=lambda q: q[3])
    plac = [float(len(cand))]
    for a, code, shp, b in cand:
        plac += [float(code), float(shp), b]
    plac += [0.0] * (10 - len(plac))
    best = None
    band2 = hsv[int(0.30 * H):int(0.90 * H)]
    for code in (RED, GREEN, YELLOW):
        bl = blobs(color_mask(band2, code), min_area)
        if bl and (best is None or bl[0][0] > best[0]):
            best = (bl[0][0], code, brg(bl[0][1]))
    srch = [0.0, 0.0, 0.0, 0.0] if best is None else [1.0, float(best[1]), best[2], float(best[0])]
    return gate, plac, srch
