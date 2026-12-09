"""tp_vlm_common — F2: VLM 에게 카메라 사진 한 장을 보내 도킹 표식·탐색 부표를 판정받음

판정 결과는 인지 노드와 같은 코드로 바꿈 — 색: 1 빨강 2 초록 3 파랑 4 주황 5 노랑 · 모양: 1 삼각형 2 원형 3 네모
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import tp_ai_client as AI  # noqa: E402

COL = {'red': 1, 'green': 2, 'blue': 3, 'orange': 4, 'yellow': 5}
SHP = {'triangle': 1, 'circle': 2, 'square': 3}
COL_KR = {0: '-', 1: '빨강', 2: '초록', 3: '파랑', 4: '주황', 5: '노랑'}
SHP_KR = {0: '-', 1: '삼각형', 2: '원형', 3: '네모'}

SYSTEM = """You are the vision module of an autonomous surface vessel (WAM-V) in a Gazebo marine simulation.
You get one forward camera image. Report ONLY what you can actually see. Output strict JSON, no prose.

Objects of interest:
1. "placards": docking-bay signs mounted on the dock structure above the water. Each sign shows ONE colored symbol.
   color in [red, green, blue, orange, yellow]; shape in [triangle, circle, square].
2. "buoys": floating buoys on the water surface (not on the dock). color in [red, green, yellow, white, black, orange].

For every object give x = horizontal center position in the image as a fraction (0 = left edge, 1 = right edge)
and for buoys also h = apparent height as a fraction of image height.
List placards from left to right. If none are visible, use empty lists.

JSON schema:
{"placards":[{"color":"...","shape":"...","x":0.0}], "buoys":[{"color":"...","x":0.0,"h":0.0}]}"""

USER = 'Analyze this camera frame and return the JSON.'


def ask(jpeg_bytes):
    """돌려줌: (판정 dict 또는 None, 원문, 메타)"""
    txt, meta = AI.chat(SYSTEM, [{'type': 'text', 'text': USER}, AI.image_part(jpeg_bytes)])
    js = AI.parse_json(txt)
    return normalize(js), txt, meta


def normalize(js):
    if not isinstance(js, dict):
        return None
    out = dict(placards=[], buoys=[])
    for p in js.get('placards') or []:
        try:
            c = COL.get(str(p.get('color', '')).lower().strip(), 0)
            s = SHP.get(str(p.get('shape', '')).lower().strip().replace('rectangle', 'square'), 0)
            out['placards'].append(dict(col=c, shp=s, x=float(p.get('x', 0.5))))
        except Exception:  # noqa: BLE001
            continue
    for b in js.get('buoys') or []:
        try:
            out['buoys'].append(dict(col=COL.get(str(b.get('color', '')).lower().strip(), 0),
                                     x=float(b.get('x', 0.5)), h=float(b.get('h', 0.0))))
        except Exception:  # noqa: BLE001
            continue
    out['placards'].sort(key=lambda q: q['x'])
    return out


def to_msgs(v, width, fx, cx0):
    """VLM 판정 → 인지 노드 꼴 plac[10], srch[4]"""
    brg = lambda x: math.atan2(x * width - cx0, fx)   # noqa: E731
    pl = [p for p in v['placards'] if p['col'] > 0][:3]
    plac = [float(len(pl))]
    for p in pl:
        plac += [float(p['col']), float(p['shp']), brg(p['x'])]
    plac += [0.0] * (10 - len(plac))
    bs = [b for b in v['buoys'] if b['col'] in (1, 2, 5)]
    if bs:
        b = max(bs, key=lambda q: q['h'])
        srch = [1.0, float(b['col']), brg(b['x']), b['h']]
    else:
        srch = [0.0, 0.0, 0.0, 0.0]
    return plac, srch
