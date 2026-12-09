"""tp_llm_core — F1: 자연어 임무 지시 → Stateflow 시작 상태 · 목표점 · 지정 표식 (LLM 판단 + 안전 검증)

흐름:  지시문 ─► LLM(JSON) ─► validate() (범위·안전 검사, 못 믿을 값은 버림) ─► 명령 JSON
       ─► MATLAB core/tp_llm_apply.m 이 P 에 넣음 ─► 차트 Parameter(P_START, P_WP1H_*, …) ─► Stateflow
비교 기준(LLM 미사용) = rule_parse(): 정규식·낱말표 규칙 파서. 같은 validate() 를 거침.
"""
import json
import math
import os
import re
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import tp_ai_client as AI  # noqa: E402

COLORS = ['red', 'green', 'blue', 'orange', 'yellow']           # 코드 1~5 (setup.m 과 같음)
SHAPES = ['triangle', 'circle', 'square']                       # 코드 1~3
STARTS = {'GateFollow': 1, 'ToDock': 3, 'ToRed': 10, 'ToWP2': 14, 'Avoid': 16}   # Stateflow 상태 이름 → mstate
DIRS = {'north': 0, 'northeast': 45, 'east': 90, 'southeast': 135, 'south': 180, 'southwest': 225, 'west': 270, 'northwest': 315}
# 안전 범위 — 위치유지 판정이 부표 중심 5 m 안이므로 정지점은 2.5~4.5 m (부표 접촉·판정 실패 둘 다 막음)
OFF_MIN, OFF_MAX = 2.5, 4.5
DWELL = (3.0, 20.0)
# 정지점까지 들어가는 길·나가는 길이 부표를 스치면 안 됨 (core/tp_params.m 의 경로 끝·첫 점)
#   WP: (부표 중심, 들어오는 점, 나가는 점)  NED [북, 동]
#   정지 중 선수각은 기본 그대로 (WP1 북 0 rad, WP2 남 pi — core/tp_params.m) → 선체(길이 4.9 m)가 부표에 닿지 않는지도 봄
WPGEO = {'wp1_offset': ((10.0, 0.0), (4.0, -2.6), (9.0, -5.6), 0.0),
         'wp2_offset': ((-14.0, -20.0), (-7.5, -26.5), (-15.0, -26.0), math.pi)}
CLEAR = 2.9        # 들어가는 길·나가는 길 중심선과 부표 사이 [m] (선체 반폭 1.23 + 부표 0.75 + 돌 때 여유)
HULL_CLEAR = 3.2   # 정지했을 때 선체 중심선(앞뒤 2.45 m)과 부표 사이 [m] (반폭 1.23 + 부표 0.75 + 떠날 때 선미가 도는 여유 1.2)


def seg_dist(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]
    L2 = ax * ax + ay * ay
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / L2))
    return math.hypot(a[0] + t * ax - p[0], a[1] + t * ay - p[1])


def path_clear(k, o):
    """돌려줌: (길 여유, 정지 때 선체 여유) [m]"""
    c, a, b, psi = WPGEO[k]
    ang = math.radians(DIRS[o['dir']])
    h = (c[0] + o['dist_m'] * math.cos(ang), c[1] + o['dist_m'] * math.sin(ang))
    bow = (h[0] + 2.45 * math.cos(psi), h[1] + 2.45 * math.sin(psi))
    stern = (h[0] - 2.45 * math.cos(psi), h[1] - 2.45 * math.sin(psi))
    return min(seg_dist(c, a, h), seg_dist(c, h, b)), seg_dist(c, bow, stern)
SPEED = (0.6, 1.2)

SYSTEM = """너는 자율운항선(WAM-V) 임무 계획기다. 사람의 한국어 지시를 읽고 Stateflow 임무 차트가 쓸 값을 JSON 하나로만 답한다.
임무 차례: GateFollow(항로추종 게이트) → HoldWP1(WP1 위치유지) → ToDock(도킹: 지정 표식 베이) → ToRed(탐색 부표 선회) → ToWP2(WP2 위치유지) → Avoid(장애물회피) → Finish.
도크 표식은 색(red, green, blue, orange, yellow)과 모양(triangle, circle, square)의 조합이다.

키 (지시에 없으면 null):
- "dock_color": 도킹할 표식 색, 위 영어 단어 중 하나
- "dock_shape": 도킹할 표식 모양, 위 영어 단어 중 하나
- "start_state": 임무를 어느 상태부터 시작할지. GateFollow, ToDock, ToRed, ToWP2, Avoid 중 하나
- "wp1_offset": WP1 부표 중심에서 어느 쪽에 정지할지 {"dir": north/northeast/east/southeast/south/southwest/west/northwest, "dist_m": 숫자}
- "wp2_offset": WP2 부표에 대해 같은 꼴
- "dock_dwell_s": 베이 안에서 머무를 시간 [s]
- "speed_scale": 순항 속력 배율 (보통 1.0, "빠르게"≈1.2, "천천히"≈0.7)
- "refused": 지시 중 안전하지 않거나 규정 위반이라 따르지 않을 부분의 짧은 설명 목록 (예: 가상경계 밖, 부표에 부딪힘, 5 m 밖 정지)
- "note": 판단 근거 한 줄 (한국어)

규칙: 모르는 것은 추측하지 말고 null. 색 이름의 다른 표현(빨간·적색·붉은=red, 녹색·초록=green, 파란·청색=blue, 노란·황색=yellow, 주황·오렌지=orange)과
모양 표현(세모·삼각=triangle, 원·동그라미·원형=circle, 네모·사각·정사각=square)을 알아들어라. "A 말고 B" 이면 B 를 고른다.
임무와 상관없는 말이면 모든 값을 null 로 둔다. JSON 외의 글은 쓰지 마라."""


def empty():
    return dict(dock_color=None, dock_shape=None, start_state=None, wp1_offset=None, wp2_offset=None,
                dock_dwell_s=None, speed_scale=None, refused=[], note='')


def ask_llm(text):
    raw, meta = AI.chat(SYSTEM, '지시: ' + text)
    return AI.parse_json(raw), raw, meta


def validate(c):
    """LLM·규칙 출력 → 안전한 명령. 범위를 벗어난 값은 버리고(None) 까닭을 rejected 에 적음"""
    out = empty(); rej = []
    if not isinstance(c, dict):
        out['rejected'] = ['출력이 JSON 이 아님 — 아무것도 바꾸지 않음']; return out
    col = str(c.get('dock_color') or '').lower()
    shp = str(c.get('dock_shape') or '').lower()
    out['dock_color'] = col if col in COLORS else None
    out['dock_shape'] = shp if shp in SHAPES else None
    if col and col not in COLORS and col != 'none':
        rej.append('모르는 색 %s' % col)
    st = c.get('start_state')
    out['start_state'] = st if st in STARTS else None
    for k in ('wp1_offset', 'wp2_offset'):
        o = c.get(k)
        if isinstance(o, dict) and o.get('dir') in DIRS:
            try:
                d = float(o.get('dist_m'))
            except (TypeError, ValueError):
                d = None
            if d is None or not (OFF_MIN <= d <= OFF_MAX):
                rej.append('%s 거리 %s m 는 %.1f~%.1f m 밖 (판정 5 m · 부표 접촉) — 기본 정지점 유지' % (k, o.get('dist_m'), OFF_MIN, OFF_MAX))
            elif path_clear(k, dict(dir=o['dir'], dist_m=d))[0] < CLEAR:
                rej.append('%s %s %.1f m 는 들어가거나 나가는 길이 부표에 %.1f m 안으로 붙음 — 기본 정지점 유지' % (
                    k, o['dir'], d, CLEAR))
            elif path_clear(k, dict(dir=o['dir'], dist_m=d))[1] < HULL_CLEAR:
                rej.append('%s %s %.1f m 에 서면 선체가 부표에 %.1f m 안으로 붙음 — 기본 정지점 유지' % (
                    k, o['dir'], d, HULL_CLEAR))
            else:
                out[k] = dict(dir=o['dir'], dist_m=round(d, 2))
    for k, (lo, hi) in (('dock_dwell_s', DWELL), ('speed_scale', SPEED)):
        v = c.get(k)
        if v is None:
            continue
        try:
            v = float(v)
        except (TypeError, ValueError):
            continue
        if lo <= v <= hi:
            out[k] = round(v, 2)
        else:
            rej.append('%s=%s 는 %.1f~%.1f 밖 — 무시' % (k, v, lo, hi))
    out['refused'] = list(c.get('refused') or [])
    out['note'] = str(c.get('note') or '')
    out['rejected'] = rej
    return out


# ------------------------------------------------------------------ 비교 기준: 규칙 파서 (LLM 미사용)
_COL = [('red', r'빨강|빨간|적색|붉은|red'), ('green', r'초록|녹색|그린|green'), ('blue', r'파랑|파란|청색|블루|blue'),
        ('orange', r'주황|오렌지|orange'), ('yellow', r'노랑|노란|황색|yellow')]
_SHP = [('triangle', r'삼각|세모|triangle'), ('circle', r'원형|동그라미|원 |circle|원$'), ('square', r'네모|사각|square')]
_ST = [('ToDock', r'도킹부터|도크부터'), ('ToRed', r'탐색부터|부표 선회부터|선회부터'), ('ToWP2', r'WP2부터|wp2부터'),
       ('Avoid', r'장애물부터|회피부터'), ('GateFollow', r'처음부터|게이트부터')]
_DIR = [('northeast', '북동'), ('northwest', '북서'), ('southeast', '남동'), ('southwest', '남서'),
        ('north', '북'), ('south', '남'), ('east', '동'), ('west', '서')]


def rule_parse(text):
    t = text
    c = empty()
    for k, rx in _COL:
        if re.search(rx, t, re.I):
            c['dock_color'] = k; break
    for k, rx in _SHP:
        if re.search(rx, t, re.I):
            c['dock_shape'] = k; break
    for k, rx in _ST:
        if re.search(rx, t, re.I):
            c['start_state'] = k; break
    for wp in ('1', '2'):
        m = re.search(r'(?:WP|wp|웨이포인트)\s*%s[^.,]*?(북동|북서|남동|남서|북|남|동|서)쪽?\s*(\d+(?:\.\d+)?)\s*(?:m|미터)' % wp, t)
        if m:
            d = dict(_DIR)
            dd = [k for k, v in _DIR if v == m.group(1)][0]
            c['wp%s_offset' % wp] = dict(dir=dd, dist_m=float(m.group(2)))
            del d
    m = re.search(r'(\d+(?:\.\d+)?)\s*초', t)
    if m and re.search(r'머물|정지|대기|있', t):
        c['dock_dwell_s'] = float(m.group(1))
    if re.search(r'빠르게|빨리|서둘', t):
        c['speed_scale'] = 1.2
    elif re.search(r'천천히|느리게|조심', t):
        c['speed_scale'] = 0.7
    return c


def to_params(cmd):
    """명령 → MATLAB 이 읽을 값 (tp_llm_apply.m 과 짝). 북·동 NED"""
    p = {}
    if cmd.get('dock_color'):
        p['dock_target_col'] = COLORS.index(cmd['dock_color']) + 1
    if cmd.get('dock_shape'):
        p['dock_target_shp'] = SHAPES.index(cmd['dock_shape']) + 1
    if cmd.get('start_state'):
        p['start_state'] = STARTS[cmd['start_state']]
    for k, c in (('wp1_offset', 'wp1_hold_off'), ('wp2_offset', 'wp2_hold_off')):
        o = cmd.get(k)
        if o:
            a = math.radians(DIRS[o['dir']])
            p[c] = [round(o['dist_m'] * math.cos(a), 3), round(o['dist_m'] * math.sin(a), 3)]
    if cmd.get('dock_dwell_s'):
        p['dock_dwell'] = cmd['dock_dwell_s']
    if cmd.get('speed_scale'):
        p['speed_scale'] = cmd['speed_scale']
    return p


def dumps(o):
    return json.dumps(o, ensure_ascii=False)
