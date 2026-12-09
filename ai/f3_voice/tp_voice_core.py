"""tp_voice_core — F3: 녹음 파일(wav) → 글자(음성인식) → 명령 (시작·중단·목표 변경) + 인식 실패 시 안전 판단

음성인식 엔진 (환경변수 TP_ASR):
  whisper (기본) — faster-whisper, 인터넷 없이 CPU 로 돎.  pip install faster-whisper  (처음 한 번 모델을 받음)
                   TP_ASR_MODEL=small (기본) · base · medium
  gemini         — Gemini 에 오디오를 보냄 (GEMINI_API_KEY 필요). 신뢰도 값이 없어 규칙 판정만 씀

명령 코드 (/tp/voice, core/tp_voice_step.m 과 같음): 1 시작 · 2 중단 · 3 목표(지정 표식) 변경 · 9 거부(인식 실패)
안전 규칙 (decide):
  ① 소리가 없거나(no_speech) 인식 신뢰도가 낮으면 → 거부 (아무것도 안 바꿈: 가던 대로 / 멈춰 있던 대로)
  ② "중단" 낱말이 있으면 다른 낱말이 같이 있어도 중단 (멈추는 쪽이 안전)
  ③ "시작" 은 배를 움직이게 하므로 더 높은 신뢰도를 요구
  ④ 목표 변경은 색과 모양이 둘 다 들려야 함. 하나만이면 거부
  ⑤ 해당 없는 말 → 거부
비교 기준 naive_decide: 신뢰도를 보지 않고 먼저 찾은 낱말을 그대로 실행 (안전 규칙 없음)
"""
import base64
import os
import re
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

# "정지" 를 짧게 말하면 인식기가 "공지"·"공기" 등으로 잘못 적는 일이 실제 시연에서 나옴 (2026-12-09 로그)
# → 정지로 받음. 정지는 안전 쪽이라 잘못 받아도 제자리에 멈출 뿐임
STOP = r'정지|중단|중지|멈춰|멈춤|멈추|스톱|스탑|그만|stop|공지|공기|종지|정치|전지'
START = r'시작|출발|재개|계속|스타트|start'
COLORS = [(1, r'빨강|빨간|적색|붉은|red'), (2, r'초록|녹색|그린|green'), (3, r'파랑|파란|청색|블루|blue'),
          (4, r'주황|오렌지|orange'), (5, r'노랑|노란|황색|yellow')]
SHAPES = [(1, r'삼각|세모|triangle'), (2, r'원형|동그라미|circle'), (3, r'네모|사각|square')]
CHANGE = r'변경|바꿔|바꾸|목표|베이|표식|도킹'
PROMPT_KO = '정지. 중단. 시작. 출발. 재개. 목표 변경 빨강 삼각형. 초록 원형. 파랑 네모. 노랑. 주황.'   # 인식기 낱말 힌트

# 신뢰도 문턱 (whisper avg_logprob: 0 에 가까울수록 확실)
LOGP_MIN = -1.0        # 이보다 낮으면 거부
LOGP_START = -0.7      # "시작" 은 더 확실해야 함
NOSPEECH_MAX = 0.6

_model = [None]


def transcribe(path):
    """돌려줌: (글자, 신뢰도 dict{logp, nospeech, engine})"""
    eng = os.environ.get('TP_ASR', 'whisper')
    if eng == 'gemini':
        import tp_ai_client as AI
        b64 = base64.b64encode(open(path, 'rb').read()).decode()
        txt, meta = AI.chat('너는 받아쓰기 기계다. 들린 한국어를 그대로 글자로만 적어라. 아무 말도 없으면 빈 글자.',
                            [{'type': 'text', 'text': '받아써.'},
                             {'type': 'input_audio', 'input_audio': {'data': b64, 'format': 'wav'}}])
        return (txt or '').strip(), dict(logp=None, nospeech=None, engine='gemini', error=meta.get('error'))
    if _model[0] is None:
        from faster_whisper import WhisperModel
        _model[0] = WhisperModel(os.environ.get('TP_ASR_MODEL', 'small'), device='cpu', compute_type='int8')
    segs, info = _model[0].transcribe(path, language='ko', beam_size=5, initial_prompt=PROMPT_KO,
                                      vad_filter=True, condition_on_previous_text=False)
    segs = list(segs)
    if not segs:
        return '', dict(logp=-9.0, nospeech=1.0, engine='whisper')
    txt = ' '.join(s.text.strip() for s in segs)
    n = sum(max(len(s.text), 1) for s in segs)
    logp = sum(s.avg_logprob * max(len(s.text), 1) for s in segs) / n
    nosp = max(s.no_speech_prob for s in segs)
    return txt, dict(logp=round(logp, 3), nospeech=round(nosp, 3), engine='whisper')


def _find(table, t):
    hits = [c for c, rx in table if re.search(rx, t, re.I)]
    return hits


def decide(text, conf):
    """→ (명령, 색, 모양, 까닭)  명령 9 = 거부"""
    t = (text or '').strip()
    logp, nosp = conf.get('logp'), conf.get('nospeech')
    if not t:
        return 9, 0, 0, '들린 말이 없음'
    if nosp is not None and nosp > NOSPEECH_MAX:
        return 9, 0, 0, '말소리가 아님 (no_speech %.2f)' % nosp
    if logp is not None and logp < LOGP_MIN:
        return 9, 0, 0, '인식 신뢰도 낮음 (%.2f < %.1f)' % (logp, LOGP_MIN)
    if re.search(STOP, t, re.I):
        return 2, 0, 0, '중단 (중단 낱말이 있으면 늘 중단 — 안전 우선)'
    cols, shps = _find(COLORS, t), _find(SHAPES, t)
    if cols or shps or re.search(CHANGE, t):
        if len(cols) == 1 and len(shps) == 1:
            return 3, cols[0], shps[0], '목표 변경'
        if cols or shps:
            return 9, 0, 0, '목표 변경인데 색·모양이 하나씩 분명히 안 들림 (색 %s, 모양 %s)' % (cols, shps)
    if re.search(START, t, re.I):
        if logp is not None and logp < LOGP_START:
            return 9, 0, 0, '시작은 더 확실해야 함 (%.2f < %.1f)' % (logp, LOGP_START)
        return 1, 0, 0, '시작'
    return 9, 0, 0, '명령 낱말이 없음'


def naive_decide(text, conf):
    """비교 기준 (안전 규칙 없음): 신뢰도 무시, 먼저 나온 낱말을 실행, 색·모양 하나만 들려도 기본값으로 채움"""
    t = (text or '').strip()
    cands = []
    for code, rx in ((1, START), (2, STOP)):
        m = re.search(rx, t, re.I)
        if m:
            cands.append((m.start(), code))
    cols, shps = _find(COLORS, t), _find(SHAPES, t)
    if cols or shps:
        m = min([re.search(rx, t, re.I).start() for c, rx in COLORS + SHAPES if re.search(rx, t, re.I)])
        cands.append((m, 3))
    if not cands:
        return 0, 0, 0, '없음'
    code = min(cands)[1]
    if code == 3:
        return 3, (cols or [2])[0], (shps or [2])[0], '목표 변경'
    return code, 0, 0, '첫 낱말'


def label_from_name(fn):
    """파일 이름이 정답: start_*.wav · stop_*.wav · change_<색>_<모양>_*.wav · other_*.wav (명령 아님 → 거부가 정답)"""
    b = os.path.basename(fn).lower()
    if b.startswith('start'):
        return 1, 0, 0
    if b.startswith('stop'):
        return 2, 0, 0
    if b.startswith('change'):
        p = b.split('_')
        col = {'red': 1, 'green': 2, 'blue': 3, 'orange': 4, 'yellow': 5}.get(p[1], 0)
        shp = {'triangle': 1, 'circle': 2, 'square': 3}.get(p[2], 0)
        return 3, col, shp
    return 9, 0, 0
