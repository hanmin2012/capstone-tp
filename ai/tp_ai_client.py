"""tp_ai_client — F1(LLM)·F2(VLM) 공통: OpenAI 호환 chat/completions 를 표준 라이브러리(urllib)만으로 부름

기본은 Google Gemini 의 OpenAI 호환 주소. 키는 환경변수로만 받음 (저장소에 절대 넣지 말 것).
  export GEMINI_API_KEY=...            # 또는 TP_AI_KEY
  export TP_AI_MODEL=gemini-3.8-flash  # 생략하면 아래 기본값. 없는 이름이면 모델 목록에서 flash 를 골라 씀
  export TP_AI_BASE=...                # 다른 곳(OpenAI, Ollama http://localhost:11434/v1/ 등)을 쓸 때
키가 없으면 available() 가 False → 부르는 쪽이 규칙 기반(OpenCV·정규식)으로 되돌아감. run_all.sh 는 키 없이 돎.
"""
import base64
import json
import os
import time
import urllib.error
import urllib.request

BASE = os.environ.get('TP_AI_BASE', 'https://generativelanguage.googleapis.com/v1beta/openai/')
MODEL = os.environ.get('TP_AI_MODEL', 'gemini-3.8-flash')
MIN_GAP = float(os.environ.get('TP_AI_MIN_GAP', '6.5'))   # 무료 등급 분당 요청 한도(약 10 회) 를 지키려는 간격 [s]
_last = [0.0]
_model = [None]


def key():
    return os.environ.get('TP_AI_KEY') or os.environ.get('GEMINI_API_KEY') or os.environ.get('GOOGLE_API_KEY') or ''


def available():
    return bool(key()) or 'localhost' in BASE or '127.0.0.1' in BASE


def _req(path, body=None, timeout=60):
    url = BASE.rstrip('/') + '/' + path
    data = None if body is None else json.dumps(body).encode('utf-8')
    rq = urllib.request.Request(url, data=data, method='GET' if body is None else 'POST')
    rq.add_header('Content-Type', 'application/json')
    if key():
        rq.add_header('Authorization', 'Bearer ' + key())
    with urllib.request.urlopen(rq, timeout=timeout) as r:
        return json.loads(r.read().decode('utf-8'))


def pick_model():
    """설정한 모델 이름이 없을 때 목록에서 flash 계열(lite·image·tts·live 제외)을 고름"""
    try:
        ids = [m.get('id', '') for m in _req('models').get('data', [])]
    except Exception:  # noqa: BLE001
        return MODEL
    ids = [i.split('/')[-1] for i in ids]
    good = [i for i in ids if 'flash' in i and not any(b in i for b in ('lite', 'image', 'tts', 'live', 'audio', 'thinking', 'exp'))]
    good.sort(reverse=True)
    return good[0] if good else (ids[0] if ids else MODEL)


def image_part(path_or_bytes, mime='image/jpeg'):
    b = path_or_bytes if isinstance(path_or_bytes, (bytes, bytearray)) else open(path_or_bytes, 'rb').read()
    return {'type': 'image_url', 'image_url': {'url': 'data:%s;base64,%s' % (mime, base64.b64encode(b).decode())}}


def chat(system, user_parts, temperature=0.0, timeout=60, retries=3):
    """돌려줌: (응답 글자, 메타 dict{model, latency_s, error})"""
    if not available():
        return None, dict(model=None, latency_s=0.0, error='no_key')
    model = _model[0] or MODEL
    content = user_parts if isinstance(user_parts, list) else [{'type': 'text', 'text': user_parts}]
    body = dict(model=model, temperature=temperature,
                messages=[{'role': 'system', 'content': system}, {'role': 'user', 'content': content}])
    err = None
    for k in range(retries):
        wait = MIN_GAP - (time.time() - _last[0])
        if wait > 0:
            time.sleep(wait)
        t0 = time.time(); _last[0] = t0
        try:
            r = _req('chat/completions', body, timeout)
            _model[0] = model
            return r['choices'][0]['message']['content'], dict(model=model, latency_s=round(time.time() - t0, 2), error=None)
        except urllib.error.HTTPError as e:
            msg = e.read().decode('utf-8', 'replace')[:300]
            err = 'HTTP %d %s' % (e.code, msg)
            if e.code in (400, 404) and 'model' in msg.lower() and k == 0:
                model = pick_model(); body['model'] = model
                print('[ai] 모델 이름을 %s 로 바꿈 (TP_AI_MODEL 로 정할 수 있음)' % model)
                continue
            if e.code == 429:
                time.sleep(20 * (k + 1)); continue
            if e.code >= 500:
                time.sleep(5); continue
            break
        except Exception as e:  # noqa: BLE001  (시간 초과·망 끊김)
            err = repr(e); time.sleep(3)
    return None, dict(model=model, latency_s=round(time.time() - _last[0], 2), error=err)


def parse_json(text):
    """```json ... ``` 이나 앞뒤 말이 붙어 와도 첫 { ... } 를 읽음. 실패하면 None"""
    if not text:
        return None
    s = text.strip()
    if '```' in s:
        parts = s.split('```')
        for p in parts:
            p = p.strip()
            if p.startswith('json'):
                p = p[4:]
            if p.strip().startswith('{') or p.strip().startswith('['):
                s = p; break
    i = min([j for j in (s.find('{'), s.find('[')) if j >= 0], default=-1)
    if i < 0:
        return None
    for j in range(len(s), i, -1):
        try:
            return json.loads(s[i:j])
        except Exception:  # noqa: BLE001
            continue
    return None
