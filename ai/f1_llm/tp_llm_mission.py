#!/usr/bin/env python3
"""tp_llm_mission — F1: 자연어 지시 한 줄을 LLM 으로 읽어 임무 명령 파일을 만듦

  export GEMINI_API_KEY=...        (없으면 규칙 파서로 되돌아감 — 로그에 그렇게 적힘)
  python3 ai/f1_llm/tp_llm_mission.py "초록 동그라미 베이에 도킹하고 WP1 에서는 부표 남쪽 3 m 에 서"
  python3 ai/f1_llm/tp_llm_mission.py --rules "…"     # LLM 없이 규칙 파서만 (비교용)
나오는 것:
  results/f1_llm/tp_llm_cmd.json   지금 적용할 명령 (MATLAB: setup 에서 TP_USE_LLM = true → core/tp_llm_apply.m)
  results/f1_llm/tp_llm_log.jsonl  프롬프트 · LLM 원문 출력 · 검증 결과 · 지연 (한 줄 = 한 번)
"""
import os
import sys
import time

import tp_llm_core as C

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
OUT = os.path.join(ROOT, 'results', 'f1_llm')


def main():
    args = sys.argv[1:]
    rules = '--rules' in args
    args = [a for a in args if a != '--rules']
    if not args:
        print(__doc__); sys.exit(1)
    text = ' '.join(args)
    os.makedirs(OUT, exist_ok=True)
    raw = parsed = None; meta = dict(model=None, latency_s=0.0, error=None)
    if not rules and C.AI.available():
        parsed, raw, meta = C.ask_llm(text)
    if parsed is None:
        src = 'rules' if rules else 'rules_fallback'   # LLM 실패·키 없음 → 규칙 파서 (안전: 같은 검증을 거침)
        t0 = time.time(); parsed = C.rule_parse(text); meta['latency_s'] = round(time.time() - t0, 4)
    else:
        src = 'llm'
    cmd = C.validate(parsed)
    params = C.to_params(cmd)
    rec = dict(time=time.strftime('%Y-%m-%d %H:%M:%S'), source=src, text=text, system_prompt=C.SYSTEM,
               user_prompt='지시: ' + text, llm_raw_output=raw, parsed=parsed, validated=cmd, params=params, **meta)
    with open(os.path.join(OUT, 'tp_llm_log.jsonl'), 'a', encoding='utf-8') as fh:
        fh.write(C.dumps(rec) + '\n')
    with open(os.path.join(OUT, 'tp_llm_cmd.json'), 'w', encoding='utf-8') as fh:
        fh.write(C.dumps(dict(text=text, source=src, time=rec['time'], model=meta.get('model'), cmd=cmd, params=params)))
    print('[f1] %s (%s, %.2f s)' % (src, meta.get('model'), meta.get('latency_s') or 0))
    if raw:
        print('[f1] LLM 출력:', raw.strip()[:500])
    print('[f1] 검증 뒤 명령:', C.dumps(cmd))
    print('[f1] MATLAB 에 넣을 값:', C.dumps(params))
    print('[f1] 적용: MATLAB 에서  TP_USE_LLM = true; setup   (results/f1_llm/tp_llm_cmd.json)')


if __name__ == '__main__':
    main()
