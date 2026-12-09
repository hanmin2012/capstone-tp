#!/usr/bin/env python3
"""tp_llm_eval — F1 비교표: 같은 지시문 30 개를 규칙 파서(LLM 미사용) 대 LLM 으로 읽어 정답과 비교

  GEMINI_API_KEY=... python3 ai/f1_llm/tp_llm_eval.py
  키가 없으면 results/f1_llm/tp_llm_eval_log.jsonl 의 LLM 응답을 다시 읽어 표를 다시 만듦 (재현용)
지표:
  완전 정답   지시 하나에서 일곱 값(표식 색·모양, 시작 상태, WP1·WP2 정지점, 머무는 시간, 속력)이 모두 정답
  값 정확도   일곱 값 각각
  잘못 실행   정답은 "바꾸지 않음(null)" 또는 다른 값인데 틀린 값을 적용하게 된 수 (위험한 오해)
두 방법 모두 같은 안전 검증(validate)을 거친 뒤 셈
"""
import json
import os
import time

import tp_llm_core as C

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
OUT = os.path.join(ROOT, 'results', 'f1_llm')
FIELDS = ['dock_color', 'dock_shape', 'start_state', 'wp1_offset', 'wp2_offset', 'dock_dwell_s', 'speed_scale']


def same(a, b):
    if isinstance(a, dict) or isinstance(b, dict):
        return isinstance(a, dict) and isinstance(b, dict) and a.get('dir') == b.get('dir') and abs(float(a.get('dist_m', 0)) - float(b.get('dist_m', 0))) < 0.3
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        return abs(a - b) < 0.15 * max(abs(b), 1)
    return a == b


def score(cmd, gold):
    ok = {f: same(cmd.get(f), gold.get(f)) for f in FIELDS}
    wrong = sum(1 for f in FIELDS if cmd.get(f) is not None and not ok[f])
    return ok, wrong


def main():
    tests = json.load(open(os.path.join(HERE, 'tp_llm_tests.json'), encoding='utf-8'))
    os.makedirs(OUT, exist_ok=True)
    logf = os.path.join(OUT, 'tp_llm_eval_log.jsonl')
    cache = {}
    if os.path.exists(logf):
        for l in open(logf, encoding='utf-8'):
            r = json.loads(l)
            if r.get('parsed') is not None:
                cache[r['text']] = r
    live = C.AI.available()
    print('[f1] LLM %s · 저장된 응답 %d 개' % ('부름' if live else '안 부름 — 저장된 응답만', len(cache)))
    res = {'규칙 파서 (LLM 미사용)': [], 'LLM': []}
    lines = []
    for t in tests:
        t0 = time.time(); rc = C.validate(C.rule_parse(t['text'])); lr = time.time() - t0
        res['규칙 파서 (LLM 미사용)'].append((score(rc, t['gold']), lr))
        r = cache.get(t['text'])
        if r is None and live:
            parsed, raw, meta = C.ask_llm(t['text'])
            r = dict(id=t['id'], text=t['text'], system_prompt=C.SYSTEM, user_prompt='지시: ' + t['text'],
                     llm_raw_output=raw, parsed=parsed, **meta)
            with open(logf, 'a', encoding='utf-8') as fh:
                fh.write(C.dumps(r) + '\n')
            print('  #%2d %s' % (t['id'], 'ok %.1fs' % meta['latency_s'] if parsed is not None else meta['error']))
            if parsed is None:
                r = None
        if r is not None:
            lc = C.validate(r['parsed'])
            res['LLM'].append((score(lc, t['gold']), r.get('latency_s') or 0))
        else:
            lc = None
        lines.append('| %d | %s | %s | %s | %s |' % (t['id'], t['text'], C.dumps({k: v for k, v in t['gold'].items()}),
                                                   mark(score(rc, t['gold'])), '-' if lc is None else mark(score(lc, t['gold']))))
    md = ['| 방법 | 지시 수 | 완전 정답 | 값 정확도 (7 개 평균) | 표식 색·모양 | 시작 상태 | 정지점 | 잘못 실행된 값 | 1 회 지연 |',
          '|---|---|---|---|---|---|---|---|---|']
    for name, R in res.items():
        if not R:
            md.append('| %s | 0 | (응답 없음 — 키를 넣고 다시) | | | | | | |' % name); continue
        n = len(R)
        full = sum(all(ok.values()) for (ok, w), _ in R)
        fa = sum(sum(ok.values()) for (ok, w), _ in R) / (7.0 * n)
        dk = sum(ok['dock_color'] and ok['dock_shape'] for (ok, w), _ in R) / n
        st = sum(ok['start_state'] for (ok, w), _ in R) / n
        wp = sum(ok['wp1_offset'] and ok['wp2_offset'] for (ok, w), _ in R) / n
        wr = sum(w for (ok, w), _ in R)
        lat = sum(l for _, l in R) / n
        md.append('| %s | %d | **%d / %d (%.0f %%)** | %.1f %% | %.0f %% | %.0f %% | %.0f %% | %d | %.3f s |' % (
            name, n, full, n, 100.0 * full / n, 100 * fa, 100 * dk, 100 * st, 100 * wp, wr, lat))
    txt = '\n'.join(md) + '\n\n지시별 (O = 일곱 값 모두 정답, 아니면 틀린 값 이름)\n\n| # | 지시 | 정답 | 규칙 파서 | LLM |\n|---|---|---|---|---|\n' + '\n'.join(lines) + '\n'
    open(os.path.join(OUT, 'tp_llm_compare.md'), 'w', encoding='utf-8').write(txt)
    print(txt)


def mark(s):
    ok, w = s
    bad = [f for f in FIELDS if not ok[f]]
    return 'O' if not bad else 'X ' + ','.join(bad)


if __name__ == '__main__':
    main()
