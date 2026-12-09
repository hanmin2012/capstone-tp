#!/usr/bin/env python3
"""tp_rl_train — F4: 위치유지 구간 정책을 강화학습으로 학습 (NumPy 만, CPU 4 코어에서 몇 분)

알고리즘: 진화전략(ES, Salimans et al. 2017 "Evolution Strategies as a Scalable Alternative to RL")
  - 정책 = MLP 7→16→16→3 (tanh), 보상 = tp_rl_env.rollout 의 에피소드 보상 합
  - 한 세대: 정책 θ 둘레로 잡음 ±σε 를 준 2·POP 개 정책을 같은 처음 상태 묶음으로 돌림(공통 난수)
    → 순위 정규화한 보상으로 경사 추정 → Adam
  - 도메인 무작위화: 운동모델 계수 ±30 %, 추력 지연 1~3 주기, 느린 외란 (가재보와의 차이에 대비)
나오는 것:
  results/f4_rl/tp_rl_curve.csv   세대별 평균 보상 · 판정 통과율 (학습 곡선)
  results/f4_rl/tp_rl_theta.npy   학습된 정책 가중치
  core/tp_rl_weights.m         같은 가중치를 MATLAB 함수로 (Simulink RLPolicy 블록이 씀)
실행:  python3 ai/f4_rl/tp_rl_train.py [--iters 300] [--seed 1]
"""
import argparse
import csv
import os
import time

import numpy as np

import tp_rl_env as E

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))


def ranks(f):
    r = np.empty(len(f)); r[np.argsort(f)] = np.arange(len(f))
    return r / (len(f) - 1) - 0.5


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--iters", type=int, default=400)
    ap.add_argument('--pop', type=int, default=48)       # 잡음 쌍 수 (정책 2·pop 개)
    ap.add_argument('--eps', type=int, default=6)        # 정책 하나당 에피소드 수
    ap.add_argument('--sigma', type=float, default=0.06)
    ap.add_argument('--lr', type=float, default=0.03)
    ap.add_argument('--T', type=float, default=40.0)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--export-only', action='store_true', help='저장된 tp_rl_theta.npy 를 core/tp_rl_weights.m 로만 다시 씀')
    a = ap.parse_args()
    if a.export_only:
        export_m(np.load(os.path.join(ROOT, 'results', 'f4_rl', 'tp_rl_theta.npy')), os.path.join(ROOT, 'core', 'tp_rl_weights.m'), a)
        return
    rng = np.random.default_rng(a.seed)
    out = os.path.join(ROOT, 'results', 'f4_rl'); os.makedirs(out, exist_ok=True)

    theta = rng.standard_normal(E.NPARAM) * 0.1
    m = np.zeros_like(theta); v = np.zeros_like(theta); b1, b2 = 0.9, 0.999
    # 평가용 고정 묶음 (학습에 안 씀) — 학습 곡선의 "검증" 값
    val = E.make_starts(np.random.default_rng(12345), 64)
    rows = []; best = (-1e9, theta.copy()); t0 = time.time()
    for it in range(1, a.iters + 1):
        eps = rng.standard_normal((a.pop, E.NPARAM))
        th = np.concatenate([theta + a.sigma * eps, theta - a.sigma * eps])      # 2·pop
        st = E.make_starts(rng, a.eps)                                            # 같은 처음 상태를 모든 정책에
        B = len(th) * a.eps
        big = dict(x=np.tile(st['x'], (len(th), 1)), M=np.tile(st['M'], (len(th), 1)),
                   delay=np.tile(st['delay'], len(th)), dist_scale=1.0, seed=st['seed'])
        TH = np.repeat(th, a.eps, axis=0)
        R, met, _ = E.rollout(lambda x, tgt: E.policy(TH, E.observe(x, tgt)), big, T=a.T)
        f = R.reshape(len(th), a.eps).mean(1)
        rk = ranks(f)
        g = ((rk[:a.pop] - rk[a.pop:])[:, None] * eps).sum(0) / (2 * a.pop * a.sigma) - 0.005 * theta
        m = b1 * m + (1 - b1) * g; v = b2 * v + (1 - b2) * g * g
        theta = theta + a.lr * (m / (1 - b1 ** it)) / (np.sqrt(v / (1 - b2 ** it)) + 1e-8)
        if it % 5 == 0 or it == 1:
            Th = np.tile(theta, (len(val['x']), 1))
            Rv, mv, _ = E.rollout(lambda x, tgt: E.policy(Th, E.observe(x, tgt)), val, T=a.T)
            row = dict(iter=it, episodes=it * B, train_return=float(f.mean()), val_return=float(Rv.mean()),
                       val_pass=float(np.mean(~np.isnan(mv['t_judge']))),
                       val_t_judge=float(np.nanmedian(mv['t_judge'])) if np.any(~np.isnan(mv['t_judge'])) else float('nan'),
                       val_rms_pos=float(np.mean(mv['rms_pos_ss'])), wall_s=round(time.time() - t0, 1))
            rows.append(row)
            if Rv.mean() > best[0]:
                best = (Rv.mean(), theta.copy())
            print('[rl] it %4d  train %7.2f  val %7.2f  통과 %.2f  t_judge %.1f s  rms %.2f m  (%.0f s)' %
                  (it, row['train_return'], row['val_return'], row['val_pass'], row['val_t_judge'], row['val_rms_pos'], row['wall_s']), flush=True)
    theta = best[1]
    with open(os.path.join(out, 'tp_rl_curve.csv'), 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    np.save(os.path.join(out, 'tp_rl_theta.npy'), theta)
    export_m(theta, os.path.join(ROOT, 'core', 'tp_rl_weights.m'), a)
    print('[rl] 끝 — 가장 좋은 검증 보상 %.2f, 가중치 core/tp_rl_weights.m' % best[0])


def export_m(theta, path, a):
    W1, b1, W2, b2, W3, b3 = E.unpack(theta)

    def mat(A):
        A = np.atleast_2d(A)
        return '[' + '; '.join(' '.join('%.9g' % x for x in r) for r in A) + ']'
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write('function [W1, b1, W2, b2, W3, b3, tau_max] = tp_rl_weights()\n%#codegen\n')
        fh.write('% TP_RL_WEIGHTS  F4 학습된 위치유지 정책 가중치 — ai/f4_rl/tp_rl_train.py 가 만든 파일 (손으로 고치지 말 것)\n')
        fh.write('%%   MLP %d→%d→%d→%d tanh, ES 세대 %d, seed %d\n' % (E.NOBS, E.H1, E.H2, E.NACT, a.iters, a.seed))
        for nm, A in (('W1', W1), ('b1', b1), ('W2', W2), ('b2', b2), ('W3', W3), ('b3', b3)):
            fh.write('%s = %s;\n' % (nm, mat(A)))
        fh.write('tau_max = %s;\nend\n' % mat(E.TAU_MAX))


if __name__ == '__main__':
    main()
