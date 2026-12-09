#!/usr/bin/env python3
"""tp_rl_eval — F4 비교표: 학습 정책(RL) 대 고전 PID, 같은 처음 상태 묶음으로

조건 세 가지 (각 200 에피소드, 40 s):
  nominal   — 운동모델 기본 계수, 추력 지연 1 주기, 외란 기본
  random    — 학습 때와 같은 무작위화 (계수 ±30 %, 지연 1~3 주기)
  heavy     — 무작위화 + 외란 2 배 (학습 때 본 적 없음)
나오는 것: results/f4_rl/tp_rl_compare.csv · .md, results/f4_rl/tp_rl_curve.png, results/f4_rl/tp_rl_traj.png
실행: python3 ai/f4_rl/tp_rl_eval.py
"""
import csv
import os

import numpy as np

import tp_rl_env as E

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(os.path.dirname(HERE)), 'results', 'f4_rl')


def run(ctrl_name, theta, start):
    B = len(start['x'])
    if ctrl_name == 'PID':
        c = E.PID(B)
    else:
        Th = np.tile(theta, (B, 1))
        c = lambda x, tgt: E.policy(Th, E.observe(x, tgt))   # noqa: E731
    return E.rollout(c, start, T=40.0, record=True)


def summarize(met):
    tj = met['t_judge']
    return dict(pass_rate=np.mean(~np.isnan(tj)), t_judge_med=np.nanmedian(tj) if np.any(~np.isnan(tj)) else np.nan,
                t_judge_p90=np.nanpercentile(tj, 90) if np.any(~np.isnan(tj)) else np.nan,
                rms_pos=np.mean(met['rms_pos_ss']), rms_psi=np.mean(met['rms_psi_ss_deg']),
                impulse=np.mean(met['impulse_kNs']), dF=np.mean(met['dF_mean']), vmax=np.mean(met['vmax']))


def main():
    theta = np.load(os.path.join(OUT, 'tp_rl_theta.npy'))
    conds = [('nominal', dict(rand=False, ds=1.0)), ('random', dict(rand=True, ds=1.0)), ('heavy', dict(rand=True, ds=2.0))]
    rows = []; trajs = {}
    for name, c in conds:
        st = E.make_starts(np.random.default_rng(777), 200, rand_model=c['rand'], dist_scale=c['ds'])
        for ctl in ('PID', 'RL'):
            R, met, tr = run(ctl, theta, st)
            s = summarize(met); s.update(cond=name, ctrl=ctl, ret=float(R.mean())); rows.append(s)
            if name == 'random':
                trajs[ctl] = tr
    keys = ['cond', 'ctrl', 'pass_rate', 't_judge_med', 't_judge_p90', 'rms_pos', 'rms_psi', 'impulse', 'dF', 'vmax', 'ret']
    with open(os.path.join(OUT, 'tp_rl_compare.csv'), 'w', newline='') as fh:
        w = csv.writer(fh); w.writerow(keys)
        for r in rows:
            w.writerow([r[k] if isinstance(r[k], str) else '%.3f' % r[k] for k in keys])
    md = ['| 조건 | 제어 | 판정 통과율 | 판정까지 (중앙값) | 판정까지 (90%) | 정상상태 위치 RMS | 선수 RMS | 추력 충격량 | 추력 떨림 (N/주기) | 최고 속력 | 보상 |',
          '|---|---|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        md.append('| %s | %s | %.0f %% | %.1f s | %.1f s | %.2f m | %.1f° | %.1f kN·s | %.1f | %.2f m/s | %.1f |' % (
            r['cond'], r['ctrl'], 100 * r['pass_rate'], r['t_judge_med'], r['t_judge_p90'], r['rms_pos'], r['rms_psi'],
            r['impulse'], r['dF'], r['vmax'], r['ret']))
    open(os.path.join(OUT, 'tp_rl_compare.md'), 'w', encoding='utf-8').write('\n'.join(md) + '\n')
    print('\n'.join(md))
    plot(trajs)


def plot(trajs):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('[rl] matplotlib 없음 — 그림은 건너뜀'); return
    cur = list(csv.DictReader(open(os.path.join(OUT, 'tp_rl_curve.csv'))))
    it = [int(r['iter']) for r in cur]
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    ax[0].plot(it, [float(r['train_return']) for r in cur], label='train (noisy policies)', alpha=.6)
    ax[0].plot(it, [float(r['val_return']) for r in cur], label='validation (64 fixed episodes)', lw=2)
    st = E.make_starts(np.random.default_rng(12345), 64)
    Rp, _, _ = E.rollout(E.PID(64), st)
    ax[0].axhline(Rp.mean(), color='k', ls='--', label='classical PID (same episodes)')
    ax[0].set_xlabel('ES iteration'); ax[0].set_ylabel('episode return'); ax[0].legend(); ax[0].grid(alpha=.3)
    ax[0].set_title('F4 learning curve — station keeping')
    ax[1].plot(it, [float(r['val_t_judge']) for r in cur], label='RL: median time to pass judge')
    ax[1].set_xlabel('ES iteration'); ax[1].set_ylabel('s'); ax[1].grid(alpha=.3)
    ax2 = ax[1].twinx(); ax2.plot(it, [float(r['val_pass']) for r in cur], 'g:', label='pass rate'); ax2.set_ylim(0, 1.05)
    ax[1].legend(loc='upper right'); ax2.legend(loc='center right')
    fig.tight_layout(); fig.savefig(os.path.join(OUT, 'tp_rl_curve.png'), dpi=120)
    fig, ax = plt.subplots(1, 2, figsize=(10, 5))
    for a, k in zip(ax, ('PID', 'RL')):
        tr = trajs[k]
        for b in range(0, 200, 10):
            a.plot(tr[:, b, 1], tr[:, b, 0], lw=.8)
        a.plot(E.WP1_HOLD[1], E.WP1_HOLD[0], 'k+', ms=14)
        a.add_patch(plt.Circle((E.WP1_BUOY[1], E.WP1_BUOY[0]), 5, fill=False, ls='--'))
        a.set_aspect('equal'); a.set_title('%s — 20 episodes (randomized model)' % k); a.set_xlabel('East [m]'); a.set_ylabel('North [m]')
    fig.tight_layout(); fig.savefig(os.path.join(OUT, 'tp_rl_traj.png'), dpi=120)


if __name__ == '__main__':
    main()
