"""tp_rl_env — F4 강화학습용 위치유지 환경 (NumPy 만 씀, 여러 배를 한꺼번에 돌림)

core/ 의 MATLAB 함수를 그대로 옮긴 것:
  tp_dynamics.m (3자유도 운동모델) · tp_alloc.m (추력 배분)
  tp_guidance.m gmode 2 + tp_control.m (고전 PID — 비교 기준)
숫자는 core/tp_params.m 과 같음. 그쪽을 고치면 여기도 고칠 것 (P 사전).

학습 구간 = 위치유지 (Stateflow 상태 2 HoldWP1, 15 HoldWP2).
정책 입력(관측) 7 개는 모두 선체 기준이라 WP1·WP2 어디서나 같은 정책을 씀:
  [ex_b/5, ey_b/5, sin(e_psi), 1-cos(e_psi), u, v, 2r]   (ex_b, ey_b = 목표점까지 선체 기준 거리, ±10 m 로 자름)
정책 출력 3 개 = tanh → 요구 힘 tau = [X Y N] (한계 TAU_MAX) → tp_alloc 로 감
"""
import numpy as np

TS = 0.05
P = dict(
    m11=226.0, m22=290.0, m33=460.0, Xu=99.3, Xuu=150.6, Yv=100.0, Yvv=100.0, Nr=1093.0, Nrr=0.0,
    Fmax_s=500.0, Fmax_b=250.0, lx=1.027135, lb=0.75,
    dist_F=np.array([25.0, 15.0, 20.0]),
    Kp_pos=0.40, Ki_pos=0.01, vmax_hold=0.6,
    Kp_psi=1200.0, Kd_psi=600.0, Ki_psi=40.0, Ni_max=150.0,
    Kp_u=1.2, Ki_u=0.15, Xi_max=120.0,
    Kp_v=1.5, Ki_v=0.20, Yi_max=80.0, rate_max=0.35,
    wp_R=5.0, wp_vstop=0.1, wp_hold=5.0,
)
# 판정 기하 (WP1): 정지할 자리 · 부표 중심 · 선수각  — tp_params.m 의 wp1_hold_pt · wp1 · wp1_psi
WP1_HOLD = np.array([6.5, -2.6]); WP1_BUOY = np.array([10.0, 0.0]); WP1_PSI = 0.0
TAU_MAX = np.array([500.0, 250.0, 500.0])
NOBS, NACT = 7, 3


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


# ------------------------------------------------------------------ 운동모델 · 배분 (배 B 척을 한꺼번에)
def alloc(tau):
    X, Y, N = tau[:, 0], tau[:, 1], tau[:, 2]
    FB = np.clip(Y, -P['Fmax_b'], P['Fmax_b'])
    dF = np.clip((N - FB * P['lb']) / (2 * P['lx']), -P['Fmax_s'], P['Fmax_s'])
    xm = P['Fmax_s'] - np.abs(dF)
    Xh = np.clip(X / 2, -xm, xm)
    return np.stack([Xh + dF, Xh - dF, FB], axis=1)


def dyn(x, F, dist, M):
    """M = 배마다 다른 계수 (도메인 무작위화) — 열: m11 m22 m33 Xu Xuu Yv Yvv Nr"""
    psi, u, v, r = x[:, 2], x[:, 3], x[:, 4], x[:, 5]
    m11, m22, m33, Xu, Xuu, Yv, Yvv, Nr = M.T
    X = F[:, 0] + F[:, 1] + dist[:, 0]
    Y = F[:, 2] + dist[:, 1]
    N = (F[:, 0] - F[:, 1]) * P['lx'] + F[:, 2] * P['lb'] + dist[:, 2]
    du = (X + m22 * v * r - Xu * u - Xuu * np.abs(u) * u) / m11
    dv = (Y - m11 * u * r - Yv * v - Yvv * np.abs(v) * v) / m22
    dr = (N - (m22 - m11) * u * v - Nr * r) / m33
    dn = u * np.cos(psi) - v * np.sin(psi)
    de = u * np.sin(psi) + v * np.cos(psi)
    return np.stack([dn, de, r, du, dv, dr], axis=1)


def rk4(x, F, dist, M):
    f1 = dyn(x, F, dist, M)
    f2 = dyn(x + TS / 2 * f1, F, dist, M)
    f3 = dyn(x + TS / 2 * f2, F, dist, M)
    f4 = dyn(x + TS * f3, F, dist, M)
    xn = x + TS / 6 * (f1 + 2 * f2 + 2 * f3 + f4)
    xn[:, 2] = wrap(xn[:, 2])
    return xn


def nominal_M(B):
    return np.tile([P[k] for k in ('m11', 'm22', 'm33', 'Xu', 'Xuu', 'Yv', 'Yvv', 'Nr')], (B, 1)).astype(float)


# ------------------------------------------------------------------ 관측 · 정책
def observe(x, tgt):
    """tgt = [n e psi] (B x 3)"""
    en, ee = tgt[:, 0] - x[:, 0], tgt[:, 1] - x[:, 1]
    c, s = np.cos(x[:, 2]), np.sin(x[:, 2])
    exb = np.clip(c * en + s * ee, -10, 10)
    eyb = np.clip(-s * en + c * ee, -10, 10)
    ep = wrap(tgt[:, 2] - x[:, 2])
    return np.stack([exb / 5, eyb / 5, np.sin(ep), 1 - np.cos(ep), x[:, 3], x[:, 4], 2 * x[:, 5]], axis=1)


H1 = H2 = 16
SHAPES = [(NOBS, H1), (H1,), (H1, H2), (H2,), (H2, NACT), (NACT,)]
NPARAM = int(sum(np.prod(s) for s in SHAPES))


def unpack(theta):
    out, k = [], 0
    for s in SHAPES:
        n = int(np.prod(s))
        out.append(theta[..., k:k + n].reshape(theta.shape[:-1] + s))
        k += n
    return out


def policy(theta, obs):
    """theta: (B, NPARAM) 배마다 다른 정책도 됨, obs: (B, 7) → tau (B, 3)"""
    W1, b1, W2, b2, W3, b3 = unpack(theta)
    h = np.tanh(np.einsum('bi,bij->bj', obs, W1) + b1)
    h = np.tanh(np.einsum('bi,bij->bj', h, W2) + b2)
    a = np.tanh(np.einsum('bi,bij->bj', h, W3) + b3)
    return a * TAU_MAX


# ------------------------------------------------------------------ 고전 제어 (tp_guidance gmode 2 + tp_control) — 비교 기준
class PID:
    def __init__(self, B):
        self.I = np.zeros((B, 2))     # 위치 적분 (n, e)
        self.cs = np.zeros((B, 3))    # 안쪽 고리 적분 (psi, u, v)

    def __call__(self, x, tgt):
        xn, yn, psi, u, v, r = x.T
        en, ee = tgt[:, 0] - xn, tgt[:, 1] - yn
        self.I = np.clip(self.I + np.stack([en, ee], 1) * TS, -20, 20)
        vn = P['Kp_pos'] * en + P['Ki_pos'] * self.I[:, 0]
        ve = P['Kp_pos'] * ee + P['Ki_pos'] * self.I[:, 1]
        vm = np.hypot(vn, ve)
        sc = np.where(vm > P['vmax_hold'], P['vmax_hold'] / np.maximum(vm, 1e-9), 1.0)
        vn, ve = vn * sc, ve * sc
        ub = vn * np.cos(psi) + ve * np.sin(psi)
        vb = -vn * np.sin(psi) + ve * np.cos(psi)
        e_psi = wrap(tgt[:, 2] - psi); e_u = ub - u; e_v = vb - v
        lim_p = P['Ni_max'] / P['Ki_psi']; lim_u = P['Xi_max'] / (P['Ki_u'] * P['m11']); lim_v = P['Yi_max'] / (P['Ki_v'] * P['m22'])
        Ip = np.clip(self.cs[:, 0] + e_psi * TS * (np.abs(e_psi) < 0.15), -lim_p, lim_p)
        Iu = np.clip(self.cs[:, 1] + e_u * TS * (np.abs(e_u) < 0.3), -lim_u, lim_u)
        Iv = np.clip(self.cs[:, 2] + e_v * TS * (np.abs(e_v) < 0.3), -lim_v, lim_v)
        self.cs = np.stack([Ip, Iu, Iv], 1)
        r_cmd = np.clip((P['Kp_psi'] / P['Kd_psi']) * e_psi, -P['rate_max'], P['rate_max'])
        N = P['Kd_psi'] * (r_cmd - r) + P['Ki_psi'] * Ip
        X = P['Xu'] * ub + P['Xuu'] * np.abs(ub) * ub + P['m11'] * (P['Kp_u'] * e_u + P['Ki_u'] * Iu)
        Y = P['Yv'] * vb + P['Yvv'] * np.abs(vb) * vb + P['m22'] * (P['Kp_v'] * e_v + P['Ki_v'] * Iv)
        return np.stack([X, Y, N], 1)


# ------------------------------------------------------------------ 에피소드
def make_starts(rng, B, rand_model=True, dist_scale=1.0):
    """WP1 에 들어오는 순간과 비슷한 처음 상태들 (거리 1~10 m, 속력 0~1.2 m/s, 선수 ±60°)"""
    d = rng.uniform(1.0, 10.0, B); a = rng.uniform(-np.pi, np.pi, B)
    psi = WP1_PSI + rng.uniform(-np.pi / 3, np.pi / 3, B)
    x = np.zeros((B, 6))
    x[:, 0] = WP1_HOLD[0] + d * np.cos(a); x[:, 1] = WP1_HOLD[1] + d * np.sin(a); x[:, 2] = psi
    x[:, 3] = rng.uniform(0.0, 1.2, B); x[:, 4] = rng.uniform(-0.2, 0.2, B); x[:, 5] = rng.uniform(-0.1, 0.1, B)
    M = nominal_M(B)
    if rand_model:   # 가재보와 운동모델이 다를 것에 대비 — 계수 ±30 %
        M = M * rng.uniform(0.7, 1.3, M.shape)
    delay = rng.integers(1, 4, B) if rand_model else np.ones(B, int)   # 추력 지연 1~3 주기 (ROS 왕복)
    return dict(x=x, M=M, delay=delay, dist_scale=dist_scale, seed=int(rng.integers(1 << 30)))


def rollout(ctrl, start, T=40.0, record=False):
    """ctrl(x, tgt) → tau.  돌려주는 것: 보상 합(배마다), 지표 사전, (record 면) 궤적"""
    x = start['x'].copy(); B = len(x); M = start['M']
    tgt = np.tile([WP1_HOLD[0], WP1_HOLD[1], WP1_PSI], (B, 1))
    rng = np.random.default_rng(start['seed'])
    dist = np.zeros((B, 3)); dF = P['dist_F'] * start['dist_scale']
    maxd = int(start['delay'].max()); Fq = np.zeros((maxd + 1, B, 3)); ib = np.arange(B)
    nstep = int(round(T / TS))
    R = np.zeros(B); judge_t = np.zeros(B); t_ok = np.full(B, np.nan)
    e2 = np.zeros(B); n2 = np.zeros(B); energy = np.zeros(B); psi_e2 = np.zeros(B)
    traj = np.zeros((nstep, B, 6)) if record else None
    Fprev = np.zeros((B, 3)); dFsum = np.zeros(B); vmax = np.zeros(B)
    for k in range(nstep):
        tau = ctrl(x, tgt)
        F = alloc(tau)
        Fq = np.roll(Fq, 1, axis=0); Fq[0] = F
        Fapp = Fq[start['delay'], ib]
        dist = np.clip(0.995 * dist + 0.1 * dF * rng.standard_normal((B, 3)), -dF, dF)
        x = rk4(x, Fapp, dist, M)
        dh = np.hypot(x[:, 0] - WP1_HOLD[0], x[:, 1] - WP1_HOLD[1])
        db = np.hypot(x[:, 0] - WP1_BUOY[0], x[:, 1] - WP1_BUOY[1])
        spd = np.hypot(x[:, 3], x[:, 4]); ep = np.abs(wrap(WP1_PSI - x[:, 2]))
        # 보상: 목표점 거리 · 선수 오차 · 속력 · 힘 + 판정 조건(5 m · 0.1 m/s) 안에 있으면 보너스
        ok = (db < P['wp_R']) & (spd <= P['wp_vstop'])
        # 과속(0.8 m/s 넘음: 부표 옆에서 위험)과 추력 떨림(주기마다 바뀐 양)도 벌점 — 가재보 추진기에 무리 안 가게
        dFn = np.sum(np.abs(F - Fprev), 1); Fprev = F
        R += (-0.4 * np.minimum(dh, 10) - 0.3 * ep - 0.3 * spd * (dh < 2)
              - 10.0 * np.maximum(spd - 0.8, 0.0) - 0.004 * dFn
              - 0.05 * np.sum((F / 500.0) ** 2, 1) + 1.0 * ok) * TS
        dFsum += dFn
        judge_t = np.where(ok, judge_t + TS, 0.0)
        newly = np.isnan(t_ok) & (judge_t >= P['wp_hold'])
        t_ok[newly] = (k + 1) * TS
        if (k + 1) * TS >= 20.0:   # 20 s 뒤 정상상태 RMS
            e2 += dh ** 2; n2 += 1; psi_e2 += ep ** 2
        energy += np.sum(np.abs(F), 1) * TS
        if (k + 1) * TS > 2.0:   # 들어올 때 속력(처음 상태)은 빼고, 정책이 낸 최고 속력
            vmax = np.maximum(vmax, spd)
        if record:
            traj[k] = x
    met = dict(t_judge=t_ok, rms_pos_ss=np.sqrt(e2 / np.maximum(n2, 1)),
               rms_psi_ss_deg=np.degrees(np.sqrt(psi_e2 / np.maximum(n2, 1))),
               final_dist=np.hypot(x[:, 0] - WP1_HOLD[0], x[:, 1] - WP1_HOLD[1]), impulse_kNs=energy / 1000.0,
               dF_mean=dFsum / nstep, vmax=vmax)
    return R, met, traj
