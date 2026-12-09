function L = tp_ref_sim(P, opts)
% TP_REF_SIM  Simulink 없이 같은 함수들로 전 구간을 돌려 보는 검증 주행 (MATLAB / Octave 둘 다 됨).
%   Simulink 오프라인판(TP_offline.slx)과 같은 순서로 부름:
%     미션(Stateflow 표 해석) → 유도 → 제어 → 추력배분 → 운동모델, 인지는 tp_percept_emul
%   L = tp_ref_sim();            기본 파라미터로 한 번
%   L = tp_ref_sim(P, struct('Tmax',900,'plot',true,'seed',1))
if nargin < 1 || isempty(P), P = tp_params(); end
if nargin < 2, opts = struct(); end
Tmax = getopt(opts,'Tmax',900);
seed = getopt(opts,'seed',0);
verbose = getopt(opts,'verbose',true);
Fdelay = getopt(opts,'Fdelay',false);   % true: Simulink 오프라인판처럼 추력을 한 주기 늦게 줌 (Unit Delay DF)
rand('seed', seed); randn('seed', seed); %#ok<RAND>

D  = tp_mission_def();
Pc = tp_chart_params(P, D);
W  = tp_world(P);
Ts = P.Ts; N = round(Tmax/Ts);

x  = [P.start(1) P.start(2) P.start(3) 0 0 0];
gs = tp_gs_init(P, x(3));
cs = [0 0 0];
bs = [0 0 0];
js = [0 0 0 0];
rs = [0 0];   % F4 학습 정책 상태 (tp_rl_tau)
vs = [0 0 0 -1 0 0]; tg = [0 0]; vin = [1-P.voice_on P.dock_target_col P.dock_target_shp 0];   % F3 음성 (VoiceIn)
F.state = 0; F.tin = 0; F.Ts = Ts; F.t = 0; F.log = zeros(0,2);
F.out = cell2struct(num2cell(D.out_init), D.outputs, 2);
stat = zeros(1,8); jd = zeros(1,6); bay = [0 2 0 0];
gate = [0 0]; plac = zeros(1,10); srch = [0 0 0]; sec = P.lidar_max*ones(1,P.nsec);
dist = [0 0 0]; Fprev = [0 0 0];

L.t = zeros(N,1); L.x = zeros(N,6); L.ref = zeros(N,6); L.F = zeros(N,3);
L.mstate = zeros(N,1); L.stat = zeros(N,8); L.jd = zeros(N,6); L.bay = zeros(N,4);
L.tau = zeros(N,3); L.clear = nan(N,1); L.rl = zeros(N,1); L.paused = zeros(N,1); L.vin = zeros(N,4);
k_end = N;
for k = 1:N
    t = (k-1)*Ts; F.t = t;
    % ---- 인지 (10 Hz)
    isnew = 0;
    if mod(k-1, 2) == 0
        [gate, plac, srch, sec] = tp_percept_emul(x, W, P);
        isnew = 1;
    end
    % ---- 음성 (가산 F3, VoiceIn 블록) — P.voice_on = 0 이면 늘 v_run = 1
    [vin, vs] = tp_voice_step(t, zeros(1,5), vs, P);
    % ---- 미션 (Stateflow) — 유도 상태는 한 주기 늦은 값 (Simulink 의 Unit Delay 와 같음)
    in = struct('seg_done',stat(1),'dist_tgt',stat(2),'spd',stat(3),'psi_err',stat(4), ...
        'orbit_deg',stat(5),'wp1_t',jd(2),'wp2_t',jd(5),'bay_ok',bay(1),'bay_e',bay(3), ...
        'xn',x(1),'yn',x(2),'psi',x(3),'v_run',vin(1));
    F = tp_fsm_step(F, in, D, Pc);
    o = F.out;
    mis = [o.mstate o.gmode o.seg o.tgt_n o.tgt_e o.psi_hold o.vmax o.orb_n o.orb_e o.orb_dir o.orb_id o.paused];
    nav = x;   % 오프라인판: 참값을 항법값으로 씀 (가재보판은 tp_nav)
    [Pl, tg, rst] = tp_bay_target(vin, o.mstate, tg, P);
    if rst, bs = [0 0 0]; end
    [bay, bs] = tp_bay_select(nav, plac, isnew, o.mstate, bs, Pl);
    [jd, js]  = tp_judge(nav, o.mstate, js, P);
    [ref, stat, gs] = tp_guidance(nav, mis, gate, srch, sec, gs, P);
    [tau, cs] = tp_control(ref, nav, cs, P);
    [tau, rs, rl_act] = tp_rl_tau(tau, nav, mis, rs, P);   % F4 (P.rl_on = 0 이면 그대로)
    Fth = tp_alloc(tau, P);
    Fapp = Fth;
    if Fdelay, Fapp = Fprev; Fprev = Fth; end
    if P.dist_on
        dist = 0.995*dist + 0.1*P.dist_F.*randn(1,3);
        dist = max(min(dist, P.dist_F), -P.dist_F);
    end
    % ---- 운동모델 RK4
    f1 = tp_dynamics(x, Fapp, dist, P);
    f2 = tp_dynamics(x + Ts/2*f1, Fapp, dist, P);
    f3 = tp_dynamics(x + Ts/2*f2, Fapp, dist, P);
    f4 = tp_dynamics(x + Ts*f3, Fapp, dist, P);
    L.t(k) = t; L.x(k,:) = x; L.ref(k,:) = ref; L.F(k,:) = Fth; L.tau(k,:) = tau; L.rl(k) = rl_act; L.paused(k) = o.paused; L.vin(k,:) = vin;
    L.mstate(k) = o.mstate; L.stat(k,:) = stat; L.jd(k,:) = jd; L.bay(k,:) = bay;
    if mod(k-1, 4) == 0
        L.clear(k) = tp_clearance(x, W, P);
    end
    x = x + Ts/6*(f1 + 2*f2 + 2*f3 + f4);
    x(3) = tp_wrap(x(3));
    if o.mstate == numel(D.names) && F.tin > 5 && ~F.paused
        k_end = k; break;
    end
end
fn = {'t','x','ref','F','mstate','stat','jd','bay','tau','clear','rl','paused','vin'};
for i = 1:numel(fn), L.(fn{i}) = L.(fn{i})(1:k_end,:); end
L.translog = F.log;
L.names = D.names; L.label_kr = D.label_kr;
L.P = P;
L.summary = tp_eval(L, P, W, verbose);
end

function v = getopt(s, f, d)
if isfield(s, f), v = s.(f); else, v = d; end
end
