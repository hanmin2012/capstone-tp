function [tau, rs_next, rl_act] = tp_rl_tau(tau_pid, nav, mis, rs, P)
%#codegen
% TP_RL_TAU  F4 — 위치유지 구간(Stateflow 상태 2 HoldWP1 · 15 HoldWP2)에서 학습 정책이 요구 힘을 냄.
%   Simulink 의 RLPolicy 블록이 부름 (Control 과 Allocation 사이). 제어 루프는 Simulink 안에 그대로 있음.
%   P.rl_on = 0 (기본) 이면 고전 PID 의 tau 를 그대로 넘김 → 본 임무에 영향 없음.
%   안전장치: 목표점에서 P.rl_fallback_d [m] 넘게 벗어나거나 속력이 1.5 m/s 를 넘으면
%             그 상태가 끝날 때까지 PID 로 되돌림 (rs(2) = 1 걸쇠).
%   rs = [이전 mstate, 걸쇠]      rl_act = 1 이면 이번 주기 tau 는 학습 정책의 것
%   정책: MLP 7→16→16→3 (tanh), 가중치 core/tp_rl_weights.m (rl/tp_rl_train.py 가 만듦)
ms = round(mis(1));
rs_next = rs;
if ms ~= round(rs(1))
    rs_next(1) = ms; rs_next(2) = 0;      % 상태가 바뀌면 걸쇠를 풂
end
tau = reshape(tau_pid, 1, 3);
rl_act = 0;
if P.rl_on < 0.5 || ~(ms == 2 || ms == 15) || rs_next(2) > 0.5
    return;
end
tn = mis(4); te = mis(5); tpsi = mis(6);
en = tn - nav(1); ee = te - nav(2);
d = sqrt(en*en + ee*ee);
spd = sqrt(nav(4)^2 + nav(5)^2);
if d > P.rl_fallback_d || spd > 1.5
    rs_next(2) = 1;                        % 안전: PID 로 되돌림
    return;
end
c = cos(nav(3)); s = sin(nav(3));
exb = min(max( c*en + s*ee, -10), 10);
eyb = min(max(-s*en + c*ee, -10), 10);
ep = tp_wrap(tpsi - nav(3));
obs = [exb/5, eyb/5, sin(ep), 1 - cos(ep), nav(4), nav(5), 2*nav(6)];
[W1, b1, W2, b2, W3, b3, tau_max] = tp_rl_weights();
h = tanh(obs*W1 + b1);
h = tanh(h*W2 + b2);
a = tanh(h*W3 + b3);
tau = a .* tau_max;
rl_act = 1;
end
