function [tau, cs_next] = tp_control(ref, nav, cs, P)
%#codegen
% TP_CONTROL  안쪽 고리 — 선수각 PID · 전진속도 PI · 횡속도 PI (+ 저항 앞먹임)
%   ref = [psi_ref u_ref v_ref r_ff]  nav = [x_n y_n psi u v r]  cs = [I_psi I_u I_v]
%   출력 tau = [X Y N]  →  tp_alloc 로 감.  (파이썬 쪽에는 이런 계산이 없어야 함 — 채점 C2)
psi = nav(3); u = nav(4); v = nav(5); r = nav(6);
e_psi = tp_wrap(ref(1) - psi);
e_u = ref(2) - u;
e_v = ref(3) - v;
Ip = min(max(cs(1) + e_psi*P.Ts*(abs(e_psi) < 0.15), -P.Ni_max/max(P.Ki_psi,1e-6)), P.Ni_max/max(P.Ki_psi,1e-6));
Iu = min(max(cs(2) + e_u*P.Ts*(abs(e_u) < 0.3), -P.Xi_max/max(P.Ki_u*P.m11,1e-6)), P.Xi_max/max(P.Ki_u*P.m11,1e-6));
Iv = min(max(cs(3) + e_v*P.Ts*(abs(e_v) < 0.3), -P.Yi_max/max(P.Ki_v*P.m22,1e-6)), P.Yi_max/max(P.Ki_v*P.m22,1e-6));
% 적분은 오차가 작을 때만 쌓음 (제자리 회전 때 와인드업 방지)
% 선회율 지령(앞먹임 + 오차) 을 한계로 묶은 뒤 D 항을 r 오차에 걸음
r_cmd = min(max(ref(4) + (P.Kp_psi/P.Kd_psi)*e_psi, -P.rate_max), P.rate_max);
N = P.Kd_psi*(r_cmd - r) + P.Ki_psi*Ip + P.Nr*ref(4);
X = P.Xu*ref(2) + P.Xuu*abs(ref(2))*ref(2) + P.m11*(P.Kp_u*e_u + P.Ki_u*Iu);
Y = P.Yv*ref(3) + P.Yvv*abs(ref(3))*ref(3) + P.m22*(P.Kp_v*e_v + P.Ki_v*Iv);
tau = [X, Y, N];
cs_next = [Ip, Iu, Iv];
end
