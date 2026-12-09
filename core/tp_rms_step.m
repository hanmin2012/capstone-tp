function [rms, R] = tp_rms_step(ref, nav, mstate, wp_idx, jd, R, P)
%#codegen
% TP_RMS_STEP  주행 중 누적 RMS (실시간 계측 D4~D7). 규칙은 sim/tp_eval.m 과 같음.
%   D4 헤딩 : 상태가 바뀐 뒤 10 s · 웨이포인트가 바뀐 뒤 5 s 를 뺀 "정상상태", 선수 돌림(6)·종료(17) 제외  [deg]
%   D5 surge: 주행 상태(항로·선회·회피)에서 u_ref - u                                          [m/s]
%   D6 sway : 옆걸음 도킹(7~9)에서 v_ref - v                                                  [m/s]
%   D7 위치 : 위치유지(2·15)에서 부표 5 m 안일 때 목표점과의 거리                             [m]
%   R = [s_psi n_psi s_u n_u s_v n_v s_pos n_pos ms_prev t_ms wp_prev t_wp]
ms = round(mstate);
if ms ~= round(R(9)), R(10) = 0; else, R(10) = R(10) + P.Ts; end
if round(wp_idx) ~= round(R(11)), R(12) = 0; else, R(12) = R(12) + P.Ts; end
R(9) = ms; R(11) = round(wp_idx);
if R(10) > 10 && R(12) > 5 && ms ~= 6 && ms ~= 17   % 종료 뒤 정지(17)는 뺌 (sim/tp_eval.m 과 같음)
    e = tp_wrap(ref(1) - nav(3)) * 180/pi;
    R(1) = R(1) + e*e; R(2) = R(2) + 1;
end
if ms == 1 || ms == 3 || (ms >= 10 && ms <= 14) || ms == 16
    e = ref(2) - nav(4); R(3) = R(3) + e*e; R(4) = R(4) + 1;
end
if ms >= 7 && ms <= 9
    e = ref(3) - nav(5); R(5) = R(5) + e*e; R(6) = R(6) + 1;
end
if (ms == 2 && jd(1) < P.wp_R) || (ms == 15 && jd(4) < P.wp_R)
    e2 = (ref(5) - nav(1))^2 + (ref(6) - nav(2))^2; R(7) = R(7) + e2; R(8) = R(8) + 1;
end
rms = [sqrt(R(1)/max(R(2),1)), sqrt(R(3)/max(R(4),1)), sqrt(R(5)/max(R(6),1)), sqrt(R(7)/max(R(8),1))];
end
