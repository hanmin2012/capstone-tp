function [F, sat] = tp_alloc(tau, P)
%#codegen
% TP_ALLOC  요구 힘 tau = [X Y N] → 추진기 셋 F = [F_L F_R F_B] [N]
%   X = F_L + F_R,  Y = F_B,  N = (F_L - F_R)*lx + F_B*lb     (실습 1-1 의 식과 같음)
%   포화 처리 순서: 선수(횡) → 요 모멘트 → 전후 (선수각을 지키는 것을 먼저 함)
X = tau(1); Y = tau(2); N = tau(3);
FB = min(max(Y, -P.Fmax_b), P.Fmax_b);
dF = (N - FB*P.lb) / (2*P.lx);              % F_L - F_R = 2 dF
dF = min(max(dF, -P.Fmax_s), P.Fmax_s);
Xh_max = P.Fmax_s - abs(dF);                % 남은 여유 안에서 전후력
Xh = min(max(X/2, -Xh_max), Xh_max);
FL = Xh + dF;  FR = Xh - dF;
F = [FL, FR, FB];
sat = double(abs(Y) > P.Fmax_b + 1e-9 || abs(X/2) > Xh_max + 1e-9);
end
