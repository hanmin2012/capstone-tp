function [gate, plac, srch, sec] = tp_percept_emul_sl(x)
% TP_PERCEPT_EMUL_SL  오프라인 Simulink 판의 PerceptionEmul 블록이 extrinsic 으로 부르는 껍데기.
%   10 Hz 로만 새로 계산함 (실제 카메라 9 Hz · 라이다 10 Hz 와 비슷하게)
persistent P W k g0 p0 s0 c0
if isempty(P)
    P = evalin('base','P'); W = tp_world(P); k = 0;
end
x = reshape(double(x), 1, []);
if mod(k, 2) == 0 || isempty(g0)
    [g0, p0, s0, c0] = tp_percept_emul(x, W, P);
end
k = k + 1;
gate = g0; plac = p0; srch = s0; sec = c0;
end
