function m = tp_steady_mask(t, ms, wp)
% TP_STEADY_MASK  "정상상태" 표본 — 상태가 바뀐 뒤 10 s, 웨이포인트가 바뀐 뒤 5 s 를 뺀 나머지 (D4 헤딩 RMS 용)
%   Simulink 의 RMS 블록(tp_rms_step)과 같은 규칙임
% 시작도 상태가 바뀐 것으로 봄 (tp_rms_step 은 첫 주기에 R(9)=0 → 1 로 바뀌어 0 부터 셈)
%   예전엔 -1e9 로 두어 출발 직후 크게 도는 0~10 s 가 정상상태로 들어가 헤딩 RMS 가 크게 나왔음
m = false(size(t));
if isempty(t), return, end
lt = t(1); lw = t(1);
for k = 1:numel(t)
    if k > 1 && ms(k) ~= ms(k-1), lt = t(k); end
    if k > 1 && wp(k) ~= wp(k-1), lw = t(k); end
    m(k) = (t(k) - lt > 10) && (t(k) - lw > 5);
end
end
