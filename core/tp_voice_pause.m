function [mo, ps] = tp_voice_pause(mis, nav, v_run, ps, P)
%#codegen
% TP_VOICE_PAUSE  가산 F3 — 음성 "중단" 이면 지금 자리·선수각에 정지 유지 (VoicePause 블록, 평평한 차트용)
%   차트 출력 mis 를 그대로 넘기다가, v_run < 0.5 가 되는 순간의 [x_n y_n psi] 를 잡아 두고
%   gmode = 2(위치유지) · 목표 = 그 자리 · vmax = P.vmax_hold · paused = 1 로 바꿔 냄.
%   그동안 차트 전이는 모두 [v_run > 0.5 && ...] 로 막혀 있어 상태가 그대로 → "시작" 이면 하던 상태를 그대로 이어감.
%   음성을 안 쓰면(P.voice_on = 0) 이 블록은 모델에 없음.
%   ps = [잡았나 x_n y_n psi]
mo = reshape(mis, 1, []);
if v_run > 0.5
    ps(1) = 0;
    return;
end
if ps(1) < 0.5
    ps = [1, nav(1), nav(2), nav(3)];
end
mo(2) = 2;            % gmode  위치유지
mo(4) = ps(2);        % tgt_n
mo(5) = ps(3);        % tgt_e
mo(6) = ps(4);        % psi_hold
mo(7) = P.vmax_hold;  % vmax
if numel(mo) >= 12, mo(12) = 1; end   % paused → GCS "음성 중단"
end
