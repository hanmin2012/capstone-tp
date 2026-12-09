function [Pl, tg_next, reset] = tp_bay_target(vin, mstate, tg, P)
%#codegen
% TP_BAY_TARGET  F3 — 음성으로 바꾼 지정 표식을 BaySelect 에 넘김. 표식 판정(상태 4) 전까지만 받음
%   (베이로 들어가기 시작한 뒤에는 바꾸지 않음 — 안전). 바뀌면 표를 처음부터 다시 셈 (reset = 1)
Pl = P; tg_next = tg; reset = 0;
if tg(1) < 0.5
    tg_next = [P.dock_target_col, P.dock_target_shp];
end
if round(mstate) <= 4 && (abs(vin(2) - tg_next(1)) > 0.5 || abs(vin(3) - tg_next(2)) > 0.5)
    tg_next = [vin(2), vin(3)]; reset = 1;
end
Pl.dock_target_col = tg_next(1);
Pl.dock_target_shp = tg_next(2);
end
