function L = tp_log_from_sim(out)
% TP_LOG_FROM_SIM  Simulink 기록(out.tp_log, LogPack 차례)을 tp_eval 이 읽는 꼴로 바꿈
if isstruct(out) || isa(out, 'Simulink.SimulationOutput')
    ts = out.tp_log;
else
    ts = out;
end
t = ts.Time(:);
d = squeeze(ts.Data);
if size(d,1) ~= numel(t), d = d.'; end
% 열 차례 (LogPack): nav 6 · ref 6 · F 3 · mis 1 · stat 8 · jd 6 · bay 4 · rms 4
% (익명 함수는 c 를 만들 때 값으로 붙잡으므로 쓰지 않음 — 모든 열이 1 번부터 읽히던 버그)
L.t = t;
L.x = d(:, 1:6);
L.ref = d(:, 7:12);
L.F = d(:, 13:15);
L.mstate = round(d(:, 16));
L.stat = d(:, 17:24);
L.jd = d(:, 25:30);
L.bay = d(:, 31:34);
L.bay(:,2) = round(L.bay(:,2));
L.rms_live = d(:, 35:38);
D = tp_mission_def();
L.names = D.names; L.label_kr = D.label_kr;
k = [1; find(diff(L.mstate) ~= 0) + 1];
L.translog = [t(k) L.mstate(k)];
P = evalin('base', 'P');
W = tp_world(P);
L.clear = nan(size(t));
for i = 1:4:numel(t)
    L.clear(i) = tp_clearance(L.x(i,:), W, P);
end
L.P = P;
end
