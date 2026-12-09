function Pc = tp_chart_params(P, D)
% TP_CHART_PARAMS  tp_mission_def 의 Parameter 표를 P 에서 계산해 구조체로 냄
if nargin < 2, D = tp_mission_def(); end
Pc = struct();
for i = 1:size(D.params,1)
    Pc.(D.params{i,1}) = eval(D.params{i,2});
end
end
