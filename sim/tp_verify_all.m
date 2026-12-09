function tp_verify_all()
% TP_VERIFY_ALL  Simulink 없이 (MATLAB 또는 Octave) 같은 제어 코드로 여러 조건을 돌려 채점표를 모음.
%   지정 베이 셋(서 파랑네모 · 가운데 초록원형 · 동 빨강삼각형) × 외란 켬/끔
%   결과: results/tp_runs.csv  (tp_report_table 로 요약)
here = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(here,'core'), fullfile(here,'sim'), fullfile(here,'tools'));
cases = {3 3 0; 2 2 0; 1 1 0; 3 3 1; 2 2 1; 1 1 1};
for i = 1:size(cases,1)
    P = tp_params();
    P.dock_target_col = cases{i,1}; P.dock_target_shp = cases{i,2}; P.dist_on = cases{i,3};
    L = tp_ref_sim(P, struct('seed', i, 'Fdelay', true));
    tp_report(L, sprintf('offline_col%d_shp%d_dist%d', cases{i,:}));
end
end
