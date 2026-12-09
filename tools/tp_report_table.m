function T = tp_report_table(csvfile)
% TP_REPORT_TABLE  results/tp_runs.csv 를 읽어 반복 시행 집계(평균·가장 나쁜 값)를 찍음
here = fileparts(fileparts(mfilename('fullpath')));
if nargin < 1, csvfile = fullfile(here, 'results', 'tp_runs.csv'); end
T = readtable(csvfile, 'Delimiter', ',');
disp(T(:, {'run','T_total','finished','A','B','A1','A4','A5','A6','crab_psi_max','crab_u_max','min_clear_obs','rms_psi','rms_u','rms_v','rms_pos'}));
v = {'T_total','A','B','rms_psi','rms_u','rms_v','rms_pos','min_clear_obs'};
fprintf('\n%-14s %10s %10s\n', '항목', '평균', '가장 나쁜');
for i = 1:numel(v)
    x = T.(v{i});
    if any(strcmp(v{i}, {'A','B','min_clear_obs'})), w = min(x); else, w = max(x); end
    fprintf('%-14s %10.3f %10.3f\n', v{i}, mean(x), w);
end
fprintf('완주 %d / %d 회\n', sum(T.finished), height(T));
end
