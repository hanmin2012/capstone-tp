function S = tp_report(Lin, run_name, csvfile)
% TP_REPORT  한 시행의 채점표를 찍고 results/tp_runs.csv 에 한 줄을 더함 (5 회 반복 집계표 — 제출물 11)
%   tp_report(out)              Simulink 주행 직후 (out 또는 tp_L)
%   tp_report(L, 'vrx_run3')    이름을 붙여서
%   tp_report_table()           쌓인 줄을 표로 (평균·가장 나쁜 값)
%   접촉 수는 오프라인 도형으로 센 값임. 가재보 시행은 /vrx/contacts 기록(tools/tp_rec_contacts.py)으로 고쳐 적을 것
if nargin < 2 || isempty(run_name), run_name = datestr(now, 'yyyymmdd_HHMMSS'); end
here = fileparts(fileparts(mfilename('fullpath')));
if nargin < 3, csvfile = fullfile(here, 'results', 'tp_runs.csv'); end
if isa(Lin, 'Simulink.SimulationOutput') || (isstruct(Lin) && isfield(Lin, 'tp_log'))
    L = tp_log_from_sim(Lin);
else
    L = Lin;
end
P = L.P;
S = tp_eval(L, P, tp_world(P), true);
if ~exist(fileparts(csvfile), 'dir'), mkdir(fileparts(csvfile)); end
newf = ~exist(csvfile, 'file');
fid = fopen(csvfile, 'a');
if newf
    fprintf(fid, ['run,T_total,finished,A1,A2,A3,A4,A5,A6,A,B1,B2,B3,B4,B,bay_target,bay_sel,' ...
        'crab_psi_max,crab_u_max,crab_v03_s,min_clear_obs,contacts_obs,geofence,rms_psi,rms_u,rms_v,rms_pos,t_states\n']);
end
ts = sprintf('%.1f;', S.translog(:,1));
fprintf(fid, '%s,%.1f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.2f,%.3f,%.1f,%.2f,%d,%d,%.2f,%.3f,%.3f,%.3f,%s\n', ...
    run_name, S.T_total, S.finished, S.A1, S.A2, S.A3, S.A4, S.A5, S.A6, S.A, S.B1, S.B2, S.B3, S.B4, S.B, ...
    S.bay_target, S.bay_sel, S.crab_psi_err_max, S.crab_u_max, S.crab_v_gt03_s, S.min_clear_obs, ...
    S.contacts_obs, S.geofence_cross, S.rms_psi, S.rms_u, S.rms_v, S.rms_pos, ts);
fclose(fid);
fprintf('[tp_report] %s 에 한 줄 더함\n', csvfile);
end
