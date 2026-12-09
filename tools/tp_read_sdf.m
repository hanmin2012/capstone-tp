function M = tp_read_sdf(sdf_file)
% TP_READ_SDF  haeyangnuri.sdf 의 모델 이름과 자리(ENU)를 읽어 NED 표로 찍음.
%   tp_params.m 에서 [추측] 으로 둔 차단벽·돔·표지판 자리를 실제 값으로 고칠 때 씀.
%   M = tp_read_sdf('~/Capstone-Design/1_2026-2학기_강의자료/60-텀프로젝트/TP_haeyang/haeyangnuri.sdf')
%   (윈도우 MATLAB 에서는 \\wsl.localhost\Ubuntu-22.04\home\<사용자>\... 로 줌)
txt = fileread(sdf_file);
[tok, ~] = regexp(txt, '<model\s+name="([^"]+)"[^>]*>(.*?)</model>', 'tokens', 'match');
M = struct('name', {}, 'east', {}, 'north', {}, 'z', {}, 'yaw', {});
for i = 1:numel(tok)
    nm = tok{i}{1}; body = tok{i}{2};
    p = regexp(body, '<pose[^>]*>([^<]+)</pose>', 'tokens', 'once');
    if isempty(p), continue; end
    v = sscanf(p{1}, '%f');
    if numel(v) < 3, continue; end
    if numel(v) < 6, v(6) = 0; end
    M(end+1) = struct('name', nm, 'east', v(1), 'north', v(2), 'z', v(3), 'yaw', v(6)); %#ok<AGROW>
end
fprintf('%-40s %9s %9s %7s %8s   (NED: 북 = north, 동 = east)\n', 'model', 'north', 'east', 'z', 'yaw[deg]');
for i = 1:numel(M)
    fprintf('%-40s %9.2f %9.2f %7.2f %8.1f\n', M(i).name, M(i).north, M(i).east, M(i).z, M(i).yaw*180/pi);
end
fprintf('\n바꿀 곳: tp_params.m 의 P.wall_e / P.wall_n0 / P.wall_n1 / P.dome / P.placard_n, 그리고 장애물 경로 P.path(:,:,5)\n');
fprintf('차단벽은 모델 자리가 가운데이고 길이 22 m 이므로 북 시작·끝 = 북 ∓ 11 (yaw 가 0 이 아니면 방향을 볼 것)\n');
end
