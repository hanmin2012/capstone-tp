function tp_ros_set_type(blk, mtype)
% TP_ROS_SET_TYPE  ROS 2 블록(Subscribe·Publish·Blank Message)의 메시지 형식을 넣고, 들어갔는지 다시 읽어 확인함.
%   매개변수 이름이 버전마다 달라도 되게, 이름에 "type" 이 들어가고 값이 'pkg/Msg' 꼴인 것을 찾음.
%   넣은 뒤 읽은 값이 다르면 그 블록의 매개변수와 값을 모두 찍고 멈춤.
dp = fieldnames(get_param(blk, 'DialogParameters'));
cand = {};
pref = {'messageType','MessageType','msgType'};
for i = 1:numel(pref)
    k = find(strcmpi(dp, pref{i}), 1);
    if ~isempty(k), cand{end+1} = dp{k}; end %#ok<AGROW>
end
for i = 1:numel(dp)
    n = dp{i};
    if any(strcmp(cand, n)) || isempty(regexpi(n, 'type', 'once')) || ~isempty(regexpi(n, 'entity|source|data', 'once'))
        continue;
    end
    try
        v = get_param(blk, n);
        if ischar(v) && contains(v, '/'), cand{end+1} = n; end %#ok<AGROW>
    catch
    end
end
% Blank Message 블록은 실제 버스를 entityType 으로 정함 (messageType 만 바꾸면 기본값
% geometry_msgs/Point 가 남아 Bus Assignment 에서 'data' 를 못 찾음) → 있으면 함께 넣음
k = find(strcmpi(dp, 'entityType'), 1);
if ~isempty(k), cand = [dp(k) cand]; end
ok = false;
for i = 1:numel(cand)
    try
        set_param(blk, cand{i}, mtype);
        if strcmp(get_param(blk, cand{i}), mtype)
            ok = true;
        end
    catch
    end
end
if ok, return; end
fprintf(2, '[ros] %s 의 메시지 형식을 %s 로 못 넣음. 이 블록의 매개변수와 값:\n', blk, mtype);
for i = 1:numel(dp)
    try, v = get_param(blk, dp{i}); catch, v = '?'; end
    if ischar(v), fprintf(2, '   %-24s = %s\n', dp{i}, v); end
end
error('tp_ros_set_type:fail', '%s: 메시지 형식 설정 실패 — 위 목록을 보내 주세요', blk);
end
