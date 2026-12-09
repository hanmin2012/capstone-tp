function [bay, bs_next] = tp_bay_select(nav, plac, isnew, mstate, bs, P)
%#codegen
% TP_BAY_SELECT  지정 표식(색+모양)의 베이를 고름 — 판단 입력 (결정은 Stateflow 가 bay_ok 로 함)
%   plac = [n  c1 s1 b1  c2 s2 b2  c3 s3 b3]   (인지: 색 코드, 모양 코드, 방위[rad, 우현 +])
%   색과 모양을 둘 다 봄 — "빨강이면 왼쪽" 같은 규칙은 쓰지 않음 (문서 2장 경고)
%   방위 → 표지판 줄(북 placard_n)과 만나는 동쪽 좌표 → 가까운 베이에 표를 줌
%   bs = [v1 v2 v3]  표 수.   bay = [bay_ok bay_idx bay_e conf]
%   mstate 4 (DockLook) 에서, 선수가 북(±11°)일 때만 표를 모음
xn = nav(1); yn = nav(2); psi = nav(3);
bs_next = bs;
if round(mstate) == 4 && isnew > 0.5 && abs(tp_wrap(psi)) < 0.2   % 북을 본 채로만 셈
    nn = min(round(plac(1)), 3);
    for i = 1:nn
        c = plac(2 + 3*(i-1)); s = plac(3 + 3*(i-1)); b = plac(4 + 3*(i-1));
        a = psi + b;
        ca = cos(a);
        if abs(ca) > 0.2
            t = (P.placard_n - xn) / ca;
            e = yn + t*sin(a);
            dmin = 1e9; j = 1;
            for q = 1:3
                if abs(e - P.bay_e(q)) < dmin
                    dmin = abs(e - P.bay_e(q)); j = q;
                end
            end
            if dmin < P.bay_w/2
                w = 0;
                if abs(c - P.dock_target_col) < 0.5 && abs(s - P.dock_target_shp) < 0.5
                    w = 1.0;           % 색·모양 모두 맞음
                elseif abs(c - P.dock_target_col) < 0.5
                    w = 0.25;          % 색만 맞음 — 약한 표 (멀리서 모양이 흔들림: 문서 7-2)
                end
                bs_next(j) = bs_next(j) + w;
            end
        end
    end
end
[vm, j] = max(bs_next);
if vm <= 0
    j = 2;   % 아무 표도 없으면 가운데 [추측 — 시간 초과 때만 쓰임]
end
ok = double(vm >= 8);
bay = [ok, j, P.bay_e(j), vm];
end
