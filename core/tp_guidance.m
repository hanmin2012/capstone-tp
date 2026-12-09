function [ref, stat, gs_next] = tp_guidance(nav, mis, gate, srch, sec, gs, P)
%#codegen
% TP_GUIDANCE  유도 — Stateflow 가 고른 모드에 따라 목표 선수각·속도를 냄 (Simulink 안)
%   nav  = [x_n y_n psi u v r]
%   mis  = Stateflow 출력 [mstate gmode seg tgt_n tgt_e psi_hold vmax orb_n orb_e orb_dir orb_id]
%   gate = [valid brg]        (인지: 게이트 중심 방위 [rad], 우현 +)
%   srch = [valid col brg]    (인지: 가장 큰 부표의 색 코드와 방위)
%   sec  = 1x72 섹터 최근접거리 [m] (인지: 라이다, 선수 기준 -180°~+180°, 5° 칸)
%   gs   = 유도 상태 (Unit Delay 로 되먹임) — 길이 17 + nsec (tp_gs_init)
%
%   gmode 1 : 경로 LOS (seg 번 웨이포인트 열). seg_vfh 이면 VFH 회피를 얹음
%   gmode 2 : 자세 유지 (tgt 점 + psi_hold, 속력 한계 vmax). 위치유지·도킹 접근·회전·옆걸음이 모두 이것
%   gmode 3 : 부표 선회 (벡터장 로이터링), 누적 선회각을 셈
%
%   ref  = [psi_ref u_ref v_ref r_ff n_ref e_ref]
%   stat = [seg_done dist_tgt spd psi_err orbit_deg wp_idx orb_dir vfh_dev]

NS = P.nsec;
xn = nav(1); yn = nav(2); psi = nav(3); u = nav(4); v = nav(5);
gmode = round(mis(2)); seg = min(max(round(mis(3)),1),P.NSEG);
spd = sqrt(u*u + v*v);

gs_next = gs;
wp_idx = gs(1);
psi_ref = psi; u_ref = 0; v_ref = 0; r_ff = 0; n_ref = xn; e_ref = yn;
seg_done = 0; dist_tgt = 0; orbit_deg = gs(7)*180/pi; vfh_dev = 0;
orb_dir = gs(9);

mem = gs(16:15+NS);
% ---- VFH 기억: 배가 돈 만큼 섹터를 밀고, 새 스캔과 합침 (라이다 2 m 사각 대비 — 문서 7-7)
dth = 2*pi/NS;
sh = round(tp_wrap(psi - gs(15)) / dth);
memr = mem;
for i = 1:NS
    j = mod(i - 1 + sh, NS) + 1;
    memr(i) = mem(j);
end
fade = P.vfh_look / P.vfh_mem * P.Ts;
mem = min(sec, memr + fade);
mem = min(mem, P.lidar_max);
gs_next(16:15+NS) = mem;
gs_next(15) = psi;

% 가산 F3 음성 "정지" 동안은 gs(14) 에 100 + (멈추기 전 gmode) 를 적어 둠.
% "시작" 으로 풀리면 멈추기 전 모드로 본 셈 치고 이어감 → 웨이포인트를 처음부터 다시 잡지 않음
% (예전에는 풀릴 때 경로를 1번 점부터 다시 잡아 배가 되돌아 돌았음). 음성을 안 쓰면 mis(12)=0 이라 예전과 똑같음.
g14 = round(gs(14));
vpause = numel(mis) >= 12 && mis(12) > 0.5;
vresume = 0;
if g14 >= 50
    g14 = g14 - 100;                     % 멈추기 전 gmode
    if ~vpause
        vresume = 1;
    end
end
gprev = g14;
if vpause
    gprev = 2;                           % 정지 중에는 위치유지끼리 이어짐
end
if gmode ~= gprev || vresume > 0.5 || (vpause && round(gs(14)) < 50)
    gs_next(12) = 0; gs_next(13) = 0;   % 위치 적분 초기화
end

if gmode == 1
    % ------------------------------------------------ 경로 LOS
    n = P.path_n(seg);
    if seg ~= round(gs(2)) || gprev ~= 1
        wp_idx = 1; gs_next(3) = xn; gs_next(4) = yn;
    end
    p0 = [gs_next(3), gs_next(4)];
    k = min(max(round(wp_idx),1), n);
    w = [P.path(k,1,seg), P.path(k,2,seg)];
    for it = 1:2   % 한 주기에 최대 두 칸 넘김
        if k > 1
            p0 = [P.path(k-1,1,seg), P.path(k-1,2,seg)];
        end
        t = w - p0; L = max(norm(t), 1e-3); th = t / L;
        s = (xn - p0(1))*th(1) + (yn - p0(2))*th(2);
        dw = norm([xn yn] - w);
        if (L - s < P.wp_acc) || (dw < P.wp_acc)
            if k < n
                k = k + 1; w = [P.path(k,1,seg), P.path(k,2,seg)];
            else
                seg_done = 1;
            end
        end
    end
    if k > 1
        p0 = [P.path(k-1,1,seg), P.path(k-1,2,seg)];
    end
    t = w - p0; L = max(norm(t), 1e-3); th = t / L;
    al = atan2(th(2), th(1));
    ect = -sin(al)*(xn - p0(1)) + cos(al)*(yn - p0(2));
    chi = tp_wrap(al - atan(ect / P.los_D));
    dw = norm([xn yn] - w);
    U = P.seg_U(seg);
    if k < n
        w2 = [P.path(k+1,1,seg), P.path(k+1,2,seg)];
        al2 = atan2(w2(2)-w(2), w2(1)-w(1));
        tht = abs(tp_wrap(al2 - al));
        if dw < 6
            U = U * (1 - P.turn_slow * min(1, tht/(pi/2)));
        end
    else
        U = U * min(1, max(0.3, dw/6));
    end
    % 카메라 게이트 방위를 섞음 (구간 1) — 인지 결과를 따라가는 유도
    if seg == 1 && gate(1) > 0.5 && abs(gate(2)) < 35*pi/180
        chi_cam = tp_wrap(psi + gate(2));
        chi = tp_wrap(chi + P.gate_cam_w * tp_wrap(chi_cam - chi));
    end
    % VFH 회피 (구간 6)
    if P.seg_vfh(seg) > 0.5
        rel = tp_wrap(chi - psi);
        blocked = zeros(1,NS);
        for i = 1:NS
            d = mem(i);
            if d < P.vfh_look && d > 0.05
                hw = asin(min(1, P.vfh_keep / max(d, P.vfh_keep)));
                ci = -pi + (i - 0.5)*dth;
                for j = 1:NS
                    cj = -pi + (j - 0.5)*dth;
                    if abs(tp_wrap(cj - ci)) <= hw
                        blocked(j) = 1;
                    end
                end
            end
        end
        i0 = min(max(floor((rel + pi)/dth) + 1, 1), NS);
        best = rel; found = 0;
        if blocked(i0) < 0.5
            found = 1;
        else
            bd = 1e9;
            for j = 1:NS
                cj = -pi + (j - 0.5)*dth;
                dv = abs(tp_wrap(cj - rel));
                if blocked(j) < 0.5 && dv <= P.vfh_maxdev && dv < bd
                    bd = dv; best = cj; found = 1;
                end
            end
        end
        vfh_dev = tp_wrap(best - rel);
        chi = tp_wrap(psi + best);
        % 앞쪽 ±30° 최근접으로 감속
        dfront = P.lidar_max;
        for i = 1:NS
            ci = -pi + (i - 0.5)*dth;
            if abs(ci) < 30*pi/180
                dfront = min(dfront, mem(i));
            end
        end
        U = U * min(1, max(0.35, (dfront - 2.0)/4.0));
        if found < 0.5
            U = 0.2;
        end
    end
    epsi = tp_wrap(chi - psi);
    if abs(epsi) > pi/3
        U = 0.1;
    else
        U = U * max(0.3, cos(epsi));
    end
    psi_ref = chi; u_ref = U; v_ref = 0;
    n_ref = w(1); e_ref = w(2);
    dist_tgt = dw;
    wp_idx = k;

elseif gmode == 2
    % ------------------------------------------------ 자세 유지 / 옆걸음
    tn = mis(4); te = mis(5); vmax = mis(7);
    en = tn - xn; ee = te - yn;
    In = gs(12) + en*P.Ts; Ie = gs(13) + ee*P.Ts;
    In = min(max(In, -20), 20); Ie = min(max(Ie, -20), 20);
    gs_next(12) = In; gs_next(13) = Ie;
    vn = P.Kp_pos*en + P.Ki_pos*In;
    ve = P.Kp_pos*ee + P.Ki_pos*Ie;
    vm = sqrt(vn*vn + ve*ve);
    if vm > vmax
        vn = vn*vmax/vm; ve = ve*vmax/vm;
    end
    ub =  vn*cos(psi) + ve*sin(psi);
    vb = -vn*sin(psi) + ve*cos(psi);
    if vmax < 0.5
        ub = min(max(ub, -0.12), 0.12);     % 옆걸음 중 전진속도 억제 (채점: |u| <= 0.25 m/s)
    end
    psi_ref = mis(6); u_ref = ub; v_ref = vb;
    n_ref = tn; e_ref = te;
    dist_tgt = sqrt(en*en + ee*ee);

elseif gmode == 3
    % ------------------------------------------------ 부표 선회 (로이터링)
    cn = mis(8); ce = mis(9); R = P.orbit_R;
    oid = round(mis(11));
    dn = xn - cn; de = yn - ce;
    d = sqrt(dn*dn + de*de);
    be = atan2(de, dn);
    if oid ~= round(gs(5))
        gs_next(5) = oid; gs_next(6) = be; gs_next(7) = 0; gs_next(8) = 0;
        gs_next(9) = mis(10); gs_next(10) = 0; gs_next(11) = 0;
    end
    odir = gs_next(9);
    if odir == 0
        odir = mis(10);
    end
    phase = gs_next(8);
    if phase < 0.5
        % 다가가는 동안 카메라 색으로 표를 모음 (정면 ±20°)
        if srch(1) > 0.5 && abs(srch(3)) < 20*pi/180 && d < R + 16
            if abs(srch(2) - 5) < 0.5
                gs_next(11) = gs_next(11) + 1;      % 노랑 → 좌현선회
            else
                gs_next(10) = gs_next(10) + 1;      % 빨강·초록 → 우현선회
            end
        end
        if d < R + 4
            if gs_next(11) > gs_next(10)
                odir = -1;
            elseif gs_next(10) > gs_next(11)
                odir = 1;
            else
                odir = mis(10);
            end
            gs_next(9) = odir; gs_next(8) = 1; gs_next(6) = be;
        end
    else
        if abs(d - R) < P.orbit_count_band
            gs_next(7) = gs_next(7) + odir * tp_wrap(be - gs_next(6));
        end
        gs_next(6) = be;
    end
    chi = tp_wrap(be + odir*(pi/2 + atan(P.orbit_k*(d - R))));
    U = P.orbit_U;
    epsi = tp_wrap(chi - psi);
    if abs(epsi) > pi/3
        U = 0.15;
    end
    psi_ref = chi; u_ref = U; v_ref = 0;
    n_ref = cn + R*cos(be); e_ref = ce + R*sin(be);
    dist_tgt = abs(d - R);
    orbit_deg = gs_next(7) * 180/pi;
    orb_dir = odir;
end

% 목표 선수각의 변화율을 앞먹임으로 줌 (경로 꺾임·선회 중 지연을 줄임)
if gmode == 1 || gmode == 3
    rr = tp_wrap(psi_ref - gs(16+NS)) / P.Ts;
    if gprev ~= gmode || vresume > 0.5, rr = 0; end
    rr = min(max(rr, -0.3), 0.3);
    r_ff = 0.85*gs(17+NS) + 0.15*rr;
end
gs_next(16+NS) = psi_ref;
gs_next(17+NS) = r_ff;

gs_next(1) = wp_idx;
gs_next(2) = seg;
gs_next(14) = gmode;
if vpause
    gs_next(14) = 100 + g14;             % 멈추기 전 gmode 를 기억 (정지가 이어지면 그대로)
end
psi_err = abs(tp_wrap(psi_ref - psi));
ref = [psi_ref, u_ref, v_ref, r_ff, n_ref, e_ref];
stat = [seg_done, dist_tgt, spd, psi_err, orbit_deg, wp_idx, orb_dir, vfh_dev];
end
