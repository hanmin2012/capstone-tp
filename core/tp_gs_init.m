function gs = tp_gs_init(P, psi0)
%#codegen
% TP_GS_INIT  유도 상태 벡터의 처음 값 (Simulink 에서는 Unit Delay 의 InitialCondition)
gs = zeros(1, 17 + P.nsec);
gs(1) = 1; gs(2) = -1; gs(5) = -1; gs(14) = -1; gs(15) = psi0;
gs(16:15+P.nsec) = P.lidar_max;
gs(16+P.nsec) = psi0;
end
