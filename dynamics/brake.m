function T_brake = brake(beta_brk, p)
%% brake.m — 制动力矩计算
% 制动链模型: 踏板力 → 主缸压力 → 制动钳推力 → 制动力矩
% 论文公式 26-29
%
% Input:
%   beta_brk   — 制动踏板开度 [0~1]
%   p          — 参数结构体
%
% Output:
%   T_brake(4) — 四轮制动力矩 [N·m]
%
% 车轮编号: 1=FL, 2=FR, 3=RL, 4=RR

if beta_brk <= 0
    T_brake = zeros(4,1);
    return;
end

% 踏板力
F_p = beta_brk * p.F_p_max;

% 主缸压力 [Pa] (公式27)
P_b = 4 * F_p * p.i_p * p.eta1 * p.k_boost / (pi * p.d1^2);

% 前/后制动钳推力 [N] (公式28-29)
F_b_f = 0.25 * pi * P_b * p.d2_f^2 * p.eta2;
F_b_r = 0.25 * pi * P_b * p.d2_r^2 * p.eta2;

% 制动力矩 [N·m]
T_b_f = 2 * p.f_brake * F_b_f * p.r_b_f;
T_b_r = 2 * p.f_brake * F_b_r * p.r_b_r;

T_brake = [T_b_f; T_b_f; T_b_r; T_b_r];  % FL, FR, RL, RR
end
