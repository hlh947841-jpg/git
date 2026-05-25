function T_drive = drivetrain(T_e, i_cvt, p)
%% drivetrain.m — 传动系统驱动力矩
% 传动链: 发动机 → CVT → 主减速器 → 差速器 → 半轴 → 车轮
% 论文公式30 (简化)
% 全轮驱动 (AWD)，扭矩分配比 p.tq_split 可调
%
% Input:
%   T_e        — 发动机扭矩 [N·m]
%   i_cvt      — CVT 传动比 [-]
%   p          — 参数结构体
%
% Output:
%   T_drive(4) — 四轮驱动力矩 [N·m]

% 传动轴输出扭矩
T_d = T_e * i_cvt * p.eta_CVT * p.i0;

% 全轮驱动: 前后轴按 tq_split 分配
T_front = T_d * p.tq_split;
T_rear  = T_d * (1 - p.tq_split);
T_drive = [T_front/2; T_front/2; T_rear/2; T_rear/2];  % FL, FR, RL, RR
end
