function [alpha, kappa, vx_w] = tire_kinematics(vx, vy, psi_dot, w_w, delta, p)
%% tire_kinematics.m — 轮胎运动学计算
% 计算各轮的侧偏角 α、纵向滑移率 κ、轮心纵向速度 vx_w
%
% Input:
%   vx, vy     — 车身纵向/横向速度 [m/s]
%   psi_dot    — 横摆角速度 [rad/s]
%   w_w(4)     — 四轮角速度 [rad/s]
%   delta      — 前轮转角 [rad]（已从方向盘角折算）
%   p          — 参数结构体
%
% Output:
%   alpha(4)   — 四轮侧偏角 [rad]
%   kappa(4)   — 四轮纵向滑移率 [-]
%   vx_w(4)    — 四轮轮心纵向速度 [m/s]
%
% 车轮编号: 1=FL(左前), 2=FR(右前), 3=RL(左后), 4=RR(右后)

%% 各轮轮心在车辆坐标系下的速度分量
% X方向 (纵向): 左轮 = vx - B/2*psi_dot, 右轮 = vx + B/2*psi_dot
vx_hub = zeros(4,1);
vx_hub(1) = vx - p.B_f/2 * psi_dot;   % FL
vx_hub(2) = vx + p.B_f/2 * psi_dot;   % FR
vx_hub(3) = vx - p.B_r/2 * psi_dot;   % RL
vx_hub(4) = vx + p.B_r/2 * psi_dot;   % RR

% Y方向 (横向)
vy_hub = zeros(4,1);
vy_hub(1) = vy + p.a * psi_dot;       % FL
vy_hub(2) = vy + p.a * psi_dot;       % FR
vy_hub(3) = vy - p.b * psi_dot;       % RL
vy_hub(4) = vy - p.b * psi_dot;       % RR

%% 轮心纵向速度 (车轮坐标系)
vx_w = zeros(4,1);
vx_w(1) = vx_hub(1) * cos(delta) + vy_hub(1) * sin(delta);   % FL
vx_w(2) = vx_hub(2) * cos(delta) + vy_hub(2) * sin(delta);   % FR
vx_w(3) = vx_hub(3);                                          % RL
vx_w(4) = vx_hub(4);                                          % RR

%% 侧偏角 (alpha = delta - atan(vy_hub/vx_hub))
% 使用 atan2 避免 vx_hub 过小时的除零奇异，且全程光滑无间断
alpha = zeros(4,1);
alpha(1) = delta - atan2(vy_hub(1), vx_hub(1));
alpha(2) = delta - atan2(vy_hub(2), vx_hub(2));
alpha(3) =        - atan2(vy_hub(3), vx_hub(3));
alpha(4) =        - atan2(vy_hub(4), vx_hub(4));

%% 纵向滑移率 (光滑正则化，无硬阈值)
kappa = zeros(4,1);
for i = 1:4
    denom = sqrt((w_w(i) * p.r_w)^2 + p.eps_v^2);
    kappa(i) = (w_w(i) * p.r_w - vx_w(i)) / denom;
end
end
