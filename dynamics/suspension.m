function [Fs, z_b, vz_b] = suspension(z, vz, theta, theta_dot, phi, phi_dot, z_w, z_w_dot, p)
%% suspension.m — 悬架力计算
% 计算四角悬架安装点的位移/速度，以及悬架弹簧-阻尼力
%
% Input:
%   z, vz          — 车身垂向位移/速度 [m, m/s]
%   theta, theta_dot — 俯仰角/角速度 [rad, rad/s]
%   phi, phi_dot     — 侧倾角/角速度 [rad, rad/s]
%   z_w(4), z_w_dot(4) — 四轮垂向位移/速度 [m, m/s]
%   p              — 参数结构体
%
% Output:
%   Fs(4)          — 四角悬架力 [N]（车身→车轮方向为正）
%   z_b(4)         — 四角悬架安装点垂向位移 [m]
%   vz_b(4)        — 四角悬架安装点垂向速度 [m/s]
%
% 车轮编号: 1=FL(左前), 2=FR(右前), 3=RL(左后), 4=RR(右后)

%% 悬架安装点位移
z_b = zeros(4,1);
z_b(1) = z + p.a * theta - (p.B_ff/2) * phi;   % 左前 FL
z_b(2) = z + p.a * theta + (p.B_ff/2) * phi;   % 右前 FR
z_b(3) = z - p.b * theta - (p.B_rr/2) * phi;   % 左后 RL
z_b(4) = z - p.b * theta + (p.B_rr/2) * phi;   % 右后 RR

%% 悬架安装点速度
vz_b = zeros(4,1);
vz_b(1) = vz + p.a * theta_dot - (p.B_ff/2) * phi_dot;
vz_b(2) = vz + p.a * theta_dot + (p.B_ff/2) * phi_dot;
vz_b(3) = vz - p.b * theta_dot - (p.B_rr/2) * phi_dot;
vz_b(4) = vz - p.b * theta_dot + (p.B_rr/2) * phi_dot;

%% 静态预载 (静平衡时悬架力承担簧上质量)
F_s0 = zeros(4,1);
F_s0(1) = p.m_s * p.g * p.b / (2 * p.L);
F_s0(2) = F_s0(1);
F_s0(3) = p.m_s * p.g * p.a / (2 * p.L);
F_s0(4) = F_s0(3);

%% 弹簧-阻尼力
K_s = [p.K_sf; p.K_sf; p.K_sr; p.K_sr];
C_s = [p.C_sf; p.C_sf; p.C_sr; p.C_sr];

Fs = zeros(4,1);
for i = 1:4
    % 悬架行程 (正=拉伸, 负=压缩)
    stroke = z_b(i) - z_w(i);
    stroke_dot = vz_b(i) - z_w_dot(i);
    Fs(i) = F_s0(i) + K_s(i) * stroke + C_s(i) * stroke_dot;
end
end
