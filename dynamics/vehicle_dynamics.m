function dx = vehicle_dynamics(t, x, p, u)
%% vehicle_dynamics.m — 14-DOF 车辆动力学主 ODE 函数
% 调用所有子模块，组装29个状态导数 (21原始 + 8轮胎松弛)
% 运动方程参考论文公式15-18 (纵向/横向/横摆/侧倾/俯仰)
%
% State vector x (29 states):
%   x(1)=vx, x(2)=vy, x(3)=z, x(4)=vz
%   x(5)=phi, x(6)=phi_dot, x(7)=theta, x(8)=theta_dot, x(9)=psi_dot
%   x(10:13)=z_w(1:4), x(14:17)=z_w_dot(1:4), x(18:21)=w_w(1:4)
%   x(22:25)=Fx_tire(1:4), x(26:29)=Fy_tire(1:4)  [轮胎松弛力]
%
% Input vector u (6 elements):
%   u(1)=delta_SW (方向盘转角), u(2)=beta_brk (制动踏板)
%   u(3)=i_cvt (CVT比), u(4)=T_e (发动机扭矩)
%   u(5)=i_h (横向坡度比), u(6)=i_c (纵向坡度比)
%
% 车轮编号: 1=FL(左前), 2=FR(右前), 3=RL(左后), 4=RR(右后)

%% 提取状态
vx = x(1);  vy = x(2);  z = x(3);  vz = x(4);
phi = x(5);  phi_dot = x(6);
theta = x(7);  theta_dot = x(8);
psi_dot = x(9);
z_w = x(10:13);  z_w_dot = x(14:17);  w_w = x(18:21);
Fx_relax = x(22:25);  Fy_relax = x(26:29);

%% 提取输入
delta_SW = u(1);
beta_brk = u(2);
i_cvt   = u(3);
T_e     = u(4);
i_h     = u(5);
i_c     = u(6);

%% 车速控制器 (P控制, 模拟驾驶员维持目标车速)
T_e = T_e + p.Kp_speed * (p.vx0 - vx);
T_e = max(0, T_e);

%% 输入平滑过渡 (九阶多项式, C⁴连续, snap也连续, T_ramp=2s)
tau = min(t / 2.0, 1);
ramp = tau^5 * (126 - 420*tau + 540*tau^2 - 315*tau^3 + 70*tau^4);
delta = (delta_SW / p.i_st) * ramp;
i_h_eff = i_h * ramp;
i_c_eff = i_c * ramp;

%% 坡度角 + 准静态垂向载荷
[cos_g, sin_g_lat, sin_g_lon, Fz_mf] = slope_load(i_h_eff, i_c_eff, p);

%% 1. 悬架力
[Fs, ~, ~] = suspension(z, vz, theta, theta_dot, phi, phi_dot, z_w, z_w_dot, p);

%% 2. 轮胎垂向力
Fz_tire = tire_vertical(z_w, z_w_dot, p);

%% 3. 轮胎运动学 (侧偏角 + 滑移率)
[alpha, kappa, ~] = tire_kinematics(vx, vy, psi_dot, w_w, delta, p);

%% 4. 轮胎力 (Magic Formula + 摩擦椭圆联合工况修正)
[Fx0, Fy0] = tire_forces(alpha, kappa, Fz_tire, p);

% 轮胎松弛长度动力学: 一阶滞后滤波
% dFx/dt = (Fx0 - Fx) * vx_eff / sigma
vx_eff = max(abs(vx), 0.5);  % 防止零速时时间常数无穷大
inv_tau = vx_eff / p.sigma;
Fx = Fx_relax;
Fy = Fy_relax;

%% 5. 滚动阻力矩
T_roll = Fz_tire * p.f_roll * p.r_w;

%% 6. 制动力矩
T_brake = brake(beta_brk, p);

%% 7. 驱动力矩
T_drive = drivetrain(T_e, i_cvt, p);

% 单轮扭矩限制: sigmoid平滑, 紧密逼近min(·)
T_max_per_wheel = p.mu_x * Fz_tire * p.r_w;
for i_tq = 1:4
    r = T_drive(i_tq) / max(T_max_per_wheel(i_tq), 1e-6);
    ex = min(max(-(r - 1) * 60, -40), 40);  % 防止 exp 溢出
    w_tq = 1 / (1 + exp(ex));
    T_drive(i_tq) = T_drive(i_tq) * (1 - w_tq) + T_max_per_wheel(i_tq) * w_tq;
end

% 牵引力控制: sigmoid平滑, 紧密逼近min(1, 0.25/kappa)
kappa_driven_max = max(kappa);
k0 = 0.25;
ex_k = min(max(-(kappa_driven_max - k0) * 200, -40), 40);
w_k = 1 / (1 + exp(ex_k));
slip_lim = k0 / max(kappa_driven_max, 1e-4);
slip_factor = (1 - w_k) * 1.0 + w_k * slip_lim;
T_drive = T_drive * slip_factor;

%% 8. 空气阻力
F_aero = aero(vx, p);

%% ===== 车身运动方程 =====

% 纵向合力
Fx_total = (Fx(1)+Fx(2))*cos(delta) - (Fy(1)+Fy(2))*sin(delta) + Fx(3) + Fx(4) - F_aero;
ax = (Fx_total - p.M * p.g * sin_g_lon) / p.M + vy * psi_dot;

% 横向合力
Fy_total = (Fx(1)+Fx(2))*sin(delta) + (Fy(1)+Fy(2))*cos(delta) + Fy(3) + Fy(4);
ay = (Fy_total + p.M * p.g * sin_g_lat) / p.M - vx * psi_dot;

% 横摆 (论文公式16)
dFx_f = Fx(2) - Fx(1);
dFy_f = Fy(1) - Fy(2);
psi_ddot = ((dFx_f*cos(delta) + dFy_f*sin(delta)) * p.B_f/2 + ...
            (Fx(4) - Fx(3)) * p.B_r/2 + ...
            p.a * (Fx(1)+Fx(2))*sin(delta) + p.a * (Fy(1)+Fy(2))*cos(delta) - ...
            p.b * (Fy(3)+Fy(4))) / p.I_z;

% 侧倾 (论文公式18)
phi_ddot = (p.m_s * p.C0 * (ay + vx*psi_dot) + ...
            0.5*(Fs(1)-Fs(2))*p.B_ff + 0.5*(Fs(3)-Fs(4))*p.B_rr + ...
            p.m_s * p.g * p.h_phi * cos_g * sin(phi) + ...
            p.m_s * p.g * p.h_phi * sin_g_lat * cos(phi)) / p.I_x;

% 俯仰 (论文公式17)
theta_ddot = (-p.m_s * p.F0 * (ax - vy*psi_dot) - (Fs(1)+Fs(2))*p.a + ...
              (Fs(3)+Fs(4))*p.b + ...
              p.m_s * p.g * p.h_theta * cos_g * sin(theta) + ...
              p.m_s * p.g * p.h_theta * sin_g_lon * cos(theta)) / p.I_y;

% 垂向 (论文公式15)
az = (-Fs(1)-Fs(2)-Fs(3)-Fs(4) + p.m_s * p.g * cos_g) / p.m_s;

%% ===== 车轮垂向动力学 =====
m_u = [p.m_uf; p.m_uf; p.m_ur; p.m_ur];
z_w_ddot = zeros(4,1);
for i = 1:4
    z_w_ddot(i) = (Fz_tire(i) - Fs(i) - m_u(i) * p.g * cos_g) / m_u(i);
end

%% ===== 车轮旋转动力学 =====
w_w_dot = zeros(4,1);
for i = 1:4
    w_w_dot(i) = (T_drive(i) - Fx(i)*p.r_w - T_roll(i) - T_brake(i)) / p.I_w;
end

%% ===== 组装状态导数 =====
dx = zeros(29,1);
dx(1)  = ax;
dx(2)  = ay;
dx(3)  = vz;
dx(4)  = az;
dx(5)  = phi_dot;
dx(6)  = phi_ddot;
dx(7)  = theta_dot;
dx(8)  = theta_ddot;
dx(9)  = psi_ddot;
dx(10:13) = z_w_dot;
dx(14:17) = z_w_ddot;
dx(18:21) = w_w_dot;
dx(22:25) = (Fx0 - Fx_relax) * inv_tau;  % 纵向轮胎力松弛
dx(26:29) = (Fy0 - Fy_relax) * inv_tau;  % 侧向轮胎力松弛
end
