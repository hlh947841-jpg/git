function R = simulate(p, u, x0, T_sim, opts)
%% simulate.m — 单工况 ODE 仿真
% 使用 ode15s 求解 14-DOF 车辆动力学方程
%
% Input:
%   p      — 参数结构体
%   u(6)   — 输入向量 [delta_SW, beta_brk, i_cvt, T_e, i_h, i_c]
%   x0(29) — 初始状态向量（可选，默认自动计算）
%   T_sim  — 仿真时长 [s]（默认5s）
%   opts   — odeset 选项（可选）
%
% Output:
%   R — 结构体，包含 t, x, vx, vy, yaw_rate, roll_rate, pitch_rate,
%       roll_angle, pitch_angle, slip_angle_FL 等字段

if nargin < 3 || isempty(x0)
    x0 = build_initial_state(p, u);
end
if nargin < 4 || isempty(T_sim)
    T_sim = 5;
end
if nargin < 5 || isempty(opts)
    opts = odeset('RelTol', 1e-4, 'AbsTol', 1e-6, ...
                  'MaxStep', 0.005, 'InitialStep', 1e-4, ...
                  'Events', @(t,x) speed_event(t, x, p));
end

% ODE求解
odefun = @(t,x) vehicle_dynamics(t, x, p, u);
[t, x] = ode15s(odefun, [0 T_sim], x0, opts);

% 提取关键输出
R.t = t;
R.x = x;
R.vx = x(:,1);
R.vy = x(:,2);
R.yaw_rate   = x(:,9);
R.roll_rate  = x(:,6);
R.pitch_rate = x(:,8);
R.roll_angle  = x(:,5);
R.pitch_angle = x(:,7);

% 计算前左轮侧偏角（用于绘图和验证）
delta = u(1) / p.i_st;
R.slip_angle_FL = delta - atan((x(:,2) + p.a*x(:,9)) ./ ...
                    max(abs(x(:,1) + p.B_f/2*x(:,9)), p.eps_v));

% 计算轮胎力时间历程（用于摩擦椭圆验证）
R.Fx_FL = zeros(length(t),1);
R.Fy_FL = zeros(length(t),1);
R.Fz_FL = zeros(length(t),1);
for k = 1:length(t)
    [Fx_k, Fy_k, Fz_k] = compute_tire_forces_at_state(t(k), x(k,:)', p, u);
    R.Fx_FL(k) = Fx_k(1);
    R.Fy_FL(k) = Fy_k(1);
    R.Fz_FL(k) = Fz_k(1);
end
end

%% 辅助: 构造初始状态
function x0 = build_initial_state(p, u)
    x0 = zeros(29,1);
    vx0 = p.vx0;
    x0(1) = vx0;
    x0(18:21) = vx0 / p.r_w;  % 车轮初始角速度与车速匹配

    % 静态轮胎压缩量
    F_s0_f = p.m_s * p.g * p.b / (2 * p.L);
    F_s0_r = p.m_s * p.g * p.a / (2 * p.L);
    x0(10) = -(F_s0_f + p.m_uf * p.g) / p.K_t;  % FL
    x0(11) = x0(10);                              % FR
    x0(12) = -(F_s0_r + p.m_ur * p.g) / p.K_t;  % RL
    x0(13) = x0(12);                              % RR
    x0(3)  = x0(10);                              % 车身初始高度

    % 轮胎松弛力初始值: 设为静态纵/侧向力 (t=0时无转向无驱动, 力为零)
    x0(22:29) = 0;
end

%% 辅助: ODE事件函数 — 车速过低时终止仿真
function [value, isterminal, direction] = speed_event(t, x, p)
    value = x(1) - p.eps_v * 0.5;   % vx > 0.25 m/s 继续
    isterminal = 1;                  % 触发即终止
    direction = -1;                  % 仅下降沿触发
end

%% 辅助: 计算某时刻的轮胎力
function [Fx, Fy, Fz_mf] = compute_tire_forces_at_state(t, x, p, u)
    vx = x(1); vy = x(2); z = x(3); vz = x(4);
    phi = x(5); phi_dot = x(6);
    theta = x(7); theta_dot = x(8);
    psi_dot = x(9);
    z_w = x(10:13); z_w_dot = x(14:17); w_w = x(18:21);

    % 与 vehicle_dynamics.m 一致的输入平滑过渡
    tau = min(t / 2.0, 1);
    ramp = tau^5 * (126 - 420*tau + 540*tau^2 - 315*tau^3 + 70*tau^4);
    delta = (u(1) / p.i_st) * ramp;

    [~, ~, ~, Fz_mf] = slope_load(u(5)*ramp, u(6)*ramp, p);

    [alpha, kappa, ~] = tire_kinematics(vx, vy, psi_dot, w_w, delta, p);
    Fz_tire = tire_vertical(z_w, z_w_dot, p);
    [Fx, Fy] = tire_forces(alpha, kappa, Fz_tire, p);
end
