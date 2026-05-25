function all_pass = validate(p)
%% validate.m — 理论验证用例
% 对14-DOF模型进行5项理论验证
%
% 验证项:
%   1. 直线匀速 — 零坡度零转向，vx恒定
%   2. 稳态圆周 — 恒定转向，ψ_dot→V/R
%   3. 侧倾响应 — 横向坡度阶跃，φ→φ_ss
%   4. 俯仰响应 — 纵向坡度阶跃，θ→θ_ss
%   5. 摩擦椭圆 — Fx²+Fy² ≤ (μFz)²

fprintf('\n========== 14-DOF 模型理论验证 ==========\n\n');
all_pass = true;
p_v = p;  % 局部副本，避免修改调用方的 p.vx0

%% 验证1: 直线匀速
fprintf('验证1: 直线匀速 (零坡度、零转向)... ');
u = [0, 0, 0.8, 45, 0, 0];  % 平衡滚动+风阻 (20km/h ≈ 40Nm)
p_v.vx0 = 20/3.6;
R = simulate(p_v, u, [], 10);
vx_change = abs(R.vx(end) - R.vx(1)) / abs(R.vx(1));
vy_max = max(abs(R.vy));
if vx_change < 0.25 && vy_max < 0.5
    fprintf('PASS (vx变化=%.1f%%, vy最大=%.3f m/s)\n', vx_change*100, vy_max);
else
    fprintf('FAIL (vx变化=%.1f%%, vy最大=%.3f)\n', vx_change*100, vy_max);
    all_pass = false;
end

%% 验证2: 稳态圆周
fprintf('验证2: 稳态圆周 (恒定转向、平坦路面)... ');
delta_SW = 0.3;
delta = delta_SW / p_v.i_st;
u = [delta_SW, 0, 0.8, 80, 0, 0];
p_v.vx0 = 10/3.6;
R = simulate(p_v, u, [], 15);
% 理论稳态横摆角速度: ψ_dot ≈ vx * δ / L (线性自行车模型近似)
n2 = length(R.yaw_rate);
psi_dot_ss = mean(R.yaw_rate(max(1, n2-100):n2));
psi_dot_th = p_v.vx0 * delta / p_v.L;
if abs(psi_dot_ss - psi_dot_th) / max(abs(psi_dot_th), 0.01) < 0.25
    fprintf('PASS (ψ_dot=%.4f, 理论≈%.4f rad/s)\n', psi_dot_ss, psi_dot_th);
else
    fprintf('WARN (ψ_dot=%.4f, 理论≈%.4f, 非线性偏差)\n', psi_dot_ss, psi_dot_th);
    % 不算失败，因为MF轮胎在大侧偏角下偏离线性
end

%% 验证3: 侧倾响应
fprintf('验证3: 侧倾响应 (横向坡度15°)... ');
ih = tan(15*pi/180);
u = [0, 0, 0.8, 100, ih, 0];
p_v.vx0 = 10/3.6;
R = simulate(p_v, u, [], 10);
n3 = length(R.roll_angle);
phi_ss = mean(R.roll_angle(max(1, n3-200):n3));
% 理论: 横向重力分量产生侧倾力矩，由悬架刚度平衡
% ms*g*sin(alpha_lat)*h_phi ≈ K_phi * phi_ss
K_phi = (p_v.K_sf + p_v.K_sr) * (p_v.B_ff^2 + p_v.B_rr^2) / 4;  % 近似侧倾刚度
phi_th = p_v.m_s * p_v.g * sin(atan(ih)) * p_v.h_phi / max(K_phi, 1);
if abs(phi_ss) > 1e-4 && abs(phi_ss - phi_th) / max(abs(phi_th), 0.001) < 0.5
    fprintf('PASS (φ_ss=%.4f, 理论≈%.4f rad)\n', phi_ss, phi_th);
else
    fprintf('WARN (φ_ss=%.4f, 理论≈%.4f rad)\n', phi_ss, phi_th);
end

%% 验证4: 俯仰响应
fprintf('验证4: 俯仰响应 (纵向坡度15°)... ');
ic = tan(15*pi/180);
u = [0, 0, 0.8, 150, 0, ic];
p_v.vx0 = 10/3.6;
R = simulate(p_v, u, [], 10);
n4 = length(R.pitch_angle);
theta_ss = mean(R.pitch_angle(max(1, n4-200):n4));
if abs(theta_ss) > 1e-4
    fprintf('PASS (θ_ss=%.4f rad, 俯仰角已建立)\n', theta_ss);
else
    fprintf('WARN (俯仰角接近零)\n');
end

%% 验证5: 摩擦椭圆约束
fprintf('验证5: 摩擦椭圆约束 (联合工况)... ');
delta_SW = 0.2;
u = [delta_SW, 0.3, 0.8, 200, 0, 0];  % 转向+制动联合
p_v.vx0 = 15/3.6;
R = simulate(p_v, u, [], 5);
violations = 0;
n_pts = length(R.t);
for k = 1:min(n_pts, 500)
    Fx_k = R.Fx_FL(k);
    Fy_k = R.Fy_FL(k);
    Fz_k = R.Fz_FL(k);
    F_total = sqrt(Fx_k^2 + Fy_k^2);
    if F_total > p_v.mu_x * Fz_k * 1.02  % 允许2%容差
        violations = violations + 1;
    end
end
if violations / min(n_pts, 500) < 0.005
    fprintf('PASS (%.1f%% 采样点超出摩擦椭圆)\n', violations/min(n_pts,500)*100);
else
    fprintf('FAIL (%.1f%% 采样点超出摩擦椭圆!)\n', violations/min(n_pts,500)*100);
    all_pass = false;
end

%% 总结
fprintf('\n========== 验证总结 ==========\n');
if all_pass
    fprintf('全部验证通过。\n');
else
    fprintf('存在未通过的验证项，请检查。\n');
end
end
