function [Fx, Fy] = tire_forces(alpha, kappa, Fz_mf, p)
%% tire_forces.m — Magic Formula 轮胎力 + 摩擦椭圆联合工况修正
% 先计算纯侧偏/纯纵滑的 MF 力，再用摩擦椭圆耦合
% 注意: Fz参数使用动态轮胎垂向力，而非准静态载荷
%
% Input:
%   alpha(4)   — 四轮侧偏角 [rad]
%   kappa(4)   — 四轮纵向滑移率 [-]
%   Fz_mf(4)   — 四轮准静态垂向载荷 [N]（用于 MF 缩放）
%   p          — 参数结构体
%
% Output:
%   Fx(4)      — 四轮纵向力 [N]（含联合工况修正）
%   Fy(4)      — 四轮侧向力 [N]（含联合工况修正）

Fx = zeros(4,1);
Fy = zeros(4,1);

%% 各轮独立计算
for i = 1:4
    Fz = max(Fz_mf(i), 100);  % 防止零/负垂向力

    % --- 纯纵滑 Magic Formula ---
    Dx = p.D_x * (Fz / p.Fz0);
    Dx = max(Dx, 1);
    x_arg_x = p.B_x * kappa(i);
    Fx0 = Dx * sin(p.C_x * atan(x_arg_x - p.E_x * (x_arg_x - atan(x_arg_x))));

    % --- 纯侧偏 Magic Formula ---
    Dy = p.D_y * (Fz / p.Fz0);
    Dy = max(Dy, 1);
    x_arg_y = p.B_y * alpha(i);
    Fy0 = Dy * sin(p.C_y * atan(x_arg_y - p.E_y * (x_arg_y - atan(x_arg_y))));

    % --- 摩擦椭圆联合工况修正 ---
    % Fx0_max 和 Fy0_max 为当前垂向载荷下的极限力
    Fx0_max = p.mu_x * Fz;
    Fy0_max = p.mu_y * Fz;

    gamma_x = abs(Fx0) / max(Fx0_max, 1e-6);
    gamma_y = abs(Fy0) / max(Fy0_max, 1e-6);

    r2 = gamma_x^2 + gamma_y^2;
    if r2 > 1
        % 等比例缩放使合成力落在摩擦椭圆内
        r = 1 / sqrt(r2);
        Fx(i) = Fx0 * r;
        Fy(i) = Fy0 * r;
    else
        Fx(i) = Fx0;
        Fy(i) = Fy0;
    end
end
end
