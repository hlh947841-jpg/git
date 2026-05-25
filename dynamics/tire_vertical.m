function Fz_tire = tire_vertical(z_w, z_w_dot, p)
%% tire_vertical.m — 轮胎垂向力计算
% 地面通过轮胎给车轮的垂向支撑力
% 仅当车轮"压入"地面 (z_w < 0, 即车轮低于地面) 时才产生正向力
%
% Input:
%   z_w(4)     — 四轮垂向位移 [m]（地面为 z=0，向下为负）
%   z_w_dot(4) — 四轮垂向速度 [m/s]
%   p          — 参数结构体
% Output:
%   Fz_tire(4) — 轮胎垂向力 [N]

Fz_tire = zeros(4,1);
eps_gnd = 1e-3;  % 光滑近似的过渡宽度 [m]
for i = 1:4
    % 轮胎压入地面的深度 (光滑近似 max(0 - z_w, 0))
    penetration = 0.5 * ((0 - z_w(i)) + sqrt((0 - z_w(i))^2 + eps_gnd^2));
    Fz_tire(i) = p.K_t * penetration + p.C_t * (0 - z_w_dot(i));
    % 地面只能推不能拉: 光滑 clamp，防止车轮快速回弹时力变负
    Fz_tire(i) = 0.5 * (Fz_tire(i) + sqrt(Fz_tire(i)^2 + 1));
end
end
