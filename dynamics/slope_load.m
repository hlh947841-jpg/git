function [cos_g, sin_g_lat, sin_g_lon, Fz_mf] = slope_load(i_h_eff, i_c_eff, p)
%% slope_load.m — 坡度角计算 + 准静态垂向载荷分配
% 从 vehicle_dynamics.m 和 simulate.m 中提取的共享逻辑
%
% Input:
%   i_h_eff — 有效横向坡度比 (已经过 ramp)
%   i_c_eff — 有效纵向坡度比 (已经过 ramp)
%   p       — 参数结构体
%
% Output:
%   cos_g      — 合成坡度角余弦
%   sin_g_lat  — 横向坡度角正弦
%   sin_g_lon  — 纵向坡度角正弦
%   Fz_mf(4)   — 四轮准静态垂向载荷 [N]（用于 MF 缩放）

%% 坡度角
alpha_grad = atan(sqrt(i_h_eff^2 + i_c_eff^2));
alpha_lat  = atan(i_h_eff);
alpha_lon  = atan(i_c_eff);
% 限幅 (30°以内)
alpha_grad = min(max(alpha_grad, -p.slope_max_rad), p.slope_max_rad);
alpha_lat  = min(max(alpha_lat,  -p.slope_max_rad), p.slope_max_rad);
alpha_lon  = min(max(alpha_lon,  -p.slope_max_rad), p.slope_max_rad);

cos_g     = cos(alpha_grad);
sin_g_lat = sin(alpha_lat);
sin_g_lon = i_c_eff * cos(alpha_lat) * cos(alpha_grad);

%% 准静态垂向载荷 (含坡度载荷转移)
dFz_lon   = p.M * p.g * p.h_g * sin_g_lon / (2 * p.L);
dFz_lat_f = p.M * p.g * p.h_g * sin_g_lat / p.B_f;
dFz_lat_r = p.M * p.g * p.h_g * sin_g_lat / p.B_r;
Fz0_f = p.M * p.g * p.b * cos_g / (2 * p.L);
Fz0_r = p.M * p.g * p.a * cos_g / (2 * p.L);

Fz_mf = zeros(4,1);
Fz_mf(1) = Fz0_f - dFz_lon - dFz_lat_f;   % FL
Fz_mf(2) = Fz0_f - dFz_lon + dFz_lat_f;   % FR
Fz_mf(3) = Fz0_r + dFz_lon - dFz_lat_r;   % RL
Fz_mf(4) = Fz0_r + dFz_lon + dFz_lat_r;   % RR
Fz_mf = max(Fz_mf, 100);

end
