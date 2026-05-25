function results = run_batch(p)
%% run_batch.m — 批量27工况仿真
% 3种车速 × 3种坡度 × 3种坡度类型 = 27个工况
%
% Output:
%   results — 3×3×3 cell array: results{speed_idx, grad_idx, type_idx}
%             type_idx: 1=横向, 2=纵向, 3=合成

speeds_kmh = [10, 20, 30];
speeds = speeds_kmh / 3.6;
i_vals = [0, 0.268, 0.577];  % tan(0°), tan(15°), tan(30°)
angle_deg = [0, 15, 30];
steer_amp = 0.04;  % 方向盘转角阶跃 [rad]

type_names = {'横向坡度 i_h', '纵向坡度 i_c', '合成坡度 i'};
results = cell(length(speeds), length(i_vals), 3);

for type_idx = 1:3
    fprintf('\n========== 场景%d: %s ==========\n', type_idx, type_names{type_idx});

    for si = 1:length(speeds)
        vx0 = speeds(si);

        for gi = 1:length(i_vals)
            % 构造输入
            switch type_idx
                case 1  % 横向坡度
                    ih = i_vals(gi); ic = 0;
                    dSW = steer_amp;
                    % 维持车速稳定: 基础阻力 + 转向阻力（坡度越大转向阻力越大）
                    F_resist = p.M * p.g * p.f_roll + 0.5 * p.rho_air * p.C_d * p.A_f * vx0^2;
                    T_e = F_resist * p.r_w / (0.8 * p.eta_CVT * p.i0) * (1.2 + i_vals(gi)*2.0);
                case 2  % 纵向坡度 (轻微转向以展示完整动力学)
                    ih = 0; ic = i_vals(gi);
                    dSW = steer_amp * 0.25;
                    % 前馈: 滚动阻力 + 风阻 + 坡度阻力, 含20%余量
                    F_resist2 = p.M * p.g * p.f_roll + 0.5 * p.rho_air * p.C_d * p.A_f * vx0^2;
                    F_grade2 = p.M * p.g * sin(atan(ic));
                    T_e = (F_resist2 + F_grade2) * p.r_w / (0.8 * p.eta_CVT * p.i0) * 1.2;
                case 3  % 合成坡度
                    ih = i_vals(gi)/sqrt(2);
                    ic = i_vals(gi)/sqrt(2);
                    % 陡坡上降低转向幅度 (避免内侧轮过度减载)
                    dSW = steer_amp * max(0.4, 1 - i_vals(gi)/p.slope_max);
                    cos_grad = cos(atan(i_vals(gi)));
                    F_resist3 = p.M * p.g * p.f_roll * cos_grad + 0.5 * p.rho_air * p.C_d * p.A_f * vx0^2;
                    F_grade3 = p.M * p.g * sin(atan(ic));
                    T_e = (F_resist3 + F_grade3) * p.r_w / (0.8 * p.eta_CVT * p.i0) * 1.2;
            end

            u = [dSW, 0, 0.8, T_e, ih, ic];

            % 设置初始车速
            p_sim = p;
            p_sim.vx0 = vx0;

            fprintf('  v=%.0f km/h, %s=%.0f° (i=%.3f)... ', ...
                    speeds_kmh(si), type_names{type_idx}, angle_deg(gi), i_vals(gi));

            try
                R = simulate(p_sim, u, [], 5);
                results{si, gi, type_idx} = R;
                fprintf('OK (%.0f steps)\n', length(R.t));
            catch ME
                fprintf('FAILED: %s\n', ME.message);
                results{si, gi, type_idx} = [];
            end
        end
    end
end

% 保存
out_dir = fileparts(mfilename('fullpath'));
save(fullfile(out_dir, '..', 'batch_results.mat'), 'results', ...
     'speeds_kmh', 'i_vals', 'angle_deg', 'type_names');
fprintf('\n批量仿真完成，结果已保存至 batch_results.mat\n');
end
