function plot_results(results, speeds_kmh, i_vals, type_names)
%% plot_results.m — 14-DOF 仿真结果可视化
% 对每种坡度类型生成12子图 (3×4布局)
%
% Input:
%   results     — 3×3×3 cell array from run_batch
%   speeds_kmh  — 车速标签 (如 [10, 20, 30])
%   i_vals      — 坡度比值
%   type_names  — 坡度类型名称 cell array

if nargin < 4
    type_names = {'横向坡度 i_h', '纵向坡度 i_c', '合成坡度 i'};
end

colors = lines(3);
speed_labels = arrayfun(@(v) sprintf('%.0f km/h', v), speeds_kmh, 'UniformOutput', false);
grad_labels  = {'0°', '15°', '30°'};
mid_speed = 2;  % 以20 km/h为中间车速
max_grad  = 3;  % 30° 为最大坡度

out_dir = fullfile(fileparts(mfilename('fullpath')), '..', '仿真结果图片');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

for type_idx = 1:3
    fig = figure('Name', type_names{type_idx}, 'NumberTitle', 'off', ...
                 'Position', [50, 50, 1400, 900]);

    % ---- 第1行: 坡度效应 (固定20 km/h) ----
    subplot(3,4,1); hold on; grid on;
    for gi = 1:3
        R = results{mid_speed, gi, type_idx};
        if ~isempty(R), plot(R.t, R.yaw_rate, 'Color', colors(gi,:), 'LineWidth', 1.5); end
    end
    xlabel('时间 t/s'); ylabel('横摆角速度 / (rad/s)');
    title(['横摆角速度 (' speed_labels{mid_speed} ')']);
    legend(grad_labels, 'Location', 'best'); xlim([0 3]);

    subplot(3,4,2); hold on; grid on;
    for gi = 1:3
        R = results{mid_speed, gi, type_idx};
        if ~isempty(R), plot(R.t, R.slip_angle_FL, 'Color', colors(gi,:), 'LineWidth', 1.5); end
    end
    xlabel('时间 t/s'); ylabel('前轮侧偏角 α / rad');
    title(['前轮侧偏角 (' speed_labels{mid_speed} ')']);
    legend(grad_labels, 'Location', 'best'); xlim([0 3]);

    subplot(3,4,3); hold on; grid on;
    for gi = 1:3
        R = results{mid_speed, gi, type_idx};
        if ~isempty(R), plot(R.t, R.roll_rate, 'Color', colors(gi,:), 'LineWidth', 1.5); end
    end
    xlabel('时间 t/s'); ylabel('侧倾角速度 / (rad/s)');
    title(['侧倾角速度 (' speed_labels{mid_speed} ')']);
    legend(grad_labels, 'Location', 'best'); xlim([0 3]);

    subplot(3,4,4); hold on; grid on;
    for gi = 1:3
        R = results{mid_speed, gi, type_idx};
        if ~isempty(R), plot(R.t, R.vx*3.6, 'Color', colors(gi,:), 'LineWidth', 1.5); end
    end
    xlabel('时间 t/s'); ylabel('车速 v_x / (km/h)');
    title(['纵向车速 (' speed_labels{mid_speed} ')']);
    legend(grad_labels, 'Location', 'best');

    % ---- 第2行: 车速效应 (固定30°) ----
    subplot(3,4,5); hold on; grid on;
    for si = 1:3
        R = results{si, max_grad, type_idx};
        if ~isempty(R), plot(R.t, R.yaw_rate, 'Color', colors(si,:), 'LineWidth', 1.5); end
    end
    xlabel('时间 t/s'); ylabel('横摆角速度 / (rad/s)');
    title(['横摆角速度 (' grad_labels{max_grad} ')']);
    legend(speed_labels, 'Location', 'best'); xlim([0 3]);

    subplot(3,4,6); hold on; grid on;
    for si = 1:3
        R = results{si, max_grad, type_idx};
        if ~isempty(R), plot(R.t, R.slip_angle_FL, 'Color', colors(si,:), 'LineWidth', 1.5); end
    end
    xlabel('时间 t/s'); ylabel('前轮侧偏角 α / rad');
    title(['前轮侧偏角 (' grad_labels{max_grad} ')']);
    legend(speed_labels, 'Location', 'best'); xlim([0 3]);

    subplot(3,4,7); hold on; grid on;
    for si = 1:3
        R = results{si, max_grad, type_idx};
        if ~isempty(R), plot(R.t, R.roll_rate, 'Color', colors(si,:), 'LineWidth', 1.5); end
    end
    xlabel('时间 t/s'); ylabel('侧倾角速度 / (rad/s)');
    title(['侧倾角速度 (' grad_labels{max_grad} ')']);
    legend(speed_labels, 'Location', 'best'); xlim([0 3]);

    subplot(3,4,8); hold on; grid on;
    for si = 1:3
        R = results{si, max_grad, type_idx};
        if ~isempty(R), plot(R.t, R.vx*3.6, 'Color', colors(si,:), 'LineWidth', 1.5); end
    end
    xlabel('时间 t/s'); ylabel('车速 v_x / (km/h)');
    title(['纵向车速 (' grad_labels{max_grad} ')']);
    legend(speed_labels, 'Location', 'best');

    % ---- 第3行: 附加输出 (固定20 km/h) ----
    subplot(3,4,9); hold on; grid on;
    for gi = 1:3
        R = results{mid_speed, gi, type_idx};
        if ~isempty(R), plot(R.t, R.roll_angle, 'Color', colors(gi,:), 'LineWidth', 1.5); end
    end
    xlabel('时间 t/s'); ylabel('侧倾角 φ / rad');
    title('侧倾角'); legend(grad_labels, 'Location', 'best'); xlim([0 3]);

    subplot(3,4,10); hold on; grid on;
    for gi = 1:3
        R = results{mid_speed, gi, type_idx};
        if ~isempty(R), plot(R.t, R.pitch_rate, 'Color', colors(gi,:), 'LineWidth', 1.5); end
    end
    xlabel('时间 t/s'); ylabel('俯仰角速度 / (rad/s)');
    title('俯仰角速度'); legend(grad_labels, 'Location', 'best'); xlim([0 3]);

    subplot(3,4,11); hold on; grid on;
    for gi = 1:3
        R = results{mid_speed, gi, type_idx};
        if ~isempty(R), plot(R.t, R.vy, 'Color', colors(gi,:), 'LineWidth', 1.5); end
    end
    xlabel('时间 t/s'); ylabel('横向速度 v_y / (m/s)');
    title('横向速度'); legend(grad_labels, 'Location', 'best'); xlim([0 3]);

    subplot(3,4,12); hold on; grid on;
    for gi = 1:3
        R = results{mid_speed, gi, type_idx};
        if ~isempty(R), plot(R.t, R.pitch_angle, 'Color', colors(gi,:), 'LineWidth', 1.5); end
    end
    xlabel('时间 t/s'); ylabel('俯仰角 θ / rad');
    title('俯仰角'); legend(grad_labels, 'Location', 'best'); xlim([0 3]);

    sgtitle(['14自由度模型 — ' type_names{type_idx}]);

    % 保存
    fname = fullfile(out_dir, sprintf('%d_%s.png', type_idx, type_names{type_idx}));
    saveas(fig, fname);
    fprintf('图片已保存: %s\n', fname);
end
end
