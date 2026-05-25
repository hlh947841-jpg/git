%% run_all.m — 14-DOF 底盘动力学模型一键运行入口
% 流程: 参数加载 → ODE仿真 → 批量27工况 → 可视化 → 验证 → Simulink仿真 → 保存
% 参考论文: 14-DOF车辆动力学模型在坡度路面上的操纵稳定性分析
%
% 使用方法: 在 MATLAB 中运行此脚本
%   >> run_all

clear; clc; close all;

%% 0. 路径设置
root_dir = fileparts(mfilename('fullpath'));
addpath(genpath(root_dir));
fprintf('工作目录: %s\n', root_dir);

%% 1. 加载参数
fprintf('\n========== 第1步: 加载车辆参数 ==========\n');
p = vehicle_params();

%% 2. ODE 单工况仿真 (快速验证)
fprintf('\n========== 第2步: ODE单工况验证 ==========\n');
u_quick = [0.04, 0, 0.8, 120, 0, 0];  % 平路转向
p.vx0 = 20/3.6;
fprintf('平路转向工况 (20 km/h, δ_SW=0.04 rad)...\n');
R_quick = simulate(p, u_quick, [], 5);
fprintf('  仿真完成: %.0f步, vx终点=%.1f km/h\n', length(R_quick.t), R_quick.vx(end)*3.6);

%% 3. 批量27工况仿真
fprintf('\n========== 第3步: 批量27工况仿真 ==========\n');
results = run_batch(p);

% 提取元信息
speeds_kmh = [10, 20, 30];
i_vals = [0, 0.268, 0.577];
type_names = {'横向坡度 i_h', '纵向坡度 i_c', '合成坡度 i'};

%% 4. 可视化
fprintf('\n========== 第4步: 结果可视化 ==========\n');
plot_results(results, speeds_kmh, i_vals, type_names);

%% 5. 理论验证
fprintf('\n========== 第5步: 理论验证 ==========\n');
all_pass = validate(p);

%% 6. Simulink 模型构建与仿真
fprintf('\n========== 第6步: Simulink仿真 ==========\n');
try
    % 构建模型
    build_model(root_dir);

    % 运行Simulink仿真 (横向坡度工况, 20 km/h, 30°)
    model_name = 'vehicle_14dof';
    fprintf('运行 Simulink 仿真...\n');

    set_param([model_name '/delta_SW'], 'Value', '0.04');
    set_param([model_name '/beta'], 'Value', '0');
    set_param([model_name '/i_cvt'], 'Value', '0.8');
    set_param([model_name '/T_e'], 'Value', '120');
    set_param([model_name '/i_h'], 'Value', '0.577');
    set_param([model_name '/i_c'], 'Value', '0');

    simOut = sim(model_name, 'StopTime', '5', ...
                 'Solver', 'ode15s', 'MaxStep', '0.005', ...
                 'RelTol', '1e-4', 'AbsTol', '1e-6');

    fprintf('  Simulink仿真完成。\n');
catch ME
    fprintf('  Simulink仿真跳过: %s\n', ME.message);
end

%% 7. 保存结果
fprintf('\n========== 第7步: 保存结果 ==========\n');
save(fullfile(root_dir, 'final_results.mat'), 'p', 'results', ...
     'R_quick', 'all_pass', 'speeds_kmh', 'i_vals');
fprintf('结果已保存至 final_results.mat\n');

%% 总结
fprintf('\n========================================\n');
fprintf('  14-DOF 底盘动力学模型仿真完成\n');
fprintf('========================================\n');
fprintf('  模型自由度: 14 (车身6 + 车轮垂向4 + 车轮旋转4)\n');
fprintf('  状态变量数: 29 (含8个轮胎松弛力状态)\n');
fprintf('  轮胎模型:   Magic Formula + 摩擦椭圆联合工况修正\n');
fprintf('  仿真工况数: 27 (3车速×3坡度×3类型)\n');
fprintf('  模块化结构: config/ dynamics/ simulation/ simulink/\n');
fprintf('  验证结果:   %s\n', ternary(all_pass, '全部通过', '部分未通过'));
fprintf('========================================\n');

function s = ternary(cond, t, f)
    if cond, s = t; else, s = f; end
end
