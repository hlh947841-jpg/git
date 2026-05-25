function build_model(root_dir)
%% build_model.m — 自动构建14-DOF Simulink模型
% 生成 vehicle_14dof.slx（保存在本项目 simulink/ 目录下）
% MATLAB R2022b 兼容
%
% Input:
%   root_dir — 项目根目录路径（可选，默认自动检测）

if nargin < 1 || isempty(root_dir)
    root_dir = fileparts(mfilename('fullpath'));  % simulink/ 目录
    root_dir = fileparts(root_dir);                % 项目根目录
end

model_name = 'vehicle_14dof';
model_path = fullfile(root_dir, 'simulink', model_name);

% 关闭已有模型
if bdIsLoaded(model_name)
    close_system(model_name, 0);
end

% 确保路径
addpath(genpath(root_dir));

% 确保参数已加载
if ~evalin('base', 'exist(''p'',''var'')')
    p = vehicle_params();
    assignin('base', 'p', p);
end

fprintf('构建 Simulink 模型: %s ...\n', model_name);
new_system(model_name);
load_system(model_name);

%% S-Function 块
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
          [model_name '/14DOF_Dynamics']);
set_param([model_name '/14DOF_Dynamics'], 'FunctionName', 'vehicle_sfun');
set_param([model_name '/14DOF_Dynamics'], 'Parameters', 'p');
set_param([model_name '/14DOF_Dynamics'], 'Position', [350, 150, 550, 450]);

%% 输入常量块 (6个)
in_labels = {'delta_SW', 'beta', 'i_cvt', 'T_e', 'i_h', 'i_c'};
in_defaults = {'0.04', '0', '0.8', '120', '0', '0'};

for i = 1:6
    blk = [model_name '/' in_labels{i}];
    add_block('simulink/Sources/Constant', blk);
    set_param(blk, 'Value', in_defaults{i});
    set_param(blk, 'Position', [30, 30 + i*40, 100, 55 + i*40]);
end

%% Mux (6合1)
add_block('simulink/Signal Routing/Mux', [model_name '/Mux']);
set_param([model_name '/Mux'], 'Inputs', '6');
set_param([model_name '/Mux'], 'Position', [180, 100, 215, 340]);

for i = 1:6
    add_line(model_name, [in_labels{i} '/1'], ['Mux/' num2str(i)]);
end

%% S-Function 输入
add_line(model_name, 'Mux/1', '14DOF_Dynamics/1');

%% 输出端口 + Scope
out_names = {'vx', 'vy', 'yaw_rate', 'roll_rate', 'pitch_rate', ...
             'slip_angle_FL', 'roll_angle', 'pitch_angle'};

for i = 1:8
    out_blk = [model_name '/' out_names{i}];
    add_block('simulink/Sinks/Out1', out_blk);
    set_param(out_blk, 'Position', [650, 50 + i*45, 685, 70 + i*45]);

    scope_blk = [model_name '/Scope_' out_names{i}];
    add_block('simulink/Sinks/Scope', scope_blk);
    set_param(scope_blk, 'Position', [750, 50 + i*45, 830, 70 + i*45]);

    add_line(model_name, ['14DOF_Dynamics/' num2str(i)], [out_names{i} '/1']);
    add_line(model_name, ['14DOF_Dynamics/' num2str(i)], ['Scope_' out_names{i} '/1']);
end

%% PreLoadFcn — 打开模型时自动加载参数
set_param(model_name, 'PreLoadFcn', ...
    ['addpath(genpath(''' root_dir ''')); p=vehicle_params(); assignin(''base'',''p'',p);']);

%% 保存到 simulink/ 目录
save_system(model_name, model_path);
fprintf('Simulink 模型已保存: %s.slx\n', model_path);
fprintf('用法: open_system(''%s''); sim(''%s'');\n', model_path, model_name);
end
