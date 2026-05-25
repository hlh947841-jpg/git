function vehicle_sfun(block)
%% vehicle_sfun.m — 14-DOF Level-2 MATLAB S-Function
% MATLAB R2022b 兼容
% 29 连续状态: 车身6DOF + 4车轮垂向 + 4车轮旋转 + 8轮胎松弛力
%
% States:
%   x(1)=vx, x(2)=vy, x(3)=z, x(4)=vz
%   x(5)=phi, x(6)=phi_dot, x(7)=theta, x(8)=theta_dot, x(9)=psi_dot
%   x(10:13)=z_w(1:4), x(14:17)=z_w_dot(1:4), x(18:21)=w_w(1:4)
%   x(22:25)=Fx_tire(1:4), x(26:29)=Fy_tire(1:4)

setup(block);

function setup(block)
    % 1个输入端口 (6维)
    block.NumInputPorts  = 1;
    block.InputPort(1).Dimensions = 6;
    block.InputPort(1).DatatypeID = 0;
    block.InputPort(1).Complexity = 'Real';
    block.InputPort(1).DirectFeedthrough = true;
    block.InputPort(1).SamplingMode = 'Sample';

    % 8个输出端口
    block.NumOutputPorts = 8;
    out_labels = {'vx', 'vy', 'yaw_rate', 'roll_rate', 'pitch_rate', ...
                  'slip_angle_FL', 'roll_angle', 'pitch_angle'};
    for i = 1:8
        block.OutputPort(i).Dimensions = 1;
        block.OutputPort(i).DatatypeID = 0;
        block.OutputPort(i).Complexity = 'Real';
        block.OutputPort(i).SamplingMode = 'Sample';
    end

    % 29个连续状态 (含8个轮胎松弛力)
    block.NumContStates = 29;
    block.SampleTimes = [0 0];
    block.SimStateCompliance = 'DefaultSimState';

    % 对话框参数: 车辆参数结构体p
    block.NumDialogPrms = 1;
    block.DialogPrmsTunable = {'Nontunable'};

    block.RegBlockMethod('SetInputPortSamplingMode', @SetInPortMode);
    block.RegBlockMethod('InitializeConditions', @InitConditions);
    block.RegBlockMethod('Outputs', @Outputs);
    block.RegBlockMethod('Derivatives', @Derivatives);
end

function SetInPortMode(block, idx, mode)
    block.InputPort(idx).SamplingMode = mode;
end

function InitConditions(block)
    p = block.DialogPrm(1).Data;
    x0 = zeros(29, 1);
    if isfield(p, 'vx0'), x0(1) = p.vx0; end
    x0(18:21) = x0(1) / p.r_w;

    F_s0_f = p.m_s * p.g * p.b / (2 * p.L);
    F_s0_r = p.m_s * p.g * p.a / (2 * p.L);
    x0(10) = -(F_s0_f + p.m_uf * p.g) / p.K_t;
    x0(11) = x0(10);
    x0(12) = -(F_s0_r + p.m_ur * p.g) / p.K_t;
    x0(13) = x0(12);
    x0(3)  = x0(10);

    % 轮胎松弛力初始值 (t=0时无转向无驱动, 力为零)
    x0(22:29) = 0;

    block.ContStates.Data = x0;
end

function Outputs(block)
    x = block.ContStates.Data;
    p = block.DialogPrm(1).Data;

    block.OutputPort(1).Data = x(1);   % vx
    block.OutputPort(2).Data = x(2);   % vy
    block.OutputPort(3).Data = x(9);   % yaw rate
    block.OutputPort(4).Data = x(6);   % roll rate
    block.OutputPort(5).Data = x(8);   % pitch rate

    % 前左轮侧偏角
    u = block.InputPort(1).Data;
    delta = u(1) / p.i_st;
    eps_v = p.eps_v;
    alpha_FL = delta - atan((x(2) + p.a*x(9)) / ...
                max(abs(x(1) + p.B_f/2*x(9)), eps_v));
    block.OutputPort(6).Data = alpha_FL;

    block.OutputPort(7).Data = x(5);   % roll angle
    block.OutputPort(8).Data = x(7);   % pitch angle
end

function Derivatives(block)
    p = block.DialogPrm(1).Data;
    x = block.ContStates.Data;
    u = block.InputPort(1).Data;

    dx = vehicle_dynamics(0, x, p, u);
    block.Derivatives.Data = dx;
end
end
