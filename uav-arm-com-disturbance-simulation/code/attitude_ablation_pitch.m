clear; clc; close all;

%% ============================================================
%  实验 3：PID / PID+FF / PID + ESO / PID+FF+ESO 俯仰通道消融仿真
%
%  前置条件：
%  已经运行过 02_com_workspace_scan_with_base.m
%  并生成 results/com_workspace_scan_with_base.csv
%
%  本实验只验证最小俯仰通道：
%       Jy * theta_ddot = u + d_cg(q) + d_res(t)
%
%  其中 d_cg(q) 采用零位增量扰动：
%       d_cg(q) = tau_y(q) - tau_y(q0)
%
%  控制器：
%       C0: PID
%       C1: PID + FF
%       C2: PID + ESO
%       C3: PID + FF + ESO
% ============================================================

%% ========== 1. 读取质心扰动力矩扫描结果 ==========
csvFile = fullfile('results','com_workspace_scan_with_base.csv');

if ~isfile(csvFile)
    error('找不到 %s，请先运行质心映射扫描脚本。', csvFile);
end

Tmap = readtable(csvFile);

% 用散点插值构造 tau_y(q1,q2) 映射
tauY_fun = scatteredInterpolant( ...
    Tmap.q1_deg, Tmap.q2_deg, Tmap.tau_y_Nm, ...
    'linear', 'nearest');

tau_y_zero = tauY_fun(0, 0);

fprintf('\n===== 前馈扰动力矩映射 =====\n');
fprintf('tau_y_zero = %.6f N*m\n', tau_y_zero);
fprintf('tau_y_90_0 = %.6f N*m\n', tauY_fun(90,0));
fprintf('delta_tau_y_90_0 = %.6f N*m\n', tauY_fun(90,0) - tau_y_zero);

%% ========== 2. 冻结最小姿态模型参数 ==========
params.Jy = 0.09;          % kg*m^2，临时俯仰惯量
params.tauMax = 3.0;       % N*m，临时俯仰控制力矩限幅
params.dt = 0.002;         % s，仿真步长 500 Hz
params.Tend = 8.0;         % s，总仿真时间

% 轻微线性阻尼，代表未建模姿态阻尼/内环阻尼
% 若不希望加入阻尼，可设为 0
params.damping = 0.02;     % N*m*s/rad

% PID 参数
% 先用二阶系统近似整定：
% Kp = Jy*wn^2, Kd = 2*zeta*Jy*wn
wn = 6.0;                  % rad/s
zeta = 0.9;
params.Kp = params.Jy * wn^2;
params.Kd = 2 * zeta * params.Jy * wn;
params.Ki = 1.2;           % N*m/(rad*s)，适度积分

% 积分限幅，防止 windup
params.intLimit = 0.8;     % rad*s

% ESO 参数
params.b0 = 1 / params.Jy; % theta_ddot = b0*u + f
params.eso_w = 24.0;       % ESO 带宽 rad/s

params.beta1 = 3 * params.eso_w;
params.beta2 = 3 * params.eso_w^2;
params.beta3 = params.eso_w^3;

fprintf('\n===== 冻结的最小姿态模型参数 =====\n');
fprintf('Jy = %.4f kg*m^2\n', params.Jy);
fprintf('tauMax = %.3f N*m\n', params.tauMax);
fprintf('dt = %.4f s\n', params.dt);
fprintf('Kp = %.4f, Ki = %.4f, Kd = %.4f\n', ...
    params.Kp, params.Ki, params.Kd);
fprintf('ESO bandwidth = %.2f rad/s\n', params.eso_w);

%% ========== 3. 生成机械臂运动轨迹 ==========
t = 0:params.dt:params.Tend;
N = length(t);

traj.q1_deg = zeros(1,N);
traj.q2_deg = zeros(1,N);
traj.q3_deg = zeros(1,N);

% 轨迹：J1 从 0° 平滑展开到 90°，J2=0
% 1s 开始，5s 结束，之后保持
tStart = 1.0;
tEnd = 5.0;

for k = 1:N
    traj.q1_deg(k) = smoothStepTrajectory(t(k), tStart, tEnd, 0, 90);
    traj.q2_deg(k) = 0;
    traj.q3_deg(k) = 0;
end

%% ========== 4. 定义两个仿真场景 ==========
scenarios(1).name = 'A_nominal_quasi_static';
scenarios(1).plantScale = 1.00;
scenarios(1).modelScale = 1.00;
scenarios(1).pulseAmp = 0.0;
scenarios(1).pulseStart = 3.0;
scenarios(1).pulseEnd = 3.2;

scenarios(2).name = 'B_model_error_and_pulse';
scenarios(2).plantScale = 1.10;   % plant 真实扰动偏大 10%
scenarios(2).modelScale = 0.90;   % 前馈模型低估 10%
scenarios(2).pulseAmp = -0.25;    % N*m，额外残余扰动
scenarios(2).pulseStart = 3.0;
scenarios(2).pulseEnd = 3.25;

%% ========== 5. 控制器列表 ==========
controllers = {'PID', 'PID_FF', 'PID_ESO', 'PID_FF_ESO'};
th = sim_thresholds();

%% ========== 6. 运行仿真 ==========
if ~exist('results', 'dir')
    mkdir('results');
end

allMetrics = [];

for s = 1:length(scenarios)

    scenario = scenarios(s);

    fprintf('\n\n=============================================\n');
    fprintf('开始场景：%s\n', scenario.name);
    fprintf('=============================================\n');

    simResults = struct();

    for c = 1:length(controllers)

        ctrlName = controllers{c};

        result = simulatePitchAblation( ...
            ctrlName, params, traj, t, tauY_fun, tau_y_zero, scenario);

        simResults.(ctrlName) = result;

        fprintf('\n[%s] %s\n', scenario.name, ctrlName);
        fprintf('Peak |theta| = %.4f deg\n', result.metrics.peakThetaDeg);
        fprintf('RMS  theta   = %.4f deg\n', result.metrics.rmsThetaDeg);
        fprintf('IAE          = %.4f deg*s\n', result.metrics.iaeDegSec);
        fprintf('Max |u|      = %.4f N*m\n', result.metrics.maxAbsU);
        fprintf('Sat ratio    = %.2f %%\n', result.metrics.satRatio*100);
        fprintf('Judgement    = %s\n', result.metrics.judgement);

        allMetrics = [allMetrics; ...
            {scenario.name, ctrlName, ...
             result.metrics.peakThetaDeg, ...
             result.metrics.rmsThetaDeg, ...
             result.metrics.iaeDegSec, ...
             result.metrics.maxAbsU, ...
             result.metrics.satRatio, ...
             result.metrics.judgement}];
    end

    %% ========== 7. 绘图：姿态响应 ==========
    figure; hold on;
    for c = 1:length(controllers)
        ctrlName = controllers{c};
        plot(t, simResults.(ctrlName).theta_deg, 'LineWidth', 1.5);
    end
    xlabel('时间 / s');
    ylabel('俯仰角 \theta / deg');
    title(['俯仰响应 - ', scenario.name], 'Interpreter','none');
    legend(cnControllerLabels(controllers), 'Location','best');
    grid on;
    saveas(gcf, fullfile('results', ['fig_pitch_response_', scenario.name, '.png']));

    %% ========== 8. 绘图：控制力矩 ==========
    figure; hold on;
    for c = 1:length(controllers)
        ctrlName = controllers{c};
        plot(t, simResults.(ctrlName).u_total, 'LineWidth', 1.5);
    end
    yline(params.tauMax, '--');
    yline(-params.tauMax, '--');
    xlabel('时间 / s');
    ylabel('控制力矩 u_y / N*m');
    title(['控制力矩 - ', scenario.name], 'Interpreter','none');
    legend([cnControllerLabels(controllers), {'+限幅','-限幅'}], 'Location','best');
    grid on;
    saveas(gcf, fullfile('results', ['fig_control_torque_', scenario.name, '.png']));

    %% ========== 9. 绘图：扰动与前馈 ==========
    figure;
    plot(t, simResults.PID_FF.d_plant, 'LineWidth', 1.5); hold on;
    plot(t, simResults.PID_FF.d_model, 'LineWidth', 1.5);
    plot(t, simResults.PID_FF.u_ff, 'LineWidth', 1.5);
    xlabel('时间 / s');
    ylabel('力矩 / N*m');
    title(['扰动与前馈 - ', scenario.name], 'Interpreter','none');
    legend('真实扰动','模型扰动','前馈力矩','Location','best');
    grid on;
    saveas(gcf, fullfile('results', ['fig_disturbance_ff_', scenario.name, '.png']));

    %% ========== 10. 绘图：ESO 估计 ==========
    %% ========== 10. 绘图：ESO 残余扰动估计 ==========
    figure;
    plot(t, simResults.PID_FF_ESO.d_res_true, 'LineWidth', 1.5); hold on;
    plot(t, simResults.PID_FF_ESO.d_eso_residual_est, 'LineWidth', 1.5);
    plot(t, simResults.PID_FF_ESO.u_eso, 'LineWidth', 1.5);
    
    xlabel('时间 / s');
    ylabel('力矩 / N*m');
    title(['ESO残余扰动估计 - ', scenario.name], 'Interpreter','none');
    legend('真实残余扰动', ...
           'ESO估计残余扰动', ...
           'ESO补偿力矩', ...
           'Location','best');
    grid on;
    
    saveas(gcf, fullfile('results', ['fig_eso_residual_estimate_', scenario.name, '.png']));
    %% ========== 11. 保存该场景时序数据 ==========
    for c = 1:length(controllers)
        ctrlName = controllers{c};
        R = simResults.(ctrlName);

        Tout = table(t(:), ...
            R.q1_deg(:), R.q2_deg(:), ...
            R.theta_deg(:), R.omega_deg_s(:), ...
            R.d_plant(:), R.d_model(:), ...
            R.d_res_true(:), R.d_eso_residual_est(:), ...
            R.u_pid(:), R.u_ff(:), R.u_eso(:), R.u_total(:), ...
            'VariableNames', {'time_s','q1_deg','q2_deg', ...
                              'theta_deg','omega_deg_s', ...
                              'd_plant_Nm','d_model_Nm', ...
                              'd_res_true_Nm','d_eso_residual_est_Nm', ...
                              'u_pid_Nm','u_ff_Nm','u_eso_Nm','u_total_Nm'});

        outName = fullfile('results', ...
            ['timeseries_', scenario.name, '_', ctrlName, '.csv']);

        writetable(Tout, outName);
    end
end

%% ========== 12. 保存指标总表 ==========
MetricsTable = cell2table(allMetrics, ...
    'VariableNames', {'Scenario','Controller', ...
                      'PeakThetaDeg','RMSThetaDeg','IAE_DegSec', ...
                      'MaxAbsU_Nm','SatRatio','Judgement'});

metricFile = fullfile('results','attitude_ablation_metrics.csv');
writetable(MetricsTable, metricFile);

fprintf('\n\n===== 所有场景指标汇总 =====\n');
disp(MetricsTable);

fprintf('\n指标表已保存：%s\n', metricFile);
fprintf('所有图像和时序数据已保存到 results 文件夹。\n');

%% ============================================================
%  本地函数 1：平滑轨迹
% ============================================================
function q = smoothStepTrajectory(t, t0, t1, qStart, qEnd)

    if t <= t0
        q = qStart;
    elseif t >= t1
        q = qEnd;
    else
        s = (t - t0) / (t1 - t0);
        sSmooth = 3*s^2 - 2*s^3;
        q = qStart + (qEnd - qStart) * sSmooth;
    end
end

%% ============================================================
%  本地函数 2：主仿真函数
% ============================================================
function result = simulatePitchAblation(ctrlName, params, traj, t, tauY_fun, tau_y_zero, scenario)

    N = length(t);
    dt = params.dt;

    theta = 0;       % rad
    omega = 0;       % rad/s
    integ = 0;       % rad*s

    % ESO states
    z1 = 0;
    z2 = 0;
    z3 = 0;          % total acceleration disturbance estimate, rad/s^2

    theta_hist = zeros(1,N);
    omega_hist = zeros(1,N);

    d_plant_hist = zeros(1,N);
    d_model_hist = zeros(1,N);
    d_res_true_hist = zeros(1,N);

    u_pid_hist = zeros(1,N);
    u_ff_hist = zeros(1,N);
    u_eso_hist = zeros(1,N);
    u_total_hist = zeros(1,N);

    satFlag = zeros(1,N);

    thetaRef = 0;
    omegaRef = 0;

    for k = 1:N

        q1 = traj.q1_deg(k);
        q2 = traj.q2_deg(k);

        tau_y_nominal = tauY_fun(q1, q2);
        d_nominal = tau_y_nominal - tau_y_zero;

        % plant 真实扰动
        d_plant = scenario.plantScale * d_nominal;

        % 外部脉冲扰动
        if t(k) >= scenario.pulseStart && t(k) <= scenario.pulseEnd
            d_plant = d_plant + scenario.pulseAmp;
        end

        % 前馈模型扰动
        d_model = scenario.modelScale * d_nominal;

        % PID
        e = thetaRef - theta;
        eDot = omegaRef - omega;

        integ = integ + e * dt;
        integ = max(min(integ, params.intLimit), -params.intLimit);

        u_pid = params.Kp * e + params.Ki * integ + params.Kd * eDot;

        % Feedforward
        useFF  = strcmp(ctrlName, 'PID_FF') || strcmp(ctrlName, 'PID_FF_ESO');
        useESO = strcmp(ctrlName, 'PID_ESO') || strcmp(ctrlName, 'PID_FF_ESO');
        
        if useFF
            u_ff = -d_model;
        else
            u_ff = 0;
        end
        
        if useESO
            u_eso = -params.Jy * z3;
        else
            u_eso = 0;
        end

        % Feedforward 后的真实残余扰动
        % 因为 u_ff = -d_model，所以：
        % d_res_true = d_plant + u_ff = d_plant - d_model
        if strcmp(ctrlName, 'PID_ESO')
            d_res_true = d_plant - params.damping * omega;
        else
            d_res_true = d_plant + u_ff - params.damping * omega;
        end

        u_unsat = u_pid + u_ff + u_eso;

        % Saturation
        u_total = max(min(u_unsat, params.tauMax), -params.tauMax);

        if abs(u_total - u_unsat) > 1e-9
            satFlag(k) = 1;
        end

        % Plant dynamics
        % Jy*theta_ddot = u_total + d_plant - damping*omega
        thetaDDot = (u_total + d_plant - params.damping * omega) / params.Jy;

        omega = omega + thetaDDot * dt;
        theta = theta + omega * dt;

        % ESO update
        if useESO
            y = theta;
            eso_e = z1 - y;
        
            if strcmp(ctrlName, 'PID_ESO')
                % ESO estimates total disturbance after PID input.
                u_for_eso = u_pid + u_eso;
            elseif strcmp(ctrlName, 'PID_FF_ESO')
                % Residual ESO: feedforward is not treated as known ESO input.
                % The observer estimates only the residual after FF compensation.
                u_for_eso = u_pid + u_eso;
            end
        
            z1_dot = z2 - params.beta1 * eso_e;
            z2_dot = z3 + params.b0 * u_for_eso - params.beta2 * eso_e;
            z3_dot = -params.beta3 * eso_e;
        
            z1 = z1 + z1_dot * dt;
            z2 = z2 + z2_dot * dt;
            z3 = z3 + z3_dot * dt;
        end

        theta_hist(k) = theta;
        omega_hist(k) = omega;

        d_plant_hist(k) = d_plant;
        d_model_hist(k) = d_model;

        % 新增：保存真实残余扰动
        d_res_true_hist(k) = d_res_true;
        
        % 新增：保存 ESO 对残余扰动的估计值
        % z3 是加速度扰动估计，乘 Jy 后变成力矩扰动估计
        d_eso_residual_est_hist(k) = params.Jy * z3;

        u_pid_hist(k) = u_pid;
        u_ff_hist(k) = u_ff;
        u_eso_hist(k) = u_eso;
        u_total_hist(k) = u_total;
    end

    theta_deg = rad2deg(theta_hist);
    omega_deg_s = rad2deg(omega_hist);

    metrics.peakThetaDeg = max(abs(theta_deg));
    metrics.rmsThetaDeg = sqrt(mean(theta_deg.^2));
    metrics.iaeDegSec = trapz(t, abs(theta_deg));
    metrics.maxAbsU = max(abs(u_total_hist));
    metrics.satRatio = mean(satFlag);
    metrics.judgement = classifyPitchPerformance(metrics, sim_thresholds());

    % 这里只画的是 ESO 补偿力矩，不是扰动本身
    d_eso_torque = u_eso_hist;

    result.q1_deg = traj.q1_deg;
    result.q2_deg = traj.q2_deg;
    result.theta_deg = theta_deg;
    result.omega_deg_s = omega_deg_s;

    result.d_plant = d_plant_hist;
    result.d_model = d_model_hist;

    % 新增输出
    result.d_res_true = d_res_true_hist;
    result.d_eso_residual_est = d_eso_residual_est_hist;

    result.u_pid = u_pid_hist;
    result.u_ff = u_ff_hist;
    result.u_eso = u_eso_hist;
    result.u_total = u_total_hist;

    % u_eso_hist 本身就是 ESO 补偿力矩
    result.d_eso_torque = u_eso_hist;

    result.metrics = metrics;
end

function labels = cnControllerLabels(names)
% Convert internal controller identifiers to Chinese display labels for figures.
    labels = cell(size(names));
    for ii = 1:numel(names)
        labels{ii} = cnControllerLabel(names{ii});
    end
end

function label = cnControllerLabel(name)
% Convert one internal controller identifier to a Chinese display label.
    name = char(name);
    switch name
        case 'PID'
            label = 'PID';
        case 'PID_FF'
            label = 'PID+前馈';
        case 'PID_ESO'
            label = 'PID+ESO';
        case 'PID_FF_ESO'
            label = 'PID+前馈+ESO';
        otherwise
            label = strrep(name, '_', '+');
    end
end

