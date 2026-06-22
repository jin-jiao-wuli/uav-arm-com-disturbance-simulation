clear; clc; close all;

%% ============================================================
%  实验 4：慢速/快速机械臂运动边界分析
%
%  目的：
%  1. 分析机械臂运动速度升高时，动态残余扰动 d_dyn 相对于
%     准静态重心扰动 d_qs 的占比。
%  2. 判断准静态重心前馈 PID+FF 在不同速度下的适用边界。
%  3. 判断 residual ESO 是否能扩展机械臂运动速度边界。
%
%  依赖文件：
%  1. urdf/uav_arm_clean.urdf
%  2. results/com_workspace_scan_with_base.csv
%
%  输出：
%  1. results/speed_boundary_disturbance_metrics.csv
%  2. results/speed_boundary_control_metrics.csv
%  3. 多张扰动、姿态响应和性能曲线图
% ============================================================

%% ========== 1. 路径检查 ==========
urdfFile = fullfile(pwd, 'urdf', 'uav_arm_clean.urdf');
mapFile  = fullfile(pwd, 'results', 'com_workspace_scan_with_base.csv');

if ~isfile(urdfFile)
    error('找不到 URDF 文件：%s', urdfFile);
end

if ~isfile(mapFile)
    error('找不到质心映射结果文件：%s。请先运行第一个实验。', mapFile);
end

if ~exist('results', 'dir')
    mkdir('results');
end

%% ========== 2. 导入 URDF ==========
robot = importrobot(urdfFile);
robot.DataFormat = 'row';

qHome = homeConfiguration(robot);

fprintf('\nURDF 导入成功。\n');
fprintf('BaseName = %s\n', robot.BaseName);
fprintf('Bodies 数量 = %d\n', numel(robot.Bodies));
fprintf('homeConfiguration 长度 = %d\n', length(qHome));

%% ========== 3. 读取机械臂 body 参数 ==========
bodyData = struct([]);
m_arm = 0;

fprintf('\n===== 运动机械臂 link 参数 =====\n');

for i = 1:numel(robot.Bodies)
    body = robot.Bodies{i};

    bodyData(i).name = body.Name;
    bodyData(i).mass = body.Mass;
    bodyData(i).com_local = body.CenterOfMass;

    m_arm = m_arm + body.Mass;

    fprintf('%2d  %-25s  mass = %.6f kg, CoM = [%.6f %.6f %.6f] m\n', ...
        i, body.Name, body.Mass, ...
        body.CenterOfMass(1), body.CenterOfMass(2), body.CenterOfMass(3));
end

fprintf('\n运动机械臂质量 m_arm = %.6f kg\n', m_arm);

%% ========== 4. 读取准静态扰动力矩映射 ==========
Tmap = readtable(mapFile);

tauY_fun = scatteredInterpolant( ...
    Tmap.q1_deg, Tmap.q2_deg, Tmap.tau_y_Nm, ...
    'linear', 'nearest');

tau_y_zero = tauY_fun(0, 0);
tau_y_90_0 = tauY_fun(90, 0);
delta_tau_y_90_0 = tau_y_90_0 - tau_y_zero;

fprintf('\n===== 准静态扰动力矩映射 =====\n');
fprintf('tau_y_zero = %.6f N*m\n', tau_y_zero);
fprintf('tau_y_90_0 = %.6f N*m\n', tau_y_90_0);
fprintf('delta_tau_y_90_0 = %.6f N*m\n', delta_tau_y_90_0);

%% ========== 5. 冻结最小俯仰通道控制参数 ==========
params.Jy = 0.09;          % kg*m^2，临时俯仰惯量
params.tauMax = 3.0;       % N*m，俯仰控制力矩限幅
params.dt = 0.002;         % s，500 Hz
params.damping = 0.02;     % N*m*s/rad，简化阻尼

% PID 参数，与第三个实验一致
wn = 6.0;
zeta = 0.9;
params.Kp = params.Jy * wn^2;
params.Kd = 2 * zeta * params.Jy * wn;
params.Ki = 1.2;
params.intLimit = 0.8;

% ESO 参数
params.b0 = 1 / params.Jy;
params.eso_w = 24.0;
params.beta1 = 3 * params.eso_w;
params.beta2 = 3 * params.eso_w^2;
params.beta3 = params.eso_w^3;

% 动态扰动比例系数
% 1.0 表示直接采用 link 质心加速度反作用力矩。
% 若后续发现低阶模型低估真实动态耦合，可在敏感性分析中改变此值。
params.dynamicScale = 1.0;

fprintf('\n===== 冻结的控制与动力学参数 =====\n');
fprintf('Jy = %.4f kg*m^2\n', params.Jy);
fprintf('tauMax = %.3f N*m\n', params.tauMax);
fprintf('dt = %.4f s\n', params.dt);
fprintf('Kp = %.4f, Ki = %.4f, Kd = %.4f\n', params.Kp, params.Ki, params.Kd);
fprintf('ESO bandwidth = %.2f rad/s\n', params.eso_w);
fprintf('dynamicScale = %.2f\n', params.dynamicScale);

%% ========== 6. 实验速度组 ==========
speedList = [10, 30, 60, 90, 120];     % deg/s，平均展开速度

q1Start = 0;
q1End = 90;
q2Fixed = 0;
q3Fixed = 0;

tStart = 1.0;        % s，机械臂开始运动时间
settleTime = 3.0;    % s，运动结束后保持时间

controllers = {'PID', 'PID_FF', 'PID_ESO', 'PID_FF_ESO'};
th = sim_thresholds();

%% ========== 7. 初始化结果表 ==========
distRows = {};
ctrlRows = {};

allSpeed = [];
allLambdaRMS = [];
allLambdaPeak = [];

peakMat = zeros(length(speedList), length(controllers));
rmsMat  = zeros(length(speedList), length(controllers));

%% ========== 8. 主循环：不同机械臂速度 ==========
for si = 1:length(speedList)

    speedDegS = speedList(si);
    Tmove = (q1End - q1Start) / speedDegS;
    Tend = tStart + Tmove + settleTime;

    t = 0:params.dt:Tend;

    fprintf('\n\n====================================================\n');
    fprintf('速度组：%.1f deg/s, Tmove = %.3f s, Tend = %.3f s\n', ...
        speedDegS, Tmove, Tend);
    fprintf('====================================================\n');

    %% 8.1 生成五次多项式 J1 轨迹
    traj = generateJ1QuinticTrajectory(t, tStart, Tmove, ...
        q1Start, q1End, q2Fixed, q3Fixed);

    %% 8.2 计算准静态扰动和动态扰动
    disturbance = computeSpeedDisturbances( ...
        robot, qHome, bodyData, traj, t, ...
        tauY_fun, tau_y_zero, params);

    %% 8.3 计算扰动指标
    distMetric = computeDisturbanceMetrics(disturbance);

    modelRegime = classifyModelRegime(distMetric.lambda_rms);

    fprintf('\n===== 扰动指标 =====\n');
    fprintf('max |d_qs|   = %.6f N*m\n', distMetric.max_abs_d_qs);
    fprintf('RMS d_qs     = %.6f N*m\n', distMetric.rms_d_qs);
    fprintf('max |d_dyn|  = %.6f N*m\n', distMetric.max_abs_d_dyn);
    fprintf('RMS d_dyn    = %.6f N*m\n', distMetric.rms_d_dyn);
    fprintf('lambda_peak  = %.4f\n', distMetric.lambda_peak);
    fprintf('lambda_rms   = %.4f\n', distMetric.lambda_rms);
    fprintf('模型判断      = %s\n', modelRegime);

    allSpeed(end+1,1) = speedDegS;
    allLambdaRMS(end+1,1) = distMetric.lambda_rms;
    allLambdaPeak(end+1,1) = distMetric.lambda_peak;

    distRows(end+1,:) = { ...
        speedDegS, Tmove, Tend, ...
        max(abs(traj.q1_dot_deg_s)), max(abs(traj.q1_ddot_deg_s2)), ...
        distMetric.max_abs_d_qs, distMetric.rms_d_qs, ...
        distMetric.max_abs_d_dyn, distMetric.rms_d_dyn, ...
        distMetric.lambda_peak, distMetric.lambda_rms, ...
        modelRegime};

    %% 8.4 三种控制器消融
    simResults = struct();

    for ci = 1:length(controllers)

        ctrlName = controllers{ci};

        result = simulatePitchSpeedBoundary(ctrlName, params, traj, t, disturbance);

        simResults.(ctrlName) = result;

        peakMat(si,ci) = result.metrics.peakThetaDeg;
        rmsMat(si,ci)  = result.metrics.rmsThetaDeg;

        controlJudgement = classifyPitchPerformance(result.metrics, th);

        fprintf('\n[%s] %.1f deg/s\n', ctrlName, speedDegS);
        fprintf('Peak |theta| = %.4f deg\n', result.metrics.peakThetaDeg);
        fprintf('RMS theta    = %.4f deg\n', result.metrics.rmsThetaDeg);
        fprintf('IAE          = %.4f deg*s\n', result.metrics.iaeDegSec);
        fprintf('Max |u|      = %.4f N*m\n', result.metrics.maxAbsU);
        fprintf('Sat ratio    = %.2f %%\n', result.metrics.satRatio*100);
        fprintf('控制判断      = %s\n', controlJudgement);

        ctrlRows(end+1,:) = { ...
            speedDegS, Tmove, Tend, ctrlName, ...
            result.metrics.peakThetaDeg, ...
            result.metrics.rmsThetaDeg, ...
            result.metrics.iaeDegSec, ...
            result.metrics.maxAbsU, ...
            result.metrics.satRatio, ...
            controlJudgement};
    end

    %% 8.5 保存该速度组的时序数据
    for ci = 1:length(controllers)
        ctrlName = controllers{ci};
        R = simResults.(ctrlName);

        Tout = table(t(:), ...
            traj.q1_deg(:), traj.q1_dot_deg_s(:), traj.q1_ddot_deg_s2(:), ...
            disturbance.d_qs(:), disturbance.d_dyn(:), disturbance.d_plant(:), ...
            R.theta_deg(:), R.omega_deg_s(:), ...
            R.d_res_true(:), R.d_eso_residual_est(:), ...
            R.u_pid(:), R.u_ff(:), R.u_eso(:), R.u_total(:), ...
            'VariableNames', {'time_s', ...
                              'q1_deg','q1_dot_deg_s','q1_ddot_deg_s2', ...
                              'd_qs_Nm','d_dyn_Nm','d_plant_Nm', ...
                              'theta_deg','omega_deg_s', ...
                              'd_res_true_Nm','d_eso_residual_est_Nm', ...
                              'u_pid_Nm','u_ff_Nm','u_eso_Nm','u_total_Nm'});

        outTs = fullfile('results', ...
            sprintf('speed_timeseries_%03d_%s.csv', round(speedDegS), ctrlName));

        writetable(Tout, outTs);
    end

    %% 8.6 每个速度组画扰动图
    figure;
    plot(t, disturbance.d_qs, 'LineWidth', 1.5); hold on;
    plot(t, disturbance.d_dyn, 'LineWidth', 1.5);
    plot(t, disturbance.d_plant, 'LineWidth', 1.5);
    xlabel('时间 / s');
    ylabel('力矩 / N*m');
    title(sprintf('扰动分量，速度 = %.0f deg/s', speedDegS));
    legend('准静态扰动 d_{qs}', ...
           '动态残余扰动 d_{dyn}', ...
           '真实扰动 d_{plant}', ...
           'Location','best');
    grid on;

    saveas(gcf, fullfile('results', ...
        sprintf('fig_speed_%03d_disturbance_components.png', round(speedDegS))));

    %% 8.7 每个速度组画姿态响应图
    figure; hold on;
    for ci = 1:length(controllers)
        ctrlName = controllers{ci};
        plot(t, simResults.(ctrlName).theta_deg, 'LineWidth', 1.5);
    end
    xlabel('时间 / s');
    ylabel('俯仰角 \theta / deg');
    title(sprintf('俯仰响应，速度 = %.0f deg/s', speedDegS));
    legend(cnControllerLabels(controllers), 'Location','best');
    grid on;

    saveas(gcf, fullfile('results', ...
        sprintf('fig_speed_%03d_pitch_response.png', round(speedDegS))));

    %% 8.8 每个速度组画 ESO 残余估计图
    R = simResults.PID_FF_ESO;

    figure;
    plot(t, R.d_res_true, 'LineWidth', 1.5); hold on;
    plot(t, R.d_eso_residual_est, 'LineWidth', 1.5);
    plot(t, R.u_eso, 'LineWidth', 1.5);
    xlabel('时间 / s');
    ylabel('力矩 / N*m');
    title(sprintf('残余扰动估计，速度 = %.0f deg/s', speedDegS));
    legend('真实残余扰动', ...
           'ESO估计残余扰动', ...
           'ESO补偿力矩', ...
           'Location','best');
    grid on;

    saveas(gcf, fullfile('results', ...
        sprintf('fig_speed_%03d_eso_residual_estimate.png', round(speedDegS))));
end

%% ========== 9. 保存扰动指标表 ==========
DistTable = cell2table(distRows, ...
    'VariableNames', {'SpeedDegS','Tmove_s','Tend_s', ...
                      'MaxQdotDegS','MaxQddotDegS2', ...
                      'MaxAbsDqs_Nm','RMSDqs_Nm', ...
                      'MaxAbsDdyn_Nm','RMSDdyn_Nm', ...
                      'LambdaPeak','LambdaRMS','ModelRegime'});

distFile = fullfile('results','speed_boundary_disturbance_metrics.csv');
writetable(DistTable, distFile);

fprintf('\n\n===== 不同速度下的扰动指标汇总 =====\n');
disp(DistTable);

fprintf('扰动指标表已保存：%s\n', distFile);

%% ========== 10. 保存控制性能表 ==========
CtrlTable = cell2table(ctrlRows, ...
    'VariableNames', {'SpeedDegS','Tmove_s','Tend_s','Controller', ...
                      'PeakThetaDeg','RMSThetaDeg','IAE_DegSec', ...
                      'MaxAbsU_Nm','SatRatio','ControlJudgement'});

ctrlFile = fullfile('results','speed_boundary_control_metrics.csv');
writetable(CtrlTable, ctrlFile);

ThresholdTable = table( ...
    th.good.peakDeg, th.good.rmsDeg, th.good.iaeDegSec, th.good.satRatio, ...
    th.accept.peakDeg, th.accept.rmsDeg, th.accept.iaeDegSec, th.accept.satRatio, ...
    th.invalid.satRatio, ...
    'VariableNames', {'GoodPeakDeg','GoodRMSDeg','GoodIAE','GoodSatRatio', ...
                      'AcceptPeakDeg','AcceptRMSDeg','AcceptIAE','AcceptSatRatio', ...
                      'InvalidSatRatio'});
writetable(ThresholdTable, fullfile('results','simulation_thresholds.csv'));

fprintf('\n===== 不同速度下的控制性能汇总 =====\n');
disp(CtrlTable);

fprintf('控制性能表已保存：%s\n', ctrlFile);

%% ========== 11. 汇总图：lambda 随速度变化 ==========
figure;
plot(allSpeed, allLambdaRMS, '-o', 'LineWidth', 1.5); hold on;
plot(allSpeed, allLambdaPeak, '-s', 'LineWidth', 1.5);
yline(0.2, '--', '\lambda = 0.2');
yline(0.5, '--', '\lambda = 0.5');
xlabel('J1平均速度 / deg/s');
ylabel('动态扰动比例');
title('动态扰动比例随机械臂速度变化');
legend('\lambda_{rms}','\lambda_{peak}','Location','best');
grid on;
saveas(gcf, fullfile('results','fig_speed_lambda_ratio.png'));

%% ========== 12. 汇总图：Peak 误差随速度变化 ==========
figure; hold on;
for ci = 1:length(controllers)
    plot(speedList, peakMat(:,ci), '-o', 'LineWidth', 1.5);
end
yline(th.good.peakDeg, '--', '优良边界');
yline(th.accept.peakDeg, '--', '可接受边界');
xlabel('J1平均速度 / deg/s');
ylabel('俯仰角峰值误差 / deg');
title('俯仰角峰值误差随机械臂速度变化');
legend(cnControllerLabels(controllers), 'Location','best');
grid on;
saveas(gcf, fullfile('results','fig_speed_peak_error.png'));

%% ========== 13. 汇总图：RMS 误差随速度变化 ==========
figure; hold on;
for ci = 1:length(controllers)
    plot(speedList, rmsMat(:,ci), '-o', 'LineWidth', 1.5);
end
yline(th.good.rmsDeg, '--', '优良边界');
yline(th.accept.rmsDeg, '--', '可接受边界');
xlabel('J1平均速度 / deg/s');
ylabel('俯仰角RMS误差 / deg');
title('俯仰角RMS误差随机械臂速度变化');
legend(cnControllerLabels(controllers), 'Location','best');
grid on;
saveas(gcf, fullfile('results','fig_speed_rms_error.png'));

fprintf('\n所有结果、图像和 CSV 已保存到 results 文件夹。\n');

%% ============================================================
%  本地函数 1：生成 J1 五次多项式轨迹
% ============================================================
function traj = generateJ1QuinticTrajectory(t, tStart, Tmove, qStart, qEnd, q2Fixed, q3Fixed)

    N = length(t);
    q1 = zeros(1,N);

    for k = 1:N
        if t(k) <= tStart
            q1(k) = qStart;
        elseif t(k) >= tStart + Tmove
            q1(k) = qEnd;
        else
            s = (t(k) - tStart) / Tmove;
            s5 = 10*s^3 - 15*s^4 + 6*s^5;
            q1(k) = qStart + (qEnd - qStart) * s5;
        end
    end

    dt = t(2) - t(1);

    q1_dot = gradient(q1, dt);
    q1_ddot = gradient(q1_dot, dt);

    traj.q1_deg = q1;
    traj.q2_deg = q2Fixed * ones(1,N);
    traj.q3_deg = q3Fixed * ones(1,N);

    traj.q1_dot_deg_s = q1_dot;
    traj.q1_ddot_deg_s2 = q1_ddot;
end

%% ============================================================
%  本地函数 2：计算准静态扰动和动态残余扰动
% ============================================================
function disturbance = computeSpeedDisturbances(robot, qHome, bodyData, traj, t, tauY_fun, tau_y_zero, params)

    N = length(t);
    dt = t(2) - t(1);
    nBodies = length(bodyData);

    idxJ1 = 1;
    idxJ2 = 2;
    idxJ3 = 3;

    linkCom = zeros(N, nBodies, 3);

    d_qs = zeros(1,N);

    %% 1. 逐时刻计算 link 质心位置和准静态扰动
    for k = 1:N

        q = qHome;
        q(idxJ1) = deg2rad(traj.q1_deg(k));
        q(idxJ2) = deg2rad(traj.q2_deg(k));
        q(idxJ3) = deg2rad(traj.q3_deg(k));

        % 准静态增量重力扰动力矩
        tau_y = tauY_fun(traj.q1_deg(k), traj.q2_deg(k));
        d_qs(k) = tau_y - tau_y_zero;

        % 各运动 link 质心在 base_link 坐标系下的位置
        for b = 1:nBodies
            T = getTransform(robot, q, bodyData(b).name);
            pLocal = [bodyData(b).com_local(:); 1];
            pBase = T * pLocal;
            linkCom(k,b,:) = pBase(1:3);
        end
    end

    %% 2. 对各 link 质心做二阶数值微分，得到加速度
    linkAcc = zeros(N, nBodies, 3);

    for b = 1:nBodies
        for dim = 1:3
            r = squeeze(linkCom(:,b,dim));
            v = gradient(r, dt);
            a = gradient(v, dt);
            linkAcc(:,b,dim) = a;
        end
    end

    %% 3. 根据达朗贝尔反作用力计算动态扰动力矩
    d_dyn = zeros(1,N);

    for k = 1:N
        tau_dyn_vec = [0, 0, 0];

        for b = 1:nBodies
            r_b = squeeze(linkCom(k,b,:))';
            a_b = squeeze(linkAcc(k,b,:))';

            F_dyn = -bodyData(b).mass * a_b;

            tau_dyn_vec = tau_dyn_vec + cross(r_b, F_dyn);
        end

        d_dyn(k) = params.dynamicScale * tau_dyn_vec(2);
    end

    %% 4. plant 总扰动
    d_plant = d_qs + d_dyn;

    disturbance.d_qs = d_qs;
    disturbance.d_dyn = d_dyn;
    disturbance.d_plant = d_plant;
    disturbance.linkCom = linkCom;
    disturbance.linkAcc = linkAcc;
end

%% ============================================================
%  本地函数 3：计算扰动占比指标
% ============================================================
function metric = computeDisturbanceMetrics(disturbance)

    epsSmall = 1e-9;

    d_qs = disturbance.d_qs;
    d_dyn = disturbance.d_dyn;

    metric.max_abs_d_qs = max(abs(d_qs));
    metric.rms_d_qs = sqrt(mean(d_qs.^2));

    metric.max_abs_d_dyn = max(abs(d_dyn));
    metric.rms_d_dyn = sqrt(mean(d_dyn.^2));

    metric.lambda_peak = metric.max_abs_d_dyn / (metric.max_abs_d_qs + epsSmall);
    metric.lambda_rms  = metric.rms_d_dyn / (metric.rms_d_qs + epsSmall);
end

%% ============================================================
%  本地函数 4：最小俯仰通道仿真
% ============================================================
function result = simulatePitchSpeedBoundary(ctrlName, params, traj, t, disturbance)

    N = length(t);
    dt = params.dt;

    theta = 0;      % rad
    omega = 0;      % rad/s
    integ = 0;      % rad*s

    % ESO states
    z1 = 0;
    z2 = 0;
    z3 = 0;

    theta_hist = zeros(1,N);
    omega_hist = zeros(1,N);

    d_res_true_hist = zeros(1,N);
    d_eso_residual_est_hist = zeros(1,N);

    u_pid_hist = zeros(1,N);
    u_ff_hist = zeros(1,N);
    u_eso_hist = zeros(1,N);
    u_total_hist = zeros(1,N);

    satFlag = zeros(1,N);

    thetaRef = 0;
    omegaRef = 0;

    for k = 1:N

        d_plant = disturbance.d_plant(k);
        d_model = disturbance.d_qs(k);

        %% PID
        e = thetaRef - theta;
        eDot = omegaRef - omega;

        integ = integ + e * dt;
        integ = max(min(integ, params.intLimit), -params.intLimit);

        u_pid = params.Kp * e + params.Ki * integ + params.Kd * eDot;

        %% Feedforward and ESO compensation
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

        %% Control saturation
        u_unsat = u_pid + u_ff + u_eso;
        u_total = max(min(u_unsat, params.tauMax), -params.tauMax);

        if abs(u_total - u_unsat) > 1e-9
            satFlag(k) = 1;
        end

        %% Plant dynamics
        thetaDDot = (u_total + d_plant - params.damping * omega) / params.Jy;

        omega = omega + thetaDDot * dt;
        theta = theta + omega * dt;

        %% ESO update
        if useESO
            y = theta;
            eso_e = z1 - y;

            % residual ESO:
            % 前馈 u_ff 不进入 ESO 的已知输入。
            % ESO 估计的是 feedforward 后的残余扰动。
            u_for_eso = u_pid + u_eso;

            z1_dot = z2 - params.beta1 * eso_e;
            z2_dot = z3 + params.b0 * u_for_eso - params.beta2 * eso_e;
            z3_dot = -params.beta3 * eso_e;

            z1 = z1 + z1_dot * dt;
            z2 = z2 + z2_dot * dt;
            z3 = z3 + z3_dot * dt;
        end

        %% 真实 residual disturbance
        % 对 residual ESO 来说，前馈之后的真实残余扰动为：
        % d_res = d_plant + u_ff - damping*omega
        % 其中 damping 项也属于 ESO 眼中的未建模项。
        if strcmp(ctrlName, 'PID_ESO')
            d_res_true = d_plant - params.damping * omega;
        else
            d_res_true = d_plant + u_ff - params.damping * omega;
        end

        theta_hist(k) = theta;
        omega_hist(k) = omega;

        d_res_true_hist(k) = d_res_true;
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

    result.q1_deg = traj.q1_deg;
    result.q2_deg = traj.q2_deg;

    result.theta_deg = theta_deg;
    result.omega_deg_s = omega_deg_s;

    result.d_res_true = d_res_true_hist;
    result.d_eso_residual_est = d_eso_residual_est_hist;

    result.u_pid = u_pid_hist;
    result.u_ff = u_ff_hist;
    result.u_eso = u_eso_hist;
    result.u_total = u_total_hist;

    result.metrics = metrics;
end

%% ============================================================
%  本地函数 5：模型边界分类
% ============================================================
function regime = classifyModelRegime(lambda_rms)

    if lambda_rms < 0.2
        regime = 'quasi_static_dominant';
    elseif lambda_rms < 0.5
        regime = 'dynamic_non_negligible';
    else
        regime = 'quasi_static_insufficient';
    end
end

%% ============================================================
%  本地函数 6：控制性能分类
% ============================================================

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

