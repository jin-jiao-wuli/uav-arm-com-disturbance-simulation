clear; clc; close all;

%% ============================================================
%  实验 2：J1/J2 扭簧被动卸载仿真
%
%  目标：
%  1. 计算 J1/J2 在工作区内的静态重力保持力矩
%  2. 用线性扭簧模型拟合保持力矩
%  3. 计算残余力矩、峰值卸载率、RMS 卸载率、反向增载比例
%
%  注意：
%  base_link 不参与关节重力保持力矩计算，因为它不随 J1/J2 运动。
% ============================================================

%% ========== 1. 路径与 URDF 导入 ==========
urdfFile = fullfile(pwd, 'urdf', 'uav_arm_clean.urdf');

if ~isfile(urdfFile)
    error('找不到 URDF 文件，请检查路径和文件名：%s', urdfFile);
end

robot = importrobot(urdfFile);
robot.DataFormat = 'row';

fprintf('\nURDF 导入成功。\n');
fprintf('BaseName = %s\n', robot.BaseName);
fprintf('Bodies 数量 = %d\n', numel(robot.Bodies));

%% ========== 2. 统计运动机械臂质量 ==========
m_arm = 0;
for i = 1:numel(robot.Bodies)
    m_arm = m_arm + robot.Bodies{i}.Mass;
end

fprintf('\n运动机械臂质量 m_arm = %.6f kg\n', m_arm);

%% ========== 3. 基本参数 ==========
g = 9.80665;

% 与第一个实验保持一致：机体系 z 轴向下
gVec = [0, 0, g];

% 数值微分步长
h = 1e-5;

%% ========== 4. 关节索引 ==========
% 根据你的 check_urdf_import.m 输出：
% q(1) = joint1_shoulder_pitch
% q(2) = joint2_elbow_pitch
% q(3) = joint3_wrist_compliance

idxJ1 = 1;
idxJ2 = 2;
idxJ3 = 3;

qHome = homeConfiguration(robot);

%% ========== 5. 定义工作区 ==========
q1_deg_list = 20:5:80;
q2_deg_list = -30:5:30;
q3_deg = 0;

n1 = length(q1_deg_list);
n2 = length(q2_deg_list);

TauG_J1 = zeros(n1, n2);
TauG_J2 = zeros(n1, n2);
TauG_J3 = zeros(n1, n2);

%% ========== 6. 扫描并计算重力保持力矩 ==========
for i = 1:n1
    for j = 1:n2

        q = qHome;

        q(idxJ1) = deg2rad(q1_deg_list(i));
        q(idxJ2) = deg2rad(q2_deg_list(j));
        q(idxJ3) = deg2rad(q3_deg);

        tau_hold = computeGravityHoldTorqueFD(robot, q, m_arm, gVec, h);

        TauG_J1(i,j) = tau_hold(idxJ1);
        TauG_J2(i,j) = tau_hold(idxJ2);
        TauG_J3(i,j) = tau_hold(idxJ3);
    end
end

fprintf('\n关节重力保持力矩扫描完成。\n');

%% ========== 7. 组装拟合数据 ==========
% 扭簧模型：
% tau_s1 = a1*q1 + b1
% tau_s2 = a2*q2 + b2
%
% 这里 q 使用弧度，tau 使用 N*m，所以 a 的单位是 N*m/rad。

Q1 = zeros(n1*n2,1);
Q2 = zeros(n1*n2,1);

Y1 = zeros(n1*n2,1);
Y2 = zeros(n1*n2,1);

krow = 0;
for i = 1:n1
    for j = 1:n2
        krow = krow + 1;

        Q1(krow) = deg2rad(q1_deg_list(i));
        Q2(krow) = deg2rad(q2_deg_list(j));

        Y1(krow) = TauG_J1(i,j);
        Y2(krow) = TauG_J2(i,j);
    end
end

%% ========== 8. 最小二乘拟合线性扭簧 ==========
% J1: tau_s1 = a1*q1 + b1
A1 = [Q1, ones(size(Q1))];
p1 = A1 \ Y1;
a1 = p1(1);
b1 = p1(2);

% J2: tau_s2 = a2*q2 + b2
A2 = [Q2, ones(size(Q2))];
p2 = A2 \ Y2;
a2 = p2(1);
b2 = p2(2);

% 换算为 sigma*k*(q - q0)
k1_abs = abs(a1);
sigma1 = sign(a1);
q01 = -b1 / a1;

k2_abs = abs(a2);
sigma2 = sign(a2);
q02 = -b2 / a2;

fprintf('\n===== 线性扭簧拟合结果 =====\n');
fprintf('J1: tau_s = a1*q1 + b1\n');
fprintf('    a1 = %.6f N*m/rad, b1 = %.6f N*m\n', a1, b1);
fprintf('    等效刚度 k1 = %.6f N*m/rad\n', k1_abs);
fprintf('    安装方向 sigma1 = %+d\n', sigma1);
fprintf('    等效预紧角 q01 = %.6f rad = %.3f deg\n', q01, rad2deg(q01));

fprintf('\nJ2: tau_s = a2*q2 + b2\n');
fprintf('    a2 = %.6f N*m/rad, b2 = %.6f N*m\n', a2, b2);
fprintf('    等效刚度 k2 = %.6f N*m/rad\n', k2_abs);
fprintf('    安装方向 sigma2 = %+d\n', sigma2);
fprintf('    等效预紧角 q02 = %.6f rad = %.3f deg\n', q02, rad2deg(q02));

%% ========== 9. 计算扭簧补偿力矩和残余力矩 ==========
TauS_J1 = zeros(n1, n2);
TauS_J2 = zeros(n1, n2);

TauRes_J1 = zeros(n1, n2);
TauRes_J2 = zeros(n1, n2);

for i = 1:n1
    for j = 1:n2

        q1 = deg2rad(q1_deg_list(i));
        q2 = deg2rad(q2_deg_list(j));

        TauS_J1(i,j) = a1*q1 + b1;
        TauS_J2(i,j) = a2*q2 + b2;

        TauRes_J1(i,j) = TauG_J1(i,j) - TauS_J1(i,j);
        TauRes_J2(i,j) = TauG_J2(i,j) - TauS_J2(i,j);
    end
end

%% ========== 10. 计算卸载指标 ==========
metrics_J1 = computeUnloadMetrics(TauG_J1, TauRes_J1);
metrics_J2 = computeUnloadMetrics(TauG_J2, TauRes_J2);

fprintf('\n===== J1 卸载指标 =====\n');
fprintf('峰值卸载率 eta_peak = %.2f %%\n', metrics_J1.eta_peak * 100);
fprintf('RMS 卸载率 eta_rms  = %.2f %%\n', metrics_J1.eta_rms  * 100);
fprintf('反向增载比例 rho_reverse = %.2f %%\n', metrics_J1.rho_reverse * 100);
fprintf('最大原始保持力矩 = %.6f N*m\n', metrics_J1.max_original);
fprintf('最大残余力矩     = %.6f N*m\n', metrics_J1.max_residual);
fprintf('RMS 原始保持力矩 = %.6f N*m\n', metrics_J1.rms_original);
fprintf('RMS 残余力矩     = %.6f N*m\n', metrics_J1.rms_residual);

fprintf('\n===== J2 卸载指标 =====\n');
fprintf('峰值卸载率 eta_peak = %.2f %%\n', metrics_J2.eta_peak * 100);
fprintf('RMS 卸载率 eta_rms  = %.2f %%\n', metrics_J2.eta_rms  * 100);
fprintf('反向增载比例 rho_reverse = %.2f %%\n', metrics_J2.rho_reverse * 100);
fprintf('最大原始保持力矩 = %.6f N*m\n', metrics_J2.max_original);
fprintf('最大残余力矩     = %.6f N*m\n', metrics_J2.max_residual);
fprintf('RMS 原始保持力矩 = %.6f N*m\n', metrics_J2.rms_original);
fprintf('RMS 残余力矩     = %.6f N*m\n', metrics_J2.rms_residual);

%% ========== 11. 保存结果 ==========
if ~exist('results', 'dir')
    mkdir('results');
end

rows = n1*n2;

q1_col = zeros(rows,1);
q2_col = zeros(rows,1);
q3_col = zeros(rows,1);

tau_g_j1_col = zeros(rows,1);
tau_s_j1_col = zeros(rows,1);
tau_res_j1_col = zeros(rows,1);

tau_g_j2_col = zeros(rows,1);
tau_s_j2_col = zeros(rows,1);
tau_res_j2_col = zeros(rows,1);

r = 0;
for i = 1:n1
    for j = 1:n2
        r = r + 1;

        q1_col(r) = q1_deg_list(i);
        q2_col(r) = q2_deg_list(j);
        q3_col(r) = q3_deg;

        tau_g_j1_col(r) = TauG_J1(i,j);
        tau_s_j1_col(r) = TauS_J1(i,j);
        tau_res_j1_col(r) = TauRes_J1(i,j);

        tau_g_j2_col(r) = TauG_J2(i,j);
        tau_s_j2_col(r) = TauS_J2(i,j);
        tau_res_j2_col(r) = TauRes_J2(i,j);
    end
end

T = table(q1_col, q2_col, q3_col, ...
          tau_g_j1_col, tau_s_j1_col, tau_res_j1_col, ...
          tau_g_j2_col, tau_s_j2_col, tau_res_j2_col, ...
          'VariableNames', {'q1_deg','q2_deg','q3_deg', ...
                            'tau_g_j1_Nm','tau_s_j1_Nm','tau_res_j1_Nm', ...
                            'tau_g_j2_Nm','tau_s_j2_Nm','tau_res_j2_Nm'});

outCsv = fullfile('results','spring_unloading_workspace.csv');
writetable(T, outCsv);

fprintf('\nCSV 已保存：%s\n', outCsv);

%% 保存指标表
MetricName = {'eta_peak'; 'eta_rms'; 'rho_reverse'; ...
              'max_original'; 'max_residual'; ...
              'rms_original'; 'rms_residual'};

J1 = [metrics_J1.eta_peak; metrics_J1.eta_rms; metrics_J1.rho_reverse; ...
      metrics_J1.max_original; metrics_J1.max_residual; ...
      metrics_J1.rms_original; metrics_J1.rms_residual];

J2 = [metrics_J2.eta_peak; metrics_J2.eta_rms; metrics_J2.rho_reverse; ...
      metrics_J2.max_original; metrics_J2.max_residual; ...
      metrics_J2.rms_original; metrics_J2.rms_residual];

Tmetric = table(MetricName, J1, J2);

metricCsv = fullfile('results','spring_unloading_metrics.csv');
writetable(Tmetric, metricCsv);

fprintf('指标表已保存：%s\n', metricCsv);

%% 保存扭簧参数表
Joint = {'J1'; 'J2'};
a_Nm_per_rad = [a1; a2];
b_Nm = [b1; b2];
k_abs_Nm_per_rad = [k1_abs; k2_abs];
sigma = [sigma1; sigma2];
q0_rad = [q01; q02];
q0_deg = [rad2deg(q01); rad2deg(q02)];

Tspring = table(Joint, a_Nm_per_rad, b_Nm, ...
                k_abs_Nm_per_rad, sigma, q0_rad, q0_deg);

springParamCsv = fullfile('results','spring_fitted_parameters.csv');
writetable(Tspring, springParamCsv);

fprintf('扭簧参数表已保存：%s\n', springParamCsv);

%% ========== 12. 画图：J1, q2=0 曲线 ==========
[~, idx_q2_zero] = min(abs(q2_deg_list - 0));

figure;
plot(q1_deg_list, TauG_J1(:,idx_q2_zero), '-o', 'LineWidth', 1.5); hold on;
plot(q1_deg_list, TauS_J1(:,idx_q2_zero), '-s', 'LineWidth', 1.5);
plot(q1_deg_list, TauRes_J1(:,idx_q2_zero), '-^', 'LineWidth', 1.5);
xlabel('J1关节角 / deg');
ylabel('力矩 / N*m');
title('J1重力力矩、弹簧补偿力矩与残余力矩，J2 = 0 deg');
legend('重力保持力矩','弹簧补偿力矩','残余力矩', ...
       'Location','best');
grid on;
saveas(gcf, fullfile('results','fig_j1_spring_unloading_curve.png'));

%% ========== 13. 画图：J2, q1=60 曲线 ==========
[~, idx_q1_60] = min(abs(q1_deg_list - 60));

figure;
plot(q2_deg_list, TauG_J2(idx_q1_60,:), '-o', 'LineWidth', 1.5); hold on;
plot(q2_deg_list, TauS_J2(idx_q1_60,:), '-s', 'LineWidth', 1.5);
plot(q2_deg_list, TauRes_J2(idx_q1_60,:), '-^', 'LineWidth', 1.5);
xlabel('J2关节角 / deg');
ylabel('力矩 / N*m');
title('J2重力力矩、弹簧补偿力矩与残余力矩，J1 = 60 deg');
legend('重力保持力矩','弹簧补偿力矩','残余力矩', ...
       'Location','best');
grid on;
saveas(gcf, fullfile('results','fig_j2_spring_unloading_curve.png'));

%% ========== 14. 画图：J1 残余力矩热力图 ==========
figure;
imagesc(q2_deg_list, q1_deg_list, TauRes_J1);
set(gca, 'YDir', 'normal');
colorbar;
xlabel('J2关节角 / deg');
ylabel('J1 angle / deg');
title('弹簧补偿后J1残余力矩映射');
grid on;
saveas(gcf, fullfile('results','fig_j1_residual_torque_heatmap.png'));

%% ========== 15. 画图：J2 残余力矩热力图 ==========
figure;
imagesc(q2_deg_list, q1_deg_list, TauRes_J2);
set(gca, 'YDir', 'normal');
colorbar;
xlabel('J2关节角 / deg');
ylabel('J1 angle / deg');
title('弹簧补偿后J2残余力矩映射');
grid on;
saveas(gcf, fullfile('results','fig_j2_residual_torque_heatmap.png'));

fprintf('\n所有图像已保存到 results 文件夹。\n');

%% ============================================================
%  本地函数 1：用势能数值微分计算静态保持力矩
% ============================================================
function tau_hold = computeGravityHoldTorqueFD(robot, q, m_arm, gVec, h)

    n = length(q);
    tau_hold = zeros(1,n);

    for k = 1:n
        q_plus = q;
        q_minus = q;

        q_plus(k) = q_plus(k) + h;
        q_minus(k) = q_minus(k) - h;

        U_plus = computePotentialEnergy(robot, q_plus, m_arm, gVec);
        U_minus = computePotentialEnergy(robot, q_minus, m_arm, gVec);

        % holding torque = dU/dq
        tau_hold(k) = (U_plus - U_minus) / (2*h);
    end
end

%% ============================================================
%  本地函数 2：机械臂重力势能
% ============================================================
function U = computePotentialEnergy(robot, q, m_arm, gVec)

    r_arm = centerOfMass(robot, q);

    % 重力势能：U = - m * gVec dot r
    U = -m_arm * dot(gVec, r_arm);
end

%% ============================================================
%  本地函数 3：卸载指标
% ============================================================
function metrics = computeUnloadMetrics(TauG, TauRes)

    originalAbs = abs(TauG(:));
    residualAbs = abs(TauRes(:));

    metrics.max_original = max(originalAbs);
    metrics.max_residual = max(residualAbs);

    metrics.rms_original = sqrt(mean(TauG(:).^2));
    metrics.rms_residual = sqrt(mean(TauRes(:).^2));

    metrics.eta_peak = 1 - metrics.max_residual / metrics.max_original;
    metrics.eta_rms = 1 - metrics.rms_residual / metrics.rms_original;

    metrics.rho_reverse = mean(residualAbs > originalAbs);
end