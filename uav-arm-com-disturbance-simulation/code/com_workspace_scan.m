clear; clc; close all;

%% ============================================================
%  质心映射全工作空间扫描 - 修正版
%  修正点：
%  MATLAB importrobot 不把 root link base_link 计入 robot.Bodies
%  因此需要手动读取 base_link 的 inertial mass 和 origin xyz
% ============================================================

%% ========== 1. 路径与模型导入 ==========
urdfFile = fullfile(pwd, 'urdf', 'uav_arm_clean.urdf');

if ~isfile(urdfFile)
    error('找不到 URDF 文件，请检查路径和文件名：%s', urdfFile);
end

robot = importrobot(urdfFile);
robot.DataFormat = 'row';

fprintf('\nURDF 导入成功。\n');
fprintf('BaseName = %s\n', robot.BaseName);
fprintf('Bodies 数量 = %d\n', numel(robot.Bodies));

%% ========== 2. 读取 base_link 质量和质心 ==========
baseLinkName = 'base_link';

[m_base, r_base] = readLinkInertialFromURDF(urdfFile, baseLinkName);

fprintf('\n===== base_link inertial 参数 =====\n');
fprintf('m_base = %.6f kg\n', m_base);
fprintf('r_base = [%.6f, %.6f, %.6f] m\n', r_base(1), r_base(2), r_base(3));

%% ========== 3. 统计机械臂质量 ==========
m_arm = 0;

fprintf('\n===== MATLAB 读取到的运动机械臂 body 质量 =====\n');
for i = 1:numel(robot.Bodies)
    body = robot.Bodies{i};
    fprintf('%2d  %-25s  mass = %.6f kg\n', i, body.Name, body.Mass);
    m_arm = m_arm + body.Mass;
end

M_total = m_base + m_arm;

fprintf('\n运动机械臂质量 m_arm = %.6f kg\n', m_arm);
fprintf('整机总质量 M_total = %.6f kg\n', M_total);

M_expected = 4.06482;
fprintf('论文期望整机质量 M_expected = %.6f kg\n', M_expected);
fprintf('质量误差 = %.6f kg\n', M_total - M_expected);

if abs(M_total - M_expected) > 0.01
    warning('整机总质量与论文参数仍有差异，请检查 URDF 中 base_link 质量是否正确。');
end

%% ========== 4. 基本参数 ==========
g = 9.80665;

% 根据你论文当前约定，机体系 z 轴向下时：
gVec = [0, 0, g];

% 如果后续确认 URDF / 飞控坐标 z 轴向上，再改成：
% gVec = [0, 0, -g];

%% ========== 5. 关节索引 ==========
% 根据你刚才输出，顺序是正确的：
% q(1) = joint1_shoulder_pitch
% q(2) = joint2_elbow_pitch
% q(3) = joint3_wrist_compliance

idxJ1 = 1;
idxJ2 = 2;
idxJ3 = 3;

qHome = homeConfiguration(robot);

fprintf('\nhomeConfiguration 长度 = %d\n', length(qHome));
fprintf('qHome = ');
disp(qHome);

%% ========== 6. 零位整机质心核对 ==========
q0 = qHome;

r_arm_0 = centerOfMass(robot, q0);

r_total_0 = (m_base * r_base + m_arm * r_arm_0) / M_total;

tau_total_0 = cross(r_total_0, M_total * gVec);

fprintf('\n===== 零位质心核对 =====\n');
fprintf('机械臂质心 r_arm_0   = [%.6f, %.6f, %.6f] m\n', ...
    r_arm_0(1), r_arm_0(2), r_arm_0(3));
fprintf('整机质心 r_total_0  = [%.6f, %.6f, %.6f] m\n', ...
    r_total_0(1), r_total_0(2), r_total_0(3));
fprintf('零位重力扰动力矩 tau = [%.6f, %.6f, %.6f] N*m\n', ...
    tau_total_0(1), tau_total_0(2), tau_total_0(3));

%% ========== 7. 扫描范围 ==========
q1_deg_list = 0:5:90;
q2_deg_list = -45:5:45;
q3_deg = 0;

n1 = length(q1_deg_list);
n2 = length(q2_deg_list);

Xcg = zeros(n1, n2);
Ycg = zeros(n1, n2);
Zcg = zeros(n1, n2);

Xarm = zeros(n1, n2);
Yarm = zeros(n1, n2);
Zarm = zeros(n1, n2);

TauX = zeros(n1, n2);
TauY = zeros(n1, n2);
TauZ = zeros(n1, n2);

%% ========== 8. 开始扫描 ==========
for i = 1:n1
    for j = 1:n2

        q = qHome;

        q(idxJ1) = deg2rad(q1_deg_list(i));
        q(idxJ2) = deg2rad(q2_deg_list(j));
        q(idxJ3) = deg2rad(q3_deg);

        % MATLAB 计算的是运动机械臂质心
        r_arm = centerOfMass(robot, q);

        % 手动并入 base_link，得到整机质心
        r_total = (m_base * r_base + m_arm * r_arm) / M_total;

        % 整机重力
        Fg_total = M_total * gVec;

        % 整机重力扰动力矩
        tau_total = cross(r_total, Fg_total);

        Xarm(i,j) = r_arm(1);
        Yarm(i,j) = r_arm(2);
        Zarm(i,j) = r_arm(3);

        Xcg(i,j) = r_total(1);
        Ycg(i,j) = r_total(2);
        Zcg(i,j) = r_total(3);

        TauX(i,j) = tau_total(1);
        TauY(i,j) = tau_total(2);
        TauZ(i,j) = tau_total(3);
    end
end

fprintf('\n扫描完成。\n');

%% ========== 9. 输出关键数值 ==========
fprintf('\n===== 整机质心范围 =====\n');
fprintf('x_cg: min = %.6f m, max = %.6f m\n', min(Xcg(:)), max(Xcg(:)));
fprintf('y_cg: min = %.6f m, max = %.6f m\n', min(Ycg(:)), max(Ycg(:)));
fprintf('z_cg: min = %.6f m, max = %.6f m\n', min(Zcg(:)), max(Zcg(:)));

fprintf('\n===== 整机重力扰动力矩范围 =====\n');
fprintf('TauX: min = %.6f N*m, max = %.6f N*m\n', min(TauX(:)), max(TauX(:)));
fprintf('TauY: min = %.6f N*m, max = %.6f N*m\n', min(TauY(:)), max(TauY(:)));
fprintf('TauZ: min = %.6f N*m, max = %.6f N*m\n', min(TauZ(:)), max(TauZ(:)));

%% ========== 10. 保存 CSV 结果 ==========
if ~exist('results', 'dir')
    mkdir('results');
end

rows = n1 * n2;

q1_col = zeros(rows,1);
q2_col = zeros(rows,1);
q3_col = zeros(rows,1);

xarm_col = zeros(rows,1);
yarm_col = zeros(rows,1);
zarm_col = zeros(rows,1);

xcg_col = zeros(rows,1);
ycg_col = zeros(rows,1);
zcg_col = zeros(rows,1);

taux_col = zeros(rows,1);
tauy_col = zeros(rows,1);
tauz_col = zeros(rows,1);

k = 0;
for i = 1:n1
    for j = 1:n2
        k = k + 1;

        q1_col(k) = q1_deg_list(i);
        q2_col(k) = q2_deg_list(j);
        q3_col(k) = q3_deg;

        xarm_col(k) = Xarm(i,j);
        yarm_col(k) = Yarm(i,j);
        zarm_col(k) = Zarm(i,j);

        xcg_col(k) = Xcg(i,j);
        ycg_col(k) = Ycg(i,j);
        zcg_col(k) = Zcg(i,j);

        taux_col(k) = TauX(i,j);
        tauy_col(k) = TauY(i,j);
        tauz_col(k) = TauZ(i,j);
    end
end

T = table(q1_col, q2_col, q3_col, ...
          xarm_col, yarm_col, zarm_col, ...
          xcg_col, ycg_col, zcg_col, ...
          taux_col, tauy_col, tauz_col, ...
          'VariableNames', {'q1_deg','q2_deg','q3_deg', ...
                            'x_arm_m','y_arm_m','z_arm_m', ...
                            'x_cg_m','y_cg_m','z_cg_m', ...
                            'tau_x_Nm','tau_y_Nm','tau_z_Nm'});

csvFile = fullfile('results', 'com_workspace_scan_with_base.csv');
writetable(T, csvFile);

fprintf('\nCSV 已保存：%s\n', csvFile);

%% ========== 11. 画图：整机 x_cg 热力图 ==========
figure;
imagesc(q2_deg_list, q1_deg_list, Xcg);
set(gca, 'YDir', 'normal');
colorbar;
xlabel('J2关节角 / deg');
ylabel('J1 angle / deg');
title('整机 x_{cg} 工作空间映射');
grid on;
saveas(gcf, fullfile('results', 'fig_total_xcg_heatmap.png'));

%% ========== 12. 画图：整机 TauY 热力图 ==========
figure;
imagesc(q2_deg_list, q1_deg_list, TauY);
set(gca, 'YDir', 'normal');
colorbar;
xlabel('J2关节角 / deg');
ylabel('J1 angle / deg');
title('整机 \tau_y 工作空间映射');
grid on;
saveas(gcf, fullfile('results', 'fig_total_tauy_heatmap.png'));

%% ========== 13. 画图：J2 = 0 时，J1 展开曲线 ==========
[~, idx_q2_zero] = min(abs(q2_deg_list - 0));

figure;
plot(q1_deg_list, Xcg(:, idx_q2_zero), '-o', 'LineWidth', 1.5);
xlabel('J1关节角 / deg');
ylabel('整机 x_{cg} / m');
title('J1展开过程中的整机 x_{cg}，J2 = 0 deg');
grid on;
saveas(gcf, fullfile('results', 'fig_total_j1_xcg_curve.png'));

figure;
plot(q1_deg_list, TauY(:, idx_q2_zero), '-o', 'LineWidth', 1.5);
xlabel('J1关节角 / deg');
ylabel('整机 \tau_y / N*m');
title('J1展开过程中的整机 \tau_y，J2 = 0 deg');
grid on;
saveas(gcf, fullfile('results', 'fig_total_j1_tauy_curve.png'));

%% ========== 14. 输出 J1 = 90, J2 = 0 的关键点 ==========
T_check = T(T.q1_deg == 90 & T.q2_deg == 0, :);

fprintf('\n===== 关键点：J1 = 90 deg, J2 = 0 deg =====\n');
disp(T_check);

ParamTable = table( ...
    M_total, m_base, m_arm, ...
    r_base(1), r_base(2), r_base(3), ...
    min(q1_deg_list), max(q1_deg_list), ...
    min(q2_deg_list), max(q2_deg_list), ...
    q3_deg, ...
    'VariableNames', {'M_total_kg','m_base_kg','m_arm_kg', ...
                      'r_base_x_m','r_base_y_m','r_base_z_m', ...
                      'q1_min_deg','q1_max_deg', ...
                      'q2_min_deg','q2_max_deg','q3_fixed_deg'});

writetable(ParamTable, fullfile('results','com_workspace_parameters.csv'));


fprintf('\n所有结果已保存到 results 文件夹。\n');

%% ============================================================
%  本脚本用到的本地函数
% ============================================================

function [massValue, comXYZ] = readLinkInertialFromURDF(urdfFile, linkName)

    xDoc = xmlread(urdfFile);
    linkNodes = xDoc.getElementsByTagName('link');

    massValue = [];
    comXYZ = [];

    for i = 0:linkNodes.getLength-1
        linkNode = linkNodes.item(i);

        if linkNode.hasAttribute('name')
            name = char(linkNode.getAttribute('name'));

            if strcmp(name, linkName)

                inertialNodes = linkNode.getElementsByTagName('inertial');
                if inertialNodes.getLength == 0
                    error('link %s 没有 inertial 标签。', linkName);
                end

                inertialNode = inertialNodes.item(0);

                massNodes = inertialNode.getElementsByTagName('mass');
                if massNodes.getLength == 0
                    error('link %s 的 inertial 中没有 mass 标签。', linkName);
                end

                massNode = massNodes.item(0);
                massValue = str2double(char(massNode.getAttribute('value')));

                originNodes = inertialNode.getElementsByTagName('origin');

                if originNodes.getLength == 0
                    comXYZ = [0, 0, 0];
                else
                    originNode = originNodes.item(0);

                    if originNode.hasAttribute('xyz')
                        xyzStr = char(originNode.getAttribute('xyz'));
                        comXYZ = sscanf(xyzStr, '%f %f %f')';
                    else
                        comXYZ = [0, 0, 0];
                    end
                end

                return;
            end
        end
    end

    error('没有在 URDF 中找到 link：%s', linkName);
end
