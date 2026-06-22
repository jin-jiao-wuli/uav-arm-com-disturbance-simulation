clear; clc; close all;

%% ========== 1. 设置 URDF 路径 ==========
urdfFile = fullfile(pwd, 'urdf', 'uav_arm_clean.urdf');

if ~isfile(urdfFile)
    error('找不到 URDF 文件，请检查路径和文件名：%s', urdfFile);
end

%% ========== 2. 导入机器人模型 ==========
robot = importrobot(urdfFile);
robot.DataFormat = 'row';

fprintf('\nURDF 导入成功。\n');
fprintf('机器人 base 名称：%s\n', robot.BaseName);
fprintf('机器人 body 数量：%d\n\n', numel(robot.Bodies));

%% ========== 3. 显示模型结构 ==========
disp('===== robot 结构 =====');
showdetails(robot);

%% ========== 4. 统计 MATLAB 读取到的质量 ==========
totalMass = 0;

fprintf('\n===== 各 body 质量 =====\n');
for i = 1:numel(robot.Bodies)
    body = robot.Bodies{i};
    fprintf('%2d  %-25s  mass = %.6f kg\n', i, body.Name, body.Mass);
    totalMass = totalMass + body.Mass;
end

fprintf('\nMATLAB 读取到的总质量 = %.6f kg\n', totalMass);

%% ========== 5. 显示非 fixed 关节顺序 ==========
fprintf('\n===== 非 fixed 关节顺序 =====\n');

jointCounter = 0;
for i = 1:numel(robot.Bodies)
    body = robot.Bodies{i};
    joint = body.Joint;

    if ~strcmp(joint.Type, 'fixed')
        jointCounter = jointCounter + 1;

        fprintf('q(%d): joint = %-20s body = %-25s type = %-10s axis = [%.2f %.2f %.2f]\n', ...
            jointCounter, joint.Name, body.Name, joint.Type, ...
            joint.JointAxis(1), joint.JointAxis(2), joint.JointAxis(3));
    end
end

%% ========== 6. 显示零位构型 ==========
q0 = homeConfiguration(robot);

fprintf('\n零位构型 q0 = \n');
disp(q0);

%% ========== 7. 计算零位质心 ==========
com0 = centerOfMass(robot, q0);

fprintf('零位质心 centerOfMass = [%.6f, %.6f, %.6f] m\n', ...
    com0(1), com0(2), com0(3));

%% ========== 8. 显示机器人模型 ==========
figure;
show(robot, q0, 'Frames', 'on');
axis equal;
grid on;
title('导入的无人机机械臂URDF模型');
view(135, 20);