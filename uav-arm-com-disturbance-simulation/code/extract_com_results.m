clear; clc; close all;

%% 读取扫描结果
csvFile = fullfile('results','com_workspace_scan_with_base.csv');

if ~isfile(csvFile)
    error('找不到 CSV 文件，请先运行 02_com_workspace_scan_with_base.m');
end

T = readtable(csvFile);

%% 提取 J2 = 0, J3 = 0 下的 J1 展开结果
selectedAngles = [0 30 60 90];

T_j1_key = T(ismember(T.q1_deg, selectedAngles) & ...
             T.q2_deg == 0 & ...
             T.q3_deg == 0, ...
             {'q1_deg','q2_deg','q3_deg', ...
              'x_cg_m','y_cg_m','z_cg_m', ...
              'tau_x_Nm','tau_y_Nm','tau_z_Nm'});

disp('===== J1 展开典型姿态结果 =====');
disp(T_j1_key);

%% 保存为单独表格
outFile = fullfile('results','table_j1_deployment_key_points.csv');
writetable(T_j1_key, outFile);

fprintf('\n典型姿态表格已保存：%s\n', outFile);

%% 输出全工作空间极值
fprintf('\n===== 全工作空间极值 =====\n');

fprintf('x_cg min = %.6f m\n', min(T.x_cg_m));
fprintf('x_cg max = %.6f m\n', max(T.x_cg_m));

fprintf('y_cg min = %.6f m\n', min(T.y_cg_m));
fprintf('y_cg max = %.6f m\n', max(T.y_cg_m));

fprintf('z_cg min = %.6f m\n', min(T.z_cg_m));
fprintf('z_cg max = %.6f m\n', max(T.z_cg_m));

fprintf('tau_x min = %.6f N*m\n', min(T.tau_x_Nm));
fprintf('tau_x max = %.6f N*m\n', max(T.tau_x_Nm));

fprintf('tau_y min = %.6f N*m\n', min(T.tau_y_Nm));
fprintf('tau_y max = %.6f N*m\n', max(T.tau_y_Nm));

fprintf('tau_z min = %.6f N*m\n', min(T.tau_z_Nm));
fprintf('tau_z max = %.6f N*m\n', max(T.tau_z_Nm));