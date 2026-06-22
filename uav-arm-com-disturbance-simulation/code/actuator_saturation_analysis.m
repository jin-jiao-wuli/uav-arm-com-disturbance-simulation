clear; clc; close all;

%% ============================================================
%  实验 6：执行器饱和与姿态力矩裕度分析
%
%  机架：
%  X 型四旋翼
%
%  参数：
%  M = 4.06482 kg
%  L = 0.30 m，电机到机体中心的水平距离
%  TWR = [2.0, 2.5, 3.0]
%  f_min = 0.05 f_max
%
%  实验内容：
%  6A. 全工作空间准静态力矩裕度扫描
%  6B. 第四个实验速度轨迹下的动态控制分配饱和复核
%
%  依赖文件：
%  results/com_workspace_scan_with_base.csv
%
%  若要运行 6B，还需要第四个实验已生成：
%  results/speed_timeseries_030_PID_FF.csv
%  results/speed_timeseries_030_PID_FF_ESO.csv
%  ...
% ============================================================

%% ========== 1. 基本参数 ==========
M = 4.06482;                % kg
g = 9.80665;                % m/s^2

L = 0.30;                   % m，电机中心到机体中心水平距离
l_eff = L / sqrt(2);        % X 型布局在 roll/pitch 方向的有效力臂

TWR_list = [2.0, 2.5, 3.0];
fmin_ratio = 0.05;

F_hover = M * g;
f_hover = F_hover / 4;

fprintf('\n===== 执行器饱和分析参数 =====\n');
fprintf('Frame type: X quadrotor\n');
fprintf('M = %.6f kg\n', M);
fprintf('g = %.5f m/s^2\n', g);
fprintf('Hover total thrust M*g = %.6f N\n', F_hover);
fprintf('Hover thrust per motor = %.6f N\n', f_hover);
fprintf('Motor radius L = %.3f m\n', L);
fprintf('Effective roll/pitch arm L/sqrt(2) = %.6f m\n', l_eff);
fprintf('TWR list = ');
disp(TWR_list);
fprintf('f_min = %.2f f_max\n', fmin_ratio);

%% ========== 2. 读取工作空间质心扰动力矩结果 ==========
mapFile = fullfile('results', 'com_workspace_scan_with_base.csv');

if ~isfile(mapFile)
    error('找不到 %s，请先运行第一个实验。', mapFile);
end

Tmap = readtable(mapFile);

tau_y_zero = Tmap.tau_y_Nm(Tmap.q1_deg == 0 & Tmap.q2_deg == 0);

if isempty(tau_y_zero)
    error('在 CSV 中找不到 q1=0, q2=0 的零位结果。');
end

tau_y_zero = tau_y_zero(1);

fprintf('\n===== 工作空间扰动力矩读取成功 =====\n');
fprintf('tau_y_zero = %.6f N*m\n', tau_y_zero);
fprintf('tau_y min = %.6f N*m\n', min(Tmap.tau_y_Nm));
fprintf('tau_y max = %.6f N*m\n', max(Tmap.tau_y_Nm));

q1_list = unique(Tmap.q1_deg);
q2_list = unique(Tmap.q2_deg);

n1 = length(q1_list);
n2 = length(q2_list);

%% ========== 3. 实验 6A：全工作空间准静态执行器裕度扫描 ==========
staticPointRows = {};
staticSummaryRows = {};

for ti = 1:length(TWR_list)

    TWR = TWR_list(ti);

    actuator = getActuatorParams(M, g, L, TWR, fmin_ratio);

    fprintf('\n\n===== TWR = %.1f 执行器参数 =====\n', TWR);
    fprintf('f_max = %.6f N\n', actuator.fmax);
    fprintf('f_min = %.6f N\n', actuator.fmin);
    fprintf('tau_pitch_available = %.6f N*m\n', actuator.tauPitchMax);

    GammaMat = nan(n1, n2);
    UffMat = nan(n1, n2);
    CategoryMat = nan(n1, n2);

    safeCount = 0;
    usableCount = 0;
    riskyCount = 0;
    infeasibleCount = 0;

    for r = 1:height(Tmap)

        q1 = Tmap.q1_deg(r);
        q2 = Tmap.q2_deg(r);

        tau_y = Tmap.tau_y_Nm(r);

        % 零位增量前馈
        u_ff_y = -(tau_y - tau_y_zero);

        gamma = abs(u_ff_y) / actuator.tauPitchMax;

        [categoryName, categoryCode] = classifyGamma(gamma);

        if strcmp(categoryName, 'safe')
            safeCount = safeCount + 1;
        elseif strcmp(categoryName, 'usable')
            usableCount = usableCount + 1;
        elseif strcmp(categoryName, 'risky')
            riskyCount = riskyCount + 1;
        else
            infeasibleCount = infeasibleCount + 1;
        end

        i = find(q1_list == q1, 1);
        j = find(q2_list == q2, 1);

        GammaMat(i,j) = gamma;
        UffMat(i,j) = abs(u_ff_y);
        CategoryMat(i,j) = categoryCode;

        staticPointRows(end+1,:) = { ...
            TWR, actuator.fmax, actuator.fmin, actuator.tauPitchMax, ...
            q1, q2, tau_y, u_ff_y, abs(u_ff_y), gamma, categoryName};
    end

    totalPoints = height(Tmap);

    safeRatio = safeCount / totalPoints;
    usableRatio = usableCount / totalPoints;
    riskyRatio = riskyCount / totalPoints;
    infeasibleRatio = infeasibleCount / totalPoints;

    maxGamma = max(GammaMat(:));
    maxUff = max(UffMat(:));

    staticSummaryRows(end+1,:) = { ...
        TWR, actuator.fmax, actuator.fmin, actuator.tauPitchMax, ...
        maxUff, maxGamma, ...
        safeRatio, usableRatio, riskyRatio, infeasibleRatio};

    fprintf('max |u_FF_y| = %.6f N*m\n', maxUff);
    fprintf('max gamma = %.6f\n', maxGamma);
    fprintf('safe ratio = %.2f %%\n', 100*safeRatio);
    fprintf('usable ratio = %.2f %%\n', 100*usableRatio);
    fprintf('risky ratio = %.2f %%\n', 100*riskyRatio);
    fprintf('infeasible ratio = %.2f %%\n', 100*infeasibleRatio);

    %% 图 6A-1：|uFF| 热力图
    figure;
    imagesc(q2_list, q1_list, UffMat);
    set(gca, 'YDir', 'normal');
    colorbar;
    xlabel('J2关节角 / deg');
    ylabel('J1 angle / deg');
    title(sprintf('|u_{FF,y}| 工作空间映射，TWR = %.1f', TWR));
    grid on;
    saveas(gcf, fullfile('results', sprintf('fig_actuator_static_uff_TWR_%.1f.png', TWR)));

    %% 图 6A-2：gamma 热力图
    figure;
    imagesc(q2_list, q1_list, GammaMat);
    set(gca, 'YDir', 'normal');
    colorbar;
    xlabel('J2关节角 / deg');
    ylabel('J1 angle / deg');
    title(sprintf('俯仰力矩裕度比 \\gamma_y，TWR = %.1f', TWR));
    grid on;
    saveas(gcf, fullfile('results', sprintf('fig_actuator_static_gamma_TWR_%.1f.png', TWR)));

    %% 图 6A-3：分类图
    figure;
    imagesc(q2_list, q1_list, CategoryMat);
    set(gca, 'YDir', 'normal');
    colorbar;
    caxis([1 4]);
    xlabel('J2关节角 / deg');
    ylabel('J1 angle / deg');
    title(sprintf('工作空间可行性分类，TWR = %.1f', TWR));
    grid on;
    saveas(gcf, fullfile('results', sprintf('fig_actuator_static_category_TWR_%.1f.png', TWR)));
end

StaticPointTable = cell2table(staticPointRows, ...
    'VariableNames', {'TWR','fmax_N','fmin_N','TauPitchAvailable_Nm', ...
                      'q1_deg','q2_deg','tau_y_Nm', ...
                      'u_ff_y_Nm','abs_u_ff_y_Nm','GammaY','Category'});

StaticSummaryTable = cell2table(staticSummaryRows, ...
    'VariableNames', {'TWR','fmax_N','fmin_N','TauPitchAvailable_Nm', ...
                      'MaxAbsUFFY_Nm','MaxGammaY', ...
                      'SafeRatio','UsableRatio','RiskyRatio','InfeasibleRatio'});

staticPointFile = fullfile('results','actuator_static_workspace_points.csv');
staticSummaryFile = fullfile('results','actuator_static_workspace_summary.csv');

writetable(StaticPointTable, staticPointFile);
writetable(StaticSummaryTable, staticSummaryFile);

fprintf('\n\n===== 6A 全工作空间静态裕度汇总 =====\n');
disp(StaticSummaryTable);

fprintf('静态点表已保存：%s\n', staticPointFile);
fprintf('静态汇总表已保存：%s\n', staticSummaryFile);

%% 图 6A-4：不同 TWR 下工作空间比例
figure;
bar([StaticSummaryTable.SafeRatio, ...
     StaticSummaryTable.UsableRatio, ...
     StaticSummaryTable.RiskyRatio, ...
     StaticSummaryTable.InfeasibleRatio] * 100);
set(gca, 'XTickLabel', string(StaticSummaryTable.TWR));
xlabel('推重比 TWR');
ylabel('工作空间占比 / %');
title('不同TWR下的工作空间可行性占比');
legend('安全','可用','风险','不可行','Location','best');
grid on;
saveas(gcf, fullfile('results','fig_actuator_static_workspace_ratio.png'));

%% ========== 4. 实验 6B：动态轨迹控制分配饱和分析 ==========
speedList = [30, 60, 90, 120];
controllers = {'PID_FF', 'PID_ESO', 'PID_FF_ESO'};

dynamicRows = {};
missingFiles = {};

for ti = 1:length(TWR_list)

    TWR = TWR_list(ti);
    actuator = getActuatorParams(M, g, L, TWR, fmin_ratio);

    for si = 1:length(speedList)

        speedDegS = speedList(si);

        for ci = 1:length(controllers)

            ctrlName = controllers{ci};

            tsFile = fullfile('results', ...
                sprintf('speed_timeseries_%03d_%s.csv', round(speedDegS), ctrlName));

            if ~isfile(tsFile)
                missingFiles{end+1,1} = tsFile;
                continue;
            end

            Tts = readtable(tsFile);

            if ~ismember('u_total_Nm', Tts.Properties.VariableNames)
                warning('文件 %s 中没有 u_total_Nm 列，跳过。', tsFile);
                continue;
            end

            t = Tts.time_s;
            u_y = Tts.u_total_Nm;

            N = length(t);

            motorThrust = zeros(N,4);
            satFlag = zeros(N,1);
            marginNorm = zeros(N,1);
            gamma = zeros(N,1);

            for k = 1:N
                [f, sat, margin_k, gamma_k] = allocateXQuad( ...
                    F_hover, 0, u_y(k), actuator);

                motorThrust(k,:) = f;
                satFlag(k) = sat;
                marginNorm(k) = margin_k;
                gamma(k) = gamma_k;
            end

            maxMotorThrust = max(motorThrust(:));
            minMotorThrust = min(motorThrust(:));

            maxMotorUsage = maxMotorThrust / actuator.fmax;
            minMotorUsage = minMotorThrust / actuator.fmax;

            satRatio = mean(satFlag);
            minNormalizedMargin = min(marginNorm);
            maxGamma = max(gamma);
            maxAbsUY = max(abs(u_y));

            judgement = classifyDynamicActuatorResult(maxMotorUsage, satRatio, minNormalizedMargin);

            dynamicRows(end+1,:) = { ...
                TWR, speedDegS, ctrlName, ...
                actuator.fmax, actuator.fmin, actuator.tauPitchMax, ...
                maxAbsUY, maxGamma, ...
                maxMotorThrust, minMotorThrust, ...
                maxMotorUsage, minMotorUsage, ...
                minNormalizedMargin, satRatio, judgement};

            %% 保存每条动态轨迹的电机推力时序
            Tout = table(t(:), u_y(:), ...
                motorThrust(:,1), motorThrust(:,2), motorThrust(:,3), motorThrust(:,4), ...
                satFlag(:), marginNorm(:), gamma(:), ...
                'VariableNames', {'time_s','u_y_Nm', ...
                                  'f1_N','f2_N','f3_N','f4_N', ...
                                  'satFlag','normalizedMargin','gammaY'});

            outTs = fullfile('results', ...
                sprintf('actuator_dynamic_TWR_%.1f_%03d_%s.csv', ...
                TWR, round(speedDegS), ctrlName));

            writetable(Tout, outTs);

            %% 代表性图：90 和 120 deg/s 的电机推力时序
            if speedDegS == 90 || speedDegS == 120
                figure;
                plot(t, motorThrust(:,1), 'LineWidth', 1.2); hold on;
                plot(t, motorThrust(:,2), 'LineWidth', 1.2);
                plot(t, motorThrust(:,3), 'LineWidth', 1.2);
                plot(t, motorThrust(:,4), 'LineWidth', 1.2);
                yline(actuator.fmax, '--', '最大推力 f_{max}');
                yline(actuator.fmin, '--', '最小推力 f_{min}');
                yline(f_hover, ':', '悬停推力 f_{hover}');
                xlabel('时间 / s');
                ylabel('电机推力 / N');
                title(sprintf('电机推力，TWR = %.1f，速度 = %.0f deg/s，%s', ...
                    TWR, speedDegS, cnControllerLabel(ctrlName)), 'Interpreter','none');
                legend('f_1 左前','f_2 右前', ...
                       'f_3 右后','f_4 左后', ...
                       '最大推力 f_{max}','最小推力 f_{min}','悬停推力 f_{hover}', ...
                       'Location','best');
                grid on;

                saveas(gcf, fullfile('results', ...
                    sprintf('fig_actuator_motor_thrust_TWR_%.1f_%03d_%s.png', ...
                    TWR, round(speedDegS), ctrlName)));
            end
        end
    end
end

if ~isempty(missingFiles)
    fprintf('\n以下动态时序文件不存在，6B 中相应工况已跳过：\n');
    for i = 1:length(missingFiles)
        fprintf('%s\n', missingFiles{i});
    end
    fprintf('如果需要完整 6B，请先运行第四个实验 speed_boundary_analysis.m。\n');
end

if ~isempty(dynamicRows)

    DynamicSummaryTable = cell2table(dynamicRows, ...
        'VariableNames', {'TWR','SpeedDegS','Controller', ...
                          'fmax_N','fmin_N','TauPitchAvailable_Nm', ...
                          'MaxAbsUY_Nm','MaxGammaY', ...
                          'MaxMotorThrust_N','MinMotorThrust_N', ...
                          'MaxMotorUsage','MinMotorUsage', ...
                          'MinNormalizedMargin','SatRatio','Judgement'});

    dynamicSummaryFile = fullfile('results','actuator_dynamic_summary.csv');
    writetable(DynamicSummaryTable, dynamicSummaryFile);

    fprintf('\n\n===== 6B 动态轨迹执行器裕度汇总 =====\n');
    disp(DynamicSummaryTable);

    fprintf('动态轨迹汇总表已保存：%s\n', dynamicSummaryFile);

    %% 图 6B-1：不同速度下最大电机使用率
    for ti = 1:length(TWR_list)

        TWR = TWR_list(ti);

        figure; hold on;

        for ci = 1:length(controllers)

            ctrlName = controllers{ci};

            mask = DynamicSummaryTable.TWR == TWR & ...
                   strcmp(DynamicSummaryTable.Controller, ctrlName);

            sub = DynamicSummaryTable(mask,:);

            if isempty(sub)
                continue;
            end

            plot(sub.SpeedDegS, sub.MaxMotorUsage * 100, '-o', 'LineWidth', 1.5);
        end

        yline(80, '--', '80%');
        yline(95, '--', '95%');
        yline(100, '--', '100%');

        xlabel('J1平均速度 / deg/s');
        ylabel('最大电机使用率 / % f_{max}');
        title(sprintf('最大电机使用率随机械臂速度变化，TWR = %.1f', TWR));
        legend(cnControllerLabels(controllers), 'Location','best');
        grid on;

        saveas(gcf, fullfile('results', ...
            sprintf('fig_actuator_dynamic_max_usage_TWR_%.1f.png', TWR)));
    end

    %% 图 6B-2：不同速度下饱和比例
    for ti = 1:length(TWR_list)

        TWR = TWR_list(ti);

        figure; hold on;

        for ci = 1:length(controllers)

            ctrlName = controllers{ci};

            mask = DynamicSummaryTable.TWR == TWR & ...
                   strcmp(DynamicSummaryTable.Controller, ctrlName);

            sub = DynamicSummaryTable(mask,:);

            if isempty(sub)
                continue;
            end

            plot(sub.SpeedDegS, sub.SatRatio * 100, '-o', 'LineWidth', 1.5);
        end

        xlabel('J1平均速度 / deg/s');
        ylabel('饱和占比 / %');
        title(sprintf('电机饱和占比随机械臂速度变化，TWR = %.1f', TWR));
        legend(cnControllerLabels(controllers), 'Location','best');
        grid on;

        saveas(gcf, fullfile('results', ...
            sprintf('fig_actuator_dynamic_saturation_TWR_%.1f.png', TWR)));
    end

    %% 图 6B-3：不同速度下最小归一化裕度
    for ti = 1:length(TWR_list)

        TWR = TWR_list(ti);

        figure; hold on;

        for ci = 1:length(controllers)

            ctrlName = controllers{ci};

            mask = DynamicSummaryTable.TWR == TWR & ...
                   strcmp(DynamicSummaryTable.Controller, ctrlName);

            sub = DynamicSummaryTable(mask,:);

            if isempty(sub)
                continue;
            end

            plot(sub.SpeedDegS, sub.MinNormalizedMargin * 100, '-o', 'LineWidth', 1.5);
        end

        yline(20, '--', '20%裕度');
        yline(5, '--', '5%裕度');

        xlabel('J1平均速度 / deg/s');
        ylabel('最小归一化裕度 / %');
        title(sprintf('最小执行器裕度随机械臂速度变化，TWR = %.1f', TWR));
        legend(cnControllerLabels(controllers), 'Location','best');
        grid on;

        saveas(gcf, fullfile('results', ...
            sprintf('fig_actuator_dynamic_min_margin_TWR_%.1f.png', TWR)));
    end
else
    warning('未生成动态轨迹执行器裕度表。请检查第四个实验时序文件是否存在。');
end

fprintf('\n执行器饱和分析完成。所有结果已保存到 results 文件夹。\n');

%% ============================================================
%  本地函数 1：执行器参数
% ============================================================
function actuator = getActuatorParams(M, g, L, TWR, fmin_ratio)

    actuator.M = M;
    actuator.g = g;
    actuator.L = L;
    actuator.l_eff = L / sqrt(2);
    actuator.TWR = TWR;

    actuator.F_hover = M * g;
    actuator.f_hover = actuator.F_hover / 4;

    actuator.fmax = TWR * actuator.F_hover / 4;
    actuator.fmin = fmin_ratio * actuator.fmax;

    % 在总推力 F=Mg、纯俯仰力矩分配下：
    % f_front = f_hover + tau/(4*l_eff)
    % f_rear  = f_hover - tau/(4*l_eff)
    % 最大可用力矩受上推力裕度和下推力裕度共同限制。
    upMargin = actuator.fmax - actuator.f_hover;
    downMargin = actuator.f_hover - actuator.fmin;

    actuator.tauPitchMax = 4 * actuator.l_eff * min(upMargin, downMargin);
    actuator.tauRollMax  = actuator.tauPitchMax;
end

%% ============================================================
%  本地函数 2：X 型四旋翼控制分配
% ============================================================
function [f, satFlag, normalizedMargin, gammaY] = allocateXQuad(Fdes, tauXdes, tauYdes, actuator)

    l = actuator.l_eff;

    % 坐标约定：
    % x 前向，y 右向。
    % 电机编号：
    % 1 front-left
    % 2 front-right
    % 3 rear-right
    % 4 rear-left
    %
    % X 型位置：
    x = [ l,  l, -l, -l];
    y = [-l,  l,  l, -l];

    % 单电机向上推力 f_i 产生力矩：
    % tau_x = -sum(y_i f_i)
    % tau_y =  sum(x_i f_i)
    %
    % 忽略偏航力矩，只分配总推力、滚转、俯仰。
    A = [ones(1,4);
         -y;
          x];

    b = [Fdes; tauXdes; tauYdes];

    % 最小范数分配解
    f = (A' / (A*A')) * b;
    f = f(:)';

    satFlag = any(f < actuator.fmin) || any(f > actuator.fmax);

    lowerMargin = f - actuator.fmin;
    upperMargin = actuator.fmax - f;

    normalizedMargin = min([lowerMargin, upperMargin]) / ...
                       (actuator.fmax - actuator.fmin);

    gammaY = abs(tauYdes) / actuator.tauPitchMax;
end

%% ============================================================
%  本地函数 3：静态裕度分类
% ============================================================
function [categoryName, categoryCode] = classifyGamma(gamma)

    if gamma < 0.5
        categoryName = 'safe';
        categoryCode = 1;
    elseif gamma < 0.8
        categoryName = 'usable';
        categoryCode = 2;
    elseif gamma < 1.0
        categoryName = 'risky';
        categoryCode = 3;
    else
        categoryName = 'infeasible';
        categoryCode = 4;
    end
end

%% ============================================================
%  本地函数 4：动态执行器裕度分类
% ============================================================
function judgement = classifyDynamicActuatorResult(maxMotorUsage, satRatio, minNormalizedMargin)

    if satRatio > 0
        judgement = 'saturated';
    elseif maxMotorUsage < 0.80 && minNormalizedMargin > 0.20
        judgement = 'ample_margin';
    elseif maxMotorUsage < 0.95 && minNormalizedMargin > 0.05
        judgement = 'usable_but_tight';
    else
        judgement = 'high_risk';
    end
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

