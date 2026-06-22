clear; clc; close all;

%% Motor time-constant scan based on speed-boundary torque commands

M = 4.06482;
g = 9.80665;
L = 0.30;
fmin_ratio = 0.05;
F_hover = M * g;
f_hover = F_hover / 4;

tauMotorList = [0, 0.02, 0.04, 0.08];
speedList = [60, 90, 120];
controllers = {'PID_FF', 'PID_ESO', 'PID_FF_ESO'};
TWR_list = [2.0, 2.5, 3.0];

if ~exist('results', 'dir')
    mkdir('results');
end

motorRows = {};
missingFiles = {};

for ti = 1:length(TWR_list)
    TWR = TWR_list(ti);
    actuator = getActuatorParams(M, g, L, TWR, fmin_ratio);

    for mi = 1:length(tauMotorList)
        tauMotor = tauMotorList(mi);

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
                t = Tts.time_s;
                u_y_cmd = Tts.u_total_Nm;
                dt = mean(diff(t));
                N = length(t);

                motorCmd = zeros(N,4);
                motorActual = zeros(N,4);
                satFlag = zeros(N,1);
                marginNorm = zeros(N,1);
                allocErrY = zeros(N,1);
                fPrev = f_hover * ones(1,4);

                for k = 1:N
                    [fCmd, ~, ~, ~] = allocateXQuad(F_hover, 0, u_y_cmd(k), actuator);

                    if tauMotor == 0
                        fAct = fCmd;
                    else
                        alpha = 1 - exp(-dt / tauMotor);
                        fAct = fPrev + alpha * (fCmd - fPrev);
                    end

                    fAct = min(max(fAct, actuator.fmin), actuator.fmax);
                    tauYActual = recoverPitchTorqueXQuad(fAct, L);

                    motorCmd(k,:) = fCmd;
                    motorActual(k,:) = fAct;
                    satFlag(k) = any(fAct <= actuator.fmin + 1e-9 | ...
                                     fAct >= actuator.fmax - 1e-9);
                    marginNorm(k) = min([ ...
                        (fAct - actuator.fmin) / (actuator.fmax - actuator.fmin), ...
                        (actuator.fmax - fAct) / (actuator.fmax - actuator.fmin)]);
                    allocErrY(k) = u_y_cmd(k) - tauYActual;

                    fPrev = fAct;
                end

                maxUsage = max(motorActual(:)) / actuator.fmax;
                minUsage = min(motorActual(:)) / actuator.fmax;
                satRatio = mean(satFlag);
                minMargin = min(marginNorm);
                rmsAllocErr = sqrt(mean(allocErrY.^2));
                maxAllocErr = max(abs(allocErrY));

                motorRows(end+1,:) = { ...
                    TWR, tauMotor, speedDegS, ctrlName, ...
                    maxUsage, minUsage, satRatio, minMargin, ...
                    rmsAllocErr, maxAllocErr};

                Tout = table(t(:), u_y_cmd(:), ...
                    motorCmd(:,1), motorCmd(:,2), motorCmd(:,3), motorCmd(:,4), ...
                    motorActual(:,1), motorActual(:,2), motorActual(:,3), motorActual(:,4), ...
                    satFlag(:), marginNorm(:), allocErrY(:), ...
                    'VariableNames', {'time_s','u_y_cmd_Nm', ...
                                      'f1_cmd_N','f2_cmd_N','f3_cmd_N','f4_cmd_N', ...
                                      'f1_actual_N','f2_actual_N','f3_actual_N','f4_actual_N', ...
                                      'satFlag','normalizedMargin','allocErrY_Nm'});

                outTs = fullfile('results', ...
                    sprintf('actuator_motor_tau_TWR_%.1f_tau_%03dms_%03d_%s.csv', ...
                    TWR, round(1000*tauMotor), round(speedDegS), ctrlName));
                writetable(Tout, outTs);

                if speedDegS == 90 && abs(tauMotor - 0.04) < 1e-12
                    figure;
                    plot(t, motorActual(:,1) / actuator.fmax * 100, 'LineWidth', 1.2); hold on;
                    plot(t, motorActual(:,2) / actuator.fmax * 100, 'LineWidth', 1.2);
                    plot(t, motorActual(:,3) / actuator.fmax * 100, 'LineWidth', 1.2);
                    plot(t, motorActual(:,4) / actuator.fmax * 100, 'LineWidth', 1.2);
                    yline(f_hover / actuator.fmax * 100, ':', '悬停');
                    yline(100, '--', '最大值');
                    yline(actuator.fmin / actuator.fmax * 100, '--', '最小值');
                    xlabel('时间 / s');
                    ylabel('电机推力 / % f_{max}');
                    title(sprintf('电机一阶响应，TWR %.1f，tau_m %.0f ms，%.0f deg/s，%s', ...
                        TWR, tauMotor*1000, speedDegS, cnControllerLabel(ctrlName)), 'Interpreter','none');
                    legend('f_1','f_2','f_3','f_4','Location','best');
                    grid on;
                    saveas(gcf, fullfile('results', ...
                        sprintf('fig_motor_tau_TWR_%.1f_tau_%03dms_%03d_%s.png', ...
                        TWR, round(1000*tauMotor), round(speedDegS), ctrlName)));
                end
            end
        end
    end
end

if ~isempty(motorRows)
    MotorTauTable = cell2table(motorRows, ...
        'VariableNames', {'TWR','TauMotor_s','SpeedDegS','Controller', ...
                          'MaxMotorUsage','MinMotorUsage','SatRatio', ...
                          'MinNormalizedMargin','RMSAllocErrY_Nm','MaxAllocErrY_Nm'});

    writetable(MotorTauTable, fullfile('results','actuator_motor_time_constant_summary.csv'));
    disp(MotorTauTable);
else
    warning('No motor time-constant rows were generated. Run speed_boundary_analysis.m first.');
end

if ~isempty(missingFiles)
    fprintf('\nMissing speed-boundary files skipped:\n');
    for i = 1:length(missingFiles)
        fprintf('%s\n', missingFiles{i});
    end
end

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

    upMargin = actuator.fmax - actuator.f_hover;
    downMargin = actuator.f_hover - actuator.fmin;
    actuator.tauPitchMax = 4 * actuator.l_eff * min(upMargin, downMargin);
    actuator.tauRollMax = actuator.tauPitchMax;
end

function [f, satFlag, normalizedMargin, gammaY] = allocateXQuad(Fdes, tauXdes, tauYdes, actuator)
    l = actuator.l_eff;
    x = [ l,  l, -l, -l];
    y = [-l,  l,  l, -l];

    A = [ones(1,4);
         -y;
          x];
    b = [Fdes; tauXdes; tauYdes];

    f = (A' / (A*A')) * b;
    f = f(:)';

    satFlag = any(f < actuator.fmin) || any(f > actuator.fmax);
    lowerMargin = f - actuator.fmin;
    upperMargin = actuator.fmax - f;
    normalizedMargin = min([lowerMargin, upperMargin]) / ...
                       (actuator.fmax - actuator.fmin);
    gammaY = abs(tauYdes) / actuator.tauPitchMax;
end

function tauY = recoverPitchTorqueXQuad(f, L)
    l = L / sqrt(2);
    tauY = l * (f(1) + f(2) - f(3) - f(4));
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

