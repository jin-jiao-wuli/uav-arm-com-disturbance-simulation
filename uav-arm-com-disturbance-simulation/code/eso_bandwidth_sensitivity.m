clear; clc; close all;

%% ESO bandwidth sensitivity for PID+ESO and PID+FF+ESO

mapFile = fullfile('results','com_workspace_scan_with_base.csv');

if ~isfile(mapFile)
    error('Missing CoM map file: %s. Run com_workspace_scan.m first.', mapFile);
end

if ~exist('results', 'dir')
    mkdir('results');
end

Tmap = readtable(mapFile);
tauY_fun = scatteredInterpolant(Tmap.q1_deg, Tmap.q2_deg, Tmap.tau_y_Nm, ...
    'linear', 'nearest');
tau_y_zero = tauY_fun(0, 0);

esoWList = [8, 12, 18, 24, 30];
speedList = [60, 90];
controllers = {'PID_ESO', 'PID_FF_ESO'};
th = sim_thresholds();

params.Jy = 0.09;
params.tauMax = 3.0;
params.dt = 0.002;
params.damping = 0.02;
params.th = th;

wn = 6.0;
zeta = 0.9;
params.Kp = params.Jy * wn^2;
params.Kd = 2 * zeta * params.Jy * wn;
params.Ki = 1.2;
params.intLimit = 0.8;
params.b0 = 1 / params.Jy;

scenario.plantScale = 1.10;
scenario.modelScale = 0.90;
scenario.pulseAmp = -0.25;
scenario.pulseStart = 3.0;
scenario.pulseEnd = 3.25;

rows = {};

for si = 1:length(speedList)
    speedDegS = speedList(si);
    tStart = 1.0;
    Tmove = 90 / speedDegS;
    settleTime = 3.0;
    Tend = tStart + Tmove + settleTime;
    t = 0:params.dt:Tend;

    traj = generateJ1QuinticTrajectory(t, tStart, Tmove, 0, 90, 0, 0);

    for wi = 1:length(esoWList)
        esoW = esoWList(wi);
        params.eso_w = esoW;
        params.beta1 = 3 * esoW;
        params.beta2 = 3 * esoW^2;
        params.beta3 = esoW^3;

        for ci = 1:length(controllers)
            ctrlName = controllers{ci};

            result = simulatePitchESO(ctrlName, params, traj, t, ...
                tauY_fun, tau_y_zero, scenario);

            rows(end+1,:) = { ...
                speedDegS, esoW, ctrlName, ...
                result.metrics.peakThetaDeg, ...
                result.metrics.rmsThetaDeg, ...
                result.metrics.iaeDegSec, ...
                result.metrics.maxAbsU, ...
                result.metrics.satRatio, ...
                result.metrics.judgement};

            if speedDegS == 90
                Tout = table(t(:), traj.q1_deg(:), result.theta_deg(:), ...
                    result.d_res_true(:), result.d_eso_residual_est(:), ...
                    result.u_total(:), ...
                    'VariableNames', {'time_s','q1_deg','theta_deg', ...
                                      'd_res_true_Nm','d_eso_residual_est_Nm', ...
                                      'u_total_Nm'});
                writetable(Tout, fullfile('results', ...
                    sprintf('eso_bandwidth_timeseries_w_%02d_%s.csv', esoW, ctrlName)));
            end
        end
    end
end

EsoTable = cell2table(rows, ...
    'VariableNames', {'SpeedDegS','EsoBandwidthRadS','Controller', ...
                      'PeakThetaDeg','RMSThetaDeg','IAE_DegSec', ...
                      'MaxAbsU_Nm','SatRatio','Judgement'});

outFile = fullfile('results','eso_bandwidth_sensitivity_summary.csv');
writetable(EsoTable, outFile);
disp(EsoTable);

for si = 1:length(speedList)
    speedDegS = speedList(si);

    figure; hold on;
    for ci = 1:length(controllers)
        ctrlName = controllers{ci};
        mask = EsoTable.SpeedDegS == speedDegS & strcmp(EsoTable.Controller, ctrlName);
        sub = EsoTable(mask,:);
        plot(sub.EsoBandwidthRadS, sub.PeakThetaDeg, '-o', 'LineWidth', 1.5);
    end
    yline(th.good.peakDeg, '--', '优良阈值');
    yline(th.accept.peakDeg, '--', '可接受阈值');
    xlabel('ESO带宽 / rad/s');
    ylabel('俯仰角峰值误差 / deg');
    title(sprintf('ESO带宽敏感性，速度 = %.0f deg/s', speedDegS));
    legend(cnControllerLabels(controllers), 'Location','best');
    grid on;
    saveas(gcf, fullfile('results', ...
        sprintf('fig_eso_bandwidth_peak_%03d.png', round(speedDegS))));

    figure; hold on;
    for ci = 1:length(controllers)
        ctrlName = controllers{ci};
        mask = EsoTable.SpeedDegS == speedDegS & strcmp(EsoTable.Controller, ctrlName);
        sub = EsoTable(mask,:);
        plot(sub.EsoBandwidthRadS, sub.RMSThetaDeg, '-o', 'LineWidth', 1.5);
    end
    yline(th.good.rmsDeg, '--', '优良阈值');
    yline(th.accept.rmsDeg, '--', '可接受阈值');
    xlabel('ESO带宽 / rad/s');
    ylabel('俯仰角RMS误差 / deg');
    title(sprintf('ESO带宽RMS敏感性，速度 = %.0f deg/s', speedDegS));
    legend(cnControllerLabels(controllers), 'Location','best');
    grid on;
    saveas(gcf, fullfile('results', ...
        sprintf('fig_eso_bandwidth_rms_%03d.png', round(speedDegS))));
end

fprintf('\nESO bandwidth sensitivity summary saved: %s\n', outFile);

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

    traj.q1_deg = q1;
    traj.q2_deg = q2Fixed * ones(1,N);
    traj.q3_deg = q3Fixed * ones(1,N);
end

function result = simulatePitchESO(ctrlName, params, traj, t, tauY_fun, tau_y_zero, scenario)
    N = length(t);
    dt = params.dt;
    theta = 0;
    omega = 0;
    integ = 0;
    z1 = 0;
    z2 = 0;
    z3 = 0;

    theta_hist = zeros(1,N);
    omega_hist = zeros(1,N);
    d_res_true_hist = zeros(1,N);
    d_eso_residual_est_hist = zeros(1,N);
    u_total_hist = zeros(1,N);
    satFlag = zeros(1,N);

    for k = 1:N
        q1 = traj.q1_deg(k);
        q2 = traj.q2_deg(k);

        d_nominal = tauY_fun(q1, q2) - tau_y_zero;
        d_plant = scenario.plantScale * d_nominal;

        if t(k) >= scenario.pulseStart && t(k) <= scenario.pulseEnd
            d_plant = d_plant + scenario.pulseAmp;
        end

        d_model = scenario.modelScale * d_nominal;

        e = -theta;
        eDot = -omega;
        integ = max(min(integ + e * dt, params.intLimit), -params.intLimit);
        u_pid = params.Kp * e + params.Ki * integ + params.Kd * eDot;

        useFF = strcmp(ctrlName, 'PID_FF_ESO');

        if useFF
            u_ff = -d_model;
        else
            u_ff = 0;
        end

        u_eso = -params.Jy * z3;
        u_unsat = u_pid + u_ff + u_eso;
        u_total = max(min(u_unsat, params.tauMax), -params.tauMax);
        satFlag(k) = abs(u_total - u_unsat) > 1e-9;

        thetaDDot = (u_total + d_plant - params.damping * omega) / params.Jy;
        omega = omega + thetaDDot * dt;
        theta = theta + omega * dt;

        eso_e = z1 - theta;
        u_for_eso = u_pid + u_eso;
        z1_dot = z2 - params.beta1 * eso_e;
        z2_dot = z3 + params.b0 * u_for_eso - params.beta2 * eso_e;
        z3_dot = -params.beta3 * eso_e;
        z1 = z1 + z1_dot * dt;
        z2 = z2 + z2_dot * dt;
        z3 = z3 + z3_dot * dt;

        if strcmp(ctrlName, 'PID_ESO')
            d_res_true = d_plant - params.damping * omega;
        else
            d_res_true = d_plant + u_ff - params.damping * omega;
        end

        theta_hist(k) = theta;
        omega_hist(k) = omega;
        d_res_true_hist(k) = d_res_true;
        d_eso_residual_est_hist(k) = params.Jy * z3;
        u_total_hist(k) = u_total;
    end

    theta_deg = rad2deg(theta_hist);

    metrics.peakThetaDeg = max(abs(theta_deg));
    metrics.rmsThetaDeg = sqrt(mean(theta_deg.^2));
    metrics.iaeDegSec = trapz(t, abs(theta_deg));
    metrics.maxAbsU = max(abs(u_total_hist));
    metrics.satRatio = mean(satFlag);
    metrics.judgement = classifyPitchPerformance(metrics, params.th);

    result.theta_deg = theta_deg;
    result.omega_deg_s = rad2deg(omega_hist);
    result.d_res_true = d_res_true_hist;
    result.d_eso_residual_est = d_eso_residual_est_hist;
    result.u_total = u_total_hist;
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

