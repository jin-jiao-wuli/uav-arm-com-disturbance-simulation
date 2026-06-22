clear; clc; close all;

%% Monte Carlo robustness experiment
% Reproducible settings:
% - rng(1)
% - speed groups: 60 and 90 deg/s
% - uncertainty levels: U1/U2/U3
% - controllers: PID+FF, PID+ESO, PID+FF+ESO
% - trials per speed and uncertainty level: 200

rng(1);

urdfFile = fullfile(pwd, 'urdf', 'uav_arm_clean.urdf');
mapFile  = fullfile(pwd, 'results', 'com_workspace_scan_with_base.csv');

if ~isfile(urdfFile)
    error('Missing URDF file: %s', urdfFile);
end

if ~isfile(mapFile)
    error('Missing CoM map file: %s. Run com_workspace_scan.m first.', mapFile);
end

if ~exist('results', 'dir')
    mkdir('results');
end

nTrials = 200;
speedList = [60, 90];
controllers = {'PID_FF', 'PID_ESO', 'PID_FF_ESO'};
pairDefs = {
    'PID_FF',  'PID_FF_ESO';
    'PID_ESO', 'PID_FF_ESO'
};
th = sim_thresholds();

robot = importrobot(urdfFile);
robot.DataFormat = 'row';
qHome = homeConfiguration(robot);

fprintf('\nURDF imported successfully.\n');
fprintf('BaseName = %s\n', robot.BaseName);
fprintf('Bodies = %d\n', numel(robot.Bodies));

bodyData = struct([]);
for i = 1:numel(robot.Bodies)
    body = robot.Bodies{i};
    bodyData(i).name = body.Name;
    bodyData(i).mass_nom = body.Mass;
    bodyData(i).com_nom = body.CenterOfMass;
end

Tmap = readtable(mapFile);
tauY_fun = scatteredInterpolant( ...
    Tmap.q1_deg, Tmap.q2_deg, Tmap.tau_y_Nm, ...
    'linear', 'nearest');
tau_y_zero_nom = tauY_fun(0, 0);

params.Jy_nom = 0.09;
params.tauMax = 3.0;
params.dt = 0.002;
params.damping = 0.02;

wn = 6.0;
zeta = 0.9;
params.Kp = params.Jy_nom * wn^2;
params.Kd = 2 * zeta * params.Jy_nom * wn;
params.Ki = 1.2;
params.intLimit = 0.8;

params.b0 = 1 / params.Jy_nom;
params.eso_w = 24.0;
params.beta1 = 3 * params.eso_w;
params.beta2 = 3 * params.eso_w^2;
params.beta3 = params.eso_w^3;

params.gVec = [0, 0, 9.80665];
params.th = th;

levels(1).name = 'U1_light';
levels(1).massFrac = 0.05;
levels(1).comAbs = 0.005;
levels(1).JyFrac = 0.10;
levels(1).actGainFrac = 0.05;
levels(1).qNoiseStdDeg = 0.1;
levels(1).thetaNoiseStdDeg = 0.05;
levels(1).delayMaxSec = 0.005;

levels(2).name = 'U2_medium';
levels(2).massFrac = 0.10;
levels(2).comAbs = 0.010;
levels(2).JyFrac = 0.20;
levels(2).actGainFrac = 0.10;
levels(2).qNoiseStdDeg = 0.5;
levels(2).thetaNoiseStdDeg = 0.10;
levels(2).delayMaxSec = 0.010;

levels(3).name = 'U3_heavy';
levels(3).massFrac = 0.20;
levels(3).comAbs = 0.020;
levels(3).JyFrac = 0.30;
levels(3).actGainFrac = 0.15;
levels(3).qNoiseStdDeg = 1.0;
levels(3).thetaNoiseStdDeg = 0.20;
levels(3).delayMaxSec = 0.020;

trialRows = {};
pairRows = {};

q1Start = 0;
q1End = 90;
q2Fixed = 0;
q3Fixed = 0;
tStart = 1.0;
settleTime = 3.0;

fprintf('\nStarting Monte Carlo: %d trials per speed/level.\n', nTrials);

for si = 1:length(speedList)
    speedDegS = speedList(si);
    Tmove = (q1End - q1Start) / speedDegS;
    Tend = tStart + Tmove + settleTime;
    t = 0:params.dt:Tend;
    N = length(t);

    traj = generateJ1QuinticTrajectory(t, tStart, Tmove, ...
        q1Start, q1End, q2Fixed, q3Fixed);

    fprintf('\nSpeed = %.1f deg/s, Tmove = %.3f s, Tend = %.3f s\n', ...
        speedDegS, Tmove, Tend);

    for li = 1:length(levels)
        level = levels(li);
        fprintf('  Level %s\n', level.name);

        for trial = 1:nTrials
            sample = generateUncertaintySample(level, bodyData, params, N);

            disturbance = computeTruePlantDisturbance( ...
                robot, qHome, bodyData, sample, traj, t, params);

            trialMetrics = struct();

            for ci = 1:length(controllers)
                ctrlName = controllers{ci};

                result = simulateMonteCarloPitch( ...
                    ctrlName, params, sample, traj, t, ...
                    disturbance, tauY_fun, tau_y_zero_nom);

                trialMetrics.(ctrlName) = result.metrics;

                trialRows(end+1,:) = { ...
                    level.name, trial, speedDegS, ctrlName, ...
                    sample.Jy_true, sample.actGain, ...
                    sample.qDelaySamples * params.dt * 1000, ...
                    sample.thetaDelaySamples * params.dt * 1000, ...
                    level.massFrac, level.comAbs, level.JyFrac, level.actGainFrac, ...
                    level.qNoiseStdDeg, level.thetaNoiseStdDeg, level.delayMaxSec * 1000, ...
                    result.metrics.peakThetaDeg, ...
                    result.metrics.rmsThetaDeg, ...
                    result.metrics.iaeDegSec, ...
                    result.metrics.maxAbsU, ...
                    result.metrics.satRatio, ...
                    result.metrics.finalAbsThetaDeg, ...
                    result.metrics.judgement};
            end

            for pi = 1:size(pairDefs,1)
                ctrlA = pairDefs{pi,1};
                ctrlB = pairDefs{pi,2};

                pairRows(end+1,:) = { ...
                    level.name, trial, speedDegS, ctrlA, ctrlB, ...
                    trialMetrics.(ctrlA).peakThetaDeg, ...
                    trialMetrics.(ctrlB).peakThetaDeg, ...
                    trialMetrics.(ctrlA).peakThetaDeg - trialMetrics.(ctrlB).peakThetaDeg, ...
                    trialMetrics.(ctrlA).rmsThetaDeg, ...
                    trialMetrics.(ctrlB).rmsThetaDeg, ...
                    trialMetrics.(ctrlA).rmsThetaDeg - trialMetrics.(ctrlB).rmsThetaDeg, ...
                    trialMetrics.(ctrlA).iaeDegSec, ...
                    trialMetrics.(ctrlB).iaeDegSec, ...
                    trialMetrics.(ctrlA).iaeDegSec - trialMetrics.(ctrlB).iaeDegSec};
            end

            if mod(trial, 20) == 0
                fprintf('    trial %d / %d complete\n', trial, nTrials);
            end
        end
    end
end

TrialTable = cell2table(trialRows, ...
    'VariableNames', {'Level','Trial','SpeedDegS','Controller', ...
                      'JyTrue','ActGain','QDelay_ms','ThetaDelay_ms', ...
                      'MassFracBound','ComAbsBound_m','JyFracBound','ActGainFracBound', ...
                      'QNoiseStdDeg','ThetaNoiseStdDeg','DelayMax_ms', ...
                      'PeakThetaDeg','RMSThetaDeg','IAE_DegSec', ...
                      'MaxAbsU_Nm','SatRatio','FinalAbsThetaDeg','Judgement'});

trialFile = fullfile('results','mc_minimal_trial_results.csv');
writetable(TrialTable, trialFile);

PairTable = cell2table(pairRows, ...
    'VariableNames', {'Level','Trial','SpeedDegS','ControllerA','ControllerB', ...
                      'PeakA','PeakB','DeltaPeak_A_minus_B', ...
                      'RMSA','RMSB','DeltaRMS_A_minus_B', ...
                      'IAEA','IAEB','DeltaIAE_A_minus_B'});

pairFile = fullfile('results','mc_minimal_pairwise_improvement.csv');
writetable(PairTable, pairFile);

summaryRows = {};

for si = 1:length(speedList)
    speedDegS = speedList(si);

    for li = 1:length(levels)
        levelName = levels(li).name;

        for ci = 1:length(controllers)
            ctrlName = controllers{ci};

            mask = strcmp(TrialTable.Level, levelName) & ...
                   TrialTable.SpeedDegS == speedDegS & ...
                   strcmp(TrialTable.Controller, ctrlName);
            sub = TrialTable(mask,:);

            peak = sub.PeakThetaDeg;
            rmsv = sub.RMSThetaDeg;
            iae = sub.IAE_DegSec;
            judgement = sub.Judgement;

            goodRate = mean(strcmp(judgement, 'good'));
            acceptableRate = mean(strcmp(judgement, 'acceptable'));
            okMask = strcmp(judgement, 'good') | strcmp(judgement, 'acceptable');
            acceptableOrBetterRate = mean(okMask);
            boundaryRate = mean(strcmp(judgement, 'boundary_exceeded'));
            failureRate = mean(strcmp(judgement, 'failure'));

            nOK = sum(okMask);
            [okCILow, okCIHigh] = wilsonCI(nOK, height(sub));

            summaryRows(end+1,:) = { ...
                levelName, speedDegS, ctrlName, height(sub), ...
                median(peak), percentileLocal(peak,95), max(peak), ...
                median(rmsv), percentileLocal(rmsv,95), max(rmsv), ...
                median(iae), percentileLocal(iae,95), max(iae), ...
                goodRate, acceptableRate, acceptableOrBetterRate, ...
                okCILow, okCIHigh, boundaryRate, failureRate};
        end
    end
end

SummaryTable = cell2table(summaryRows, ...
    'VariableNames', {'Level','SpeedDegS','Controller','N', ...
                      'MedianPeakDeg','P95PeakDeg','WorstPeakDeg', ...
                      'MedianRMSDeg','P95RMSDeg','WorstRMSDeg', ...
                      'MedianIAE','P95IAE','WorstIAE', ...
                      'GoodRate','AcceptableRate','AcceptableOrBetterRate', ...
                      'AcceptableOrBetterRate_CI95_Low', ...
                      'AcceptableOrBetterRate_CI95_High', ...
                      'BoundaryExceededRate','FailureRate'});

summaryFile = fullfile('results','mc_minimal_summary.csv');
writetable(SummaryTable, summaryFile);

pairSummaryRows = {};

for si = 1:length(speedList)
    speedDegS = speedList(si);

    for li = 1:length(levels)
        levelName = levels(li).name;

        for pi = 1:size(pairDefs,1)
            ctrlA = pairDefs{pi,1};
            ctrlB = pairDefs{pi,2};

            mask = strcmp(PairTable.Level, levelName) & ...
                   PairTable.SpeedDegS == speedDegS & ...
                   strcmp(PairTable.ControllerA, ctrlA) & ...
                   strcmp(PairTable.ControllerB, ctrlB);
            sub = PairTable(mask,:);

            dPeak = sub.DeltaPeak_A_minus_B;
            dRMS  = sub.DeltaRMS_A_minus_B;
            dIAE  = sub.DeltaIAE_A_minus_B;

            pairSummaryRows(end+1,:) = { ...
                levelName, speedDegS, ctrlA, ctrlB, height(sub), ...
                mean(dPeak > 0), median(dPeak), percentileLocal(dPeak,5), percentileLocal(dPeak,95), ...
                mean(dRMS > 0), median(dRMS), ...
                mean(dIAE > 0), median(dIAE)};
        end
    end
end

PairSummaryTable = cell2table(pairSummaryRows, ...
    'VariableNames', {'Level','SpeedDegS','ControllerA','ControllerB','N', ...
                      'PeakImprovedRate','MedianDeltaPeak','P05DeltaPeak','P95DeltaPeak', ...
                      'RMSImprovedRate','MedianDeltaRMS', ...
                      'IAEImprovedRate','MedianDeltaIAE'});

pairSummaryFile = fullfile('results','mc_minimal_pairwise_summary.csv');
writetable(PairSummaryTable, pairSummaryFile);

fprintf('\nTrial results: %s\n', trialFile);
fprintf('Summary: %s\n', summaryFile);
fprintf('Pairwise improvement: %s\n', pairFile);
fprintf('Pairwise summary: %s\n', pairSummaryFile);

levelNames = {levels.name};
controllerLabels = cnControllerLabels(controllers);

for si = 1:length(speedList)
    speedDegS = speedList(si);
    successMat = zeros(length(levels), length(controllers));

    for li = 1:length(levels)
        for ci = 1:length(controllers)
            row = SummaryTable(strcmp(SummaryTable.Level, levels(li).name) & ...
                               SummaryTable.SpeedDegS == speedDegS & ...
                               strcmp(SummaryTable.Controller, controllers{ci}), :);
            successMat(li,ci) = row.AcceptableOrBetterRate;
        end
    end

    figure;
    bar(successMat * 100);
    set(gca, 'XTickLabel', levelNames);
    ylabel('可接受及以上比例 / %');
    title(sprintf('蒙特卡洛成功率，速度 = %.0f deg/s', speedDegS));
    legend(controllerLabels, 'Location','best');
    grid on;
    saveas(gcf, fullfile('results', ...
        sprintf('fig_mc_minimal_success_rate_%03d.png', round(speedDegS))));
end

for si = 1:length(speedList)
    speedDegS = speedList(si);

    for li = 1:length(levels)
        levelName = levels(li).name;

        figure; hold on;

        for ci = 1:length(controllers)
            ctrlName = controllers{ci};

            mask = strcmp(TrialTable.Level, levelName) & ...
                   TrialTable.SpeedDegS == speedDegS & ...
                   strcmp(TrialTable.Controller, ctrlName);

            [xCDF, yCDF] = empiricalCDFLocal(TrialTable.PeakThetaDeg(mask));
            plot(xCDF, yCDF, 'LineWidth', 1.5);
        end

        xline(th.good.peakDeg, '--', '优良阈值');
        xline(th.accept.peakDeg, '--', '可接受阈值');
        xlabel('俯仰角峰值误差 / deg');
        ylabel('经验CDF');
        title(sprintf('峰值误差CDF - %s - %.0f deg/s', levelName, speedDegS), ...
            'Interpreter','none');
        legend(controllerLabels, 'Location','best');
        grid on;

        saveas(gcf, fullfile('results', ...
            sprintf('fig_mc_minimal_peak_cdf_%s_%03d.png', levelName, round(speedDegS))));
    end
end

for si = 1:length(speedList)
    speedDegS = speedList(si);
    figure; hold on;

    xBase = 1:length(levels);
    offsets = linspace(-0.18, 0.18, length(controllers));
    colors = lines(length(controllers));   % 自动分配不同颜色

    % 对每个控制器分别绘制所有散点和中位线
    for ci = 1:length(controllers)
        ctrlName = controllers{ci};
        ctrlLabel = cnControllerLabel(ctrlName);   % 转换为中文标签
        x_all = [];
        peak_all = [];

        for li = 1:length(levels)
            levelName = levels(li).name;
            mask = strcmp(TrialTable.Level, levelName) & ...
                   TrialTable.SpeedDegS == speedDegS & ...
                   strcmp(TrialTable.Controller, ctrlName);
            peak = TrialTable.PeakThetaDeg(mask);
            x = xBase(li) + offsets(ci) + 0.02 * randn(size(peak));
            x_all = [x_all; x];
            peak_all = [peak_all; peak];
        end

        % 绘制当前控制器的全部散点
        scatter(x_all, peak_all, 12, 'filled', ...
            'MarkerFaceColor', colors(ci,:), ...
            'MarkerEdgeColor', 'none', ...
            'MarkerFaceAlpha', 0.3, ...
            'DisplayName', ctrlLabel);

        % 为每个 level 绘制中位数线（颜色与控制器相同）
        for li = 1:length(levels)
            levelName = levels(li).name;
            mask = strcmp(TrialTable.Level, levelName) & ...
                   TrialTable.SpeedDegS == speedDegS & ...
                   strcmp(TrialTable.Controller, ctrlName);
            peak = TrialTable.PeakThetaDeg(mask);
            medianVal = median(peak);
            x_median = xBase(li) + offsets(ci);
            plot([x_median-0.05, x_median+0.05], [medianVal, medianVal], ...
                'Color', colors(ci,:), 'LineWidth', 1.5, 'HandleVisibility', 'off');
        end
    end

    % 添加阈值线
    yline(th.good.peakDeg, '--', '优良阈值');
    yline(th.accept.peakDeg, '--', '可接受阈值');

    % 坐标轴与标签
    set(gca, 'XTick', xBase, 'XTickLabel', {levels.name});
    ylabel('俯仰角峰值误差 / deg');
    title(sprintf('蒙特卡洛峰值误差散点图，速度 = %.0f deg/s', speedDegS));
    grid on;
    legend('Location', 'best');

    % 保存图片
    saveas(gcf, fullfile('results', ...
        sprintf('fig_mc_minimal_peak_scatter_%03d.png', round(speedDegS))));
end

fprintf('\nMonte Carlo complete. Results are saved under results/.\n');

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
    traj.q1_deg = q1;
    traj.q2_deg = q2Fixed * ones(1,N);
    traj.q3_deg = q3Fixed * ones(1,N);
    traj.q1_dot_deg_s = gradient(q1, dt);
    traj.q1_ddot_deg_s2 = gradient(traj.q1_dot_deg_s, dt);
end

function sample = generateUncertaintySample(level, bodyData, params, N)
    nBodies = length(bodyData);
    sample.mass_true = zeros(nBodies,1);
    sample.com_true = zeros(nBodies,3);

    for i = 1:nBodies
        dm = uniformLocal(-level.massFrac, level.massFrac);
        sample.mass_true(i) = bodyData(i).mass_nom * (1 + dm);
        sample.com_true(i,:) = bodyData(i).com_nom + ...
            uniformLocal(-level.comAbs, level.comAbs, [1,3]);
    end

    sample.Jy_true = params.Jy_nom * (1 + uniformLocal(-level.JyFrac, level.JyFrac));
    sample.actGain = 1 + uniformLocal(-level.actGainFrac, level.actGainFrac);
    sample.qNoiseSeqDeg = level.qNoiseStdDeg * randn(1,N);
    sample.thetaNoiseSeqRad = deg2rad(level.thetaNoiseStdDeg) * randn(1,N);
    sample.qDelaySamples = round(uniformLocal(0, level.delayMaxSec) / params.dt);
    sample.thetaDelaySamples = round(uniformLocal(0, level.delayMaxSec) / params.dt);
end

function disturbance = computeTruePlantDisturbance(robot, qHome, bodyData, sample, traj, t, params)
    N = length(t);
    dt = t(2) - t(1);
    nBodies = length(bodyData);
    idxJ1 = 1;
    idxJ2 = 2;
    idxJ3 = 3;

    linkCom = zeros(N, nBodies, 3);
    tau_qs_abs = zeros(1,N);

    for k = 1:N
        q = qHome;
        q(idxJ1) = deg2rad(traj.q1_deg(k));
        q(idxJ2) = deg2rad(traj.q2_deg(k));
        q(idxJ3) = deg2rad(traj.q3_deg(k));

        tau_vec = [0, 0, 0];

        for b = 1:nBodies
            T = getTransform(robot, q, bodyData(b).name);
            pBase = T * [sample.com_true(b,:)'; 1];
            r = pBase(1:3)';
            linkCom(k,b,:) = r;
            tau_vec = tau_vec + cross(r, sample.mass_true(b) * params.gVec);
        end

        tau_qs_abs(k) = tau_vec(2);
    end

    d_qs_true = tau_qs_abs - tau_qs_abs(1);
    linkAcc = zeros(N, nBodies, 3);

    for b = 1:nBodies
        for dim = 1:3
            r = squeeze(linkCom(:,b,dim));
            v = gradient(r, dt);
            linkAcc(:,b,dim) = gradient(v, dt);
        end
    end

    d_dyn_true = zeros(1,N);

    for k = 1:N
        tau_dyn_vec = [0, 0, 0];

        for b = 1:nBodies
            r = squeeze(linkCom(k,b,:))';
            a = squeeze(linkAcc(k,b,:))';
            tau_dyn_vec = tau_dyn_vec + cross(r, -sample.mass_true(b) * a);
        end

        d_dyn_true(k) = tau_dyn_vec(2);
    end

    disturbance.d_qs_true = d_qs_true;
    disturbance.d_dyn_true = d_dyn_true;
    disturbance.d_plant_true = d_qs_true + d_dyn_true;
end

function result = simulateMonteCarloPitch(ctrlName, params, sample, traj, t, disturbance, tauY_fun, tau_y_zero_nom)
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
    u_pid_hist = zeros(1,N);
    u_ff_hist = zeros(1,N);
    u_eso_hist = zeros(1,N);
    u_total_hist = zeros(1,N);
    satFlag = zeros(1,N);

    for k = 1:N
        if sample.thetaDelaySamples == 0
            theta_delayed = theta;
            omega_delayed = omega;
        else
            idxTheta = max(1, k - sample.thetaDelaySamples);
            theta_delayed = theta_hist(idxTheta);
            omega_delayed = omega_hist(idxTheta);
        end

        idxQ = max(1, k - sample.qDelaySamples);

        theta_meas = theta_delayed + sample.thetaNoiseSeqRad(k);
        omega_meas = omega_delayed;
        q1_meas = traj.q1_deg(idxQ) + sample.qNoiseSeqDeg(k);
        q2_meas = traj.q2_deg(idxQ);
        q1_meas = max(min(q1_meas, 90), 0);
        q2_meas = max(min(q2_meas, 45), -45);

        d_plant = disturbance.d_plant_true(k);

        e = -theta_meas;
        eDot = -omega_meas;
        integ = max(min(integ + e * dt, params.intLimit), -params.intLimit);
        u_pid = params.Kp * e + params.Ki * integ + params.Kd * eDot;

        useFF  = strcmp(ctrlName, 'PID_FF') || strcmp(ctrlName, 'PID_FF_ESO');
        useESO = strcmp(ctrlName, 'PID_ESO') || strcmp(ctrlName, 'PID_FF_ESO');

        if useFF
            d_model = tauY_fun(q1_meas, q2_meas) - tau_y_zero_nom;
            u_ff = -d_model;
        else
            u_ff = 0;
        end

        if useESO
            u_eso = -params.Jy_nom * z3;
        else
            u_eso = 0;
        end

        u_unsat = u_pid + u_ff + u_eso;
        u_total = max(min(u_unsat, params.tauMax), -params.tauMax);
        satFlag(k) = abs(u_total - u_unsat) > 1e-9;

        thetaDDot = (sample.actGain * u_total + d_plant - params.damping * omega) / sample.Jy_true;
        omega = omega + thetaDDot * dt;
        theta = theta + omega * dt;

        if useESO
            eso_e = z1 - theta_meas;
            u_for_eso = u_pid + u_eso;

            z1_dot = z2 - params.beta1 * eso_e;
            z2_dot = z3 + params.b0 * u_for_eso - params.beta2 * eso_e;
            z3_dot = -params.beta3 * eso_e;

            z1 = z1 + z1_dot * dt;
            z2 = z2 + z2_dot * dt;
            z3 = z3 + z3_dot * dt;
        end

        theta_hist(k) = theta;
        omega_hist(k) = omega;
        u_pid_hist(k) = u_pid;
        u_ff_hist(k) = u_ff;
        u_eso_hist(k) = u_eso;
        u_total_hist(k) = u_total;
    end

    theta_deg = rad2deg(theta_hist);

    metrics.peakThetaDeg = max(abs(theta_deg));
    metrics.rmsThetaDeg = sqrt(mean(theta_deg.^2));
    metrics.iaeDegSec = trapz(t, abs(theta_deg));
    metrics.maxAbsU = max(abs(u_total_hist));
    metrics.satRatio = mean(satFlag);
    metrics.finalAbsThetaDeg = abs(theta_deg(end));
    metrics.judgement = classifyPitchPerformance(metrics, params.th);

    result.theta_deg = theta_deg;
    result.u_pid = u_pid_hist;
    result.u_ff = u_ff_hist;
    result.u_eso = u_eso_hist;
    result.u_total = u_total_hist;
    result.metrics = metrics;
end

function [lo, hi] = wilsonCI(k, n, z)
    if nargin < 3
        z = 1.96;
    end

    if n == 0
        lo = NaN;
        hi = NaN;
        return;
    end

    phat = k / n;
    den = 1 + z^2/n;
    center = (phat + z^2/(2*n)) / den;
    half = z * sqrt((phat*(1-phat) + z^2/(4*n))/n) / den;
    lo = max(0, center - half);
    hi = min(1, center + half);
end

function x = uniformLocal(a, b, sz)
    if nargin < 3
        sz = [1,1];
    end
    x = a + (b - a) * rand(sz);
end

function p = percentileLocal(x, percent)
    x = sort(x(:));
    n = length(x);

    if n == 0
        p = NaN;
        return;
    end

    if n == 1
        p = x(1);
        return;
    end

    pos = 1 + (percent/100) * (n - 1);
    lo = floor(pos);
    hi = ceil(pos);

    if lo == hi
        p = x(lo);
    else
        w = pos - lo;
        p = (1-w)*x(lo) + w*x(hi);
    end
end

function [xCDF, yCDF] = empiricalCDFLocal(x)
    xCDF = sort(x(:));
    n = length(xCDF);

    if n == 0
        yCDF = [];
    else
        yCDF = (1:n)' / n;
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

