clear; clc; close all;

%% System-level attitude-actuator closed-loop simulation
% Simplified roll/pitch/height plant with X-quad allocation, motor limits,
% first-order motor dynamics, and actual motor thrust feedback.

mapFile = fullfile('results','com_workspace_scan_with_base.csv');

if ~isfile(mapFile)
    error('Missing CoM map file: %s. Run com_workspace_scan.m first.', mapFile);
end

if ~exist('results', 'dir')
    mkdir('results');
end

Tmap = readtable(mapFile);

tauX_fun = scatteredInterpolant(Tmap.q1_deg, Tmap.q2_deg, Tmap.tau_x_Nm, 'linear', 'nearest');
tauY_fun = scatteredInterpolant(Tmap.q1_deg, Tmap.q2_deg, Tmap.tau_y_Nm, 'linear', 'nearest');
tauZ_fun = scatteredInterpolant(Tmap.q1_deg, Tmap.q2_deg, Tmap.tau_z_Nm, 'linear', 'nearest');
tau0 = [tauX_fun(0,0); tauY_fun(0,0); tauZ_fun(0,0)];

M = 4.06482;
g = 9.80665;
L = 0.30;
Jx = 0.09;
Jy = 0.09;
Jz = 0.16;
dt = 0.002;

speedList = [60, 90, 120];
TWR_list = [2.0, 2.5, 3.0];
tauMotorList = [0, 0.02, 0.04, 0.08];
controllers = {'PID', 'PID_FF', 'PID_ESO', 'PID_FF_ESO'};
th = sim_thresholds();

rows = {};
representative = struct();

for ti = 1:length(TWR_list)
    TWR = TWR_list(ti);
    fmax = TWR * M * g / 4;
    fmin = 0.05 * fmax;

    for mi = 1:length(tauMotorList)
        tauMotor = tauMotorList(mi);

        for si = 1:length(speedList)
            speedDegS = speedList(si);

            for ci = 1:length(controllers)
                ctrlName = controllers{ci};

                result = simulateSystemClosedLoop( ...
                    ctrlName, speedDegS, tauMotor, ...
                    M, g, L, fmin, fmax, ...
                    Jx, Jy, Jz, dt, ...
                    tauX_fun, tauY_fun, tauZ_fun, tau0, th);

                rows(end+1,:) = { ...
                    TWR, tauMotor, speedDegS, ctrlName, ...
                    result.metrics.peakPhiDeg, ...
                    result.metrics.peakThetaDeg, ...
                    result.metrics.peakAttDeg, ...
                    result.metrics.rmsAttDeg, ...
                    result.metrics.maxHeightErr, ...
                    result.metrics.maxRollRateDegS, ...
                    result.metrics.maxPitchRateDegS, ...
                    result.metrics.maxTotalThrust, ...
                    result.metrics.maxMotorUsage, ...
                    result.metrics.satRatio, ...
                    result.metrics.rmsAllocErr, ...
                    result.metrics.judgement};

                outTs = fullfile('results', ...
                    sprintf('system_closedloop_TWR_%.1f_tau_%03dms_%03d_%s.csv', ...
                    TWR, round(1000*tauMotor), round(speedDegS), ctrlName));

                Tout = table(result.t(:), result.q1Deg(:), result.q2Deg(:), ...
                    result.phiDeg(:), result.thetaDeg(:), ...
                    result.pDegS(:), result.qDegS(:), result.z(:), ...
                    result.totalThrust(:), ...
                    result.motor(:,1), result.motor(:,2), result.motor(:,3), result.motor(:,4), ...
                    result.motorUsage(:,1), result.motorUsage(:,2), ...
                    result.motorUsage(:,3), result.motorUsage(:,4), ...
                    result.satFlag(:), result.allocErr(:), ...
                    'VariableNames', {'time_s','q1_deg','q2_deg', ...
                                      'roll_deg','pitch_deg', ...
                                      'roll_rate_deg_s','pitch_rate_deg_s','height_m', ...
                                      'total_thrust_N', ...
                                      'f1_N','f2_N','f3_N','f4_N', ...
                                      'f1_usage','f2_usage','f3_usage','f4_usage', ...
                                      'satFlag','allocation_error_Nm'});
                writetable(Tout, outTs);

                if abs(TWR - 2.0) < 1e-12 && abs(tauMotor - 0.04) < 1e-12 && speedDegS == 90
                    representative.(ctrlName) = result;
                end
            end
        end
    end
end

SysTable = cell2table(rows, ...
    'VariableNames', {'TWR','TauMotor_s','SpeedDegS','Controller', ...
                      'PeakRollDeg','PeakPitchDeg','PeakAttDeg','RMSAttDeg', ...
                      'MaxHeightErr_m','MaxRollRateDegS','MaxPitchRateDegS', ...
                      'MaxTotalThrust_N','MaxMotorUsage','SatRatio', ...
                      'RMSAllocationErr_Nm','Judgement'});

summaryFile = fullfile('results','system_closedloop_summary.csv');
writetable(SysTable, summaryFile);
disp(SysTable);

if all(isfield(representative, controllers))
    t = representative.PID.t;

    figure; hold on;
    for ci = 1:length(controllers)
        ctrlName = controllers{ci};
        plot(t, representative.(ctrlName).phiDeg, 'LineWidth', 1.5);
    end
    xlabel('时间 / s');
    ylabel('滚转角 / deg');
    title('系统闭环滚转响应，TWR 2.0，tau_m 40 ms，90 deg/s');
    legend(cnControllerLabels(controllers), 'Location','best');
    grid on;
    saveas(gcf, fullfile('results','fig_system_closedloop_roll_TWR_2.0_tau_040ms_090.png'));

    figure; hold on;
    for ci = 1:length(controllers)
        ctrlName = controllers{ci};
        plot(t, representative.(ctrlName).thetaDeg, 'LineWidth', 1.5);
    end
    xlabel('时间 / s');
    ylabel('俯仰角 / deg');
    title('系统闭环俯仰响应，TWR 2.0，tau_m 40 ms，90 deg/s');
    legend(cnControllerLabels(controllers), 'Location','best');
    grid on;
    saveas(gcf, fullfile('results','fig_system_closedloop_pitch_TWR_2.0_tau_040ms_090.png'));

    for ci = 1:length(controllers)
        ctrlName = controllers{ci};
        R = representative.(ctrlName);
        figure;
        plot(R.t, R.motorUsage(:,1) * 100, 'LineWidth', 1.2); hold on;
        plot(R.t, R.motorUsage(:,2) * 100, 'LineWidth', 1.2);
        plot(R.t, R.motorUsage(:,3) * 100, 'LineWidth', 1.2);
        plot(R.t, R.motorUsage(:,4) * 100, 'LineWidth', 1.2);
        yline(100, '--', '最大值');
        xlabel('时间 / s');
        ylabel('电机推力 / % f_{max}');
        title(sprintf('系统闭环电机使用率，%s', cnControllerLabel(ctrlName)), 'Interpreter','none');
        legend('f_1','f_2','f_3','f_4','Location','best');
        grid on;
        saveas(gcf, fullfile('results', ...
            sprintf('fig_system_closedloop_motor_usage_TWR_2.0_tau_040ms_090_%s.png', ctrlName)));
    end
end

fprintf('\nSystem-level closed-loop summary saved: %s\n', summaryFile);

function result = simulateSystemClosedLoop(ctrlName, speedDegS, tauMotor, ...
    M, g, L, fmin, fmax, Jx, Jy, Jz, dt, ...
    tauX_fun, tauY_fun, tauZ_fun, tau0, th)

    %#ok<INUSD> Jz is reserved for future yaw-channel extension.

    q1Start = 0;
    q1End = 90;
    q2Fixed = 0;
    tStart = 1.0;
    Tmove = (q1End - q1Start) / speedDegS;
    settleTime = 3.0;
    Tend = tStart + Tmove + settleTime;
    t = 0:dt:Tend;
    N = length(t);

    traj = generateJ1QuinticTrajectory(t, tStart, Tmove, q1Start, q1End, q2Fixed, 0);

    phi = 0;
    theta = 0;
    p = 0;
    q = 0;
    z = 0;
    zdot = 0;

    intPhi = 0;
    intTheta = 0;
    intZ = 0;
    zx = [0;0;0];
    zy = [0;0;0];

    fHover = M*g/4;
    fAct = fHover * ones(1,4);

    wn = 6.0;
    zeta = 0.9;
    Kp_phi = Jx * wn^2;
    Kd_phi = 2*zeta*Jx*wn;
    Ki_phi = 1.2;
    Kp_theta = Jy * wn^2;
    Kd_theta = 2*zeta*Jy*wn;
    Ki_theta = 1.2;

    Kz = 12.0;
    Kdz = 7.0;
    Kiz = 1.0;

    eso_w = 24.0;
    beta1 = 3*eso_w;
    beta2 = 3*eso_w^2;
    beta3 = eso_w^3;
    dampingAtt = 0.02;

    phiHist = zeros(N,1);
    thetaHist = zeros(N,1);
    pHist = zeros(N,1);
    qHist = zeros(N,1);
    zHist = zeros(N,1);
    totalThrustHist = zeros(N,1);
    motorHist = zeros(N,4);
    satFlag = zeros(N,1);
    allocErrHist = zeros(N,1);

    for k = 1:N
        q1 = traj.q1_deg(k);
        q2 = traj.q2_deg(k);

        tauG = [tauX_fun(q1,q2); tauY_fun(q1,q2); tauZ_fun(q1,q2)];
        deltaTauG = tauG - tau0;

        ePhi = -phi;
        eTheta = -theta;
        intPhi = max(min(intPhi + ePhi*dt, 0.8), -0.8);
        intTheta = max(min(intTheta + eTheta*dt, 0.8), -0.8);

        tauPIDx = Kp_phi*ePhi + Ki_phi*intPhi - Kd_phi*p;
        tauPIDy = Kp_theta*eTheta + Ki_theta*intTheta - Kd_theta*q;

        useFF  = strcmp(ctrlName,'PID_FF') || strcmp(ctrlName,'PID_FF_ESO');
        useESO = strcmp(ctrlName,'PID_ESO') || strcmp(ctrlName,'PID_FF_ESO');

        if useFF
            tauFF = -deltaTauG;
        else
            tauFF = [0;0;0];
        end

        if useESO
            tauESOx = -Jx*zx(3);
            tauESOy = -Jy*zy(3);
        else
            tauESOx = 0;
            tauESOy = 0;
        end

        tauCmdX = tauPIDx + tauFF(1) + tauESOx;
        tauCmdY = tauPIDy + tauFF(2) + tauESOy;

        ez = -z;
        intZ = intZ + ez*dt;
        Tcmd = max(M*g + Kz*ez - Kdz*zdot + Kiz*intZ, 0);

        fCmd = mixXQuad(Tcmd, tauCmdX, tauCmdY, L);
        fCmd = min(max(fCmd, fmin), fmax);

        if tauMotor == 0
            fAct = fCmd;
        else
            alpha = 1 - exp(-dt/tauMotor);
            fAct = fAct + alpha*(fCmd - fAct);
        end

        fAct = min(max(fAct, fmin), fmax);

        [Tact, tauActX, tauActY] = recoverXQuadForceTorque(fAct, L);
        satFlag(k) = any(fAct <= fmin + 1e-9 | fAct >= fmax - 1e-9);

        pDot = (tauActX + deltaTauG(1) - dampingAtt*p) / Jx;
        qDot = (tauActY + deltaTauG(2) - dampingAtt*q) / Jy;
        p = p + pDot*dt;
        q = q + qDot*dt;
        phi = phi + p*dt;
        theta = theta + q*dt;

        zddot = (Tact*cos(phi)*cos(theta) - M*g) / M;
        zdot = zdot + zddot*dt;
        z = z + zdot*dt;

        if useESO
            zx = updateESO(zx, phi, tauPIDx + tauESOx, 1/Jx, beta1, beta2, beta3, dt);
            zy = updateESO(zy, theta, tauPIDy + tauESOy, 1/Jy, beta1, beta2, beta3, dt);
        end

        phiHist(k) = phi;
        thetaHist(k) = theta;
        pHist(k) = p;
        qHist(k) = q;
        zHist(k) = z;
        totalThrustHist(k) = Tact;
        motorHist(k,:) = fAct;
        allocErrHist(k) = sqrt((tauCmdX - tauActX)^2 + (tauCmdY - tauActY)^2);
    end

    phiDeg = rad2deg(phiHist);
    thetaDeg = rad2deg(thetaHist);
    pDegS = rad2deg(pHist);
    qDegS = rad2deg(qHist);
    attDeg = sqrt(phiDeg.^2 + thetaDeg.^2);

    metrics.peakPhiDeg = max(abs(phiDeg));
    metrics.peakThetaDeg = max(abs(thetaDeg));
    metrics.peakAttDeg = max(attDeg);
    metrics.rmsAttDeg = sqrt(mean(attDeg.^2));
    metrics.maxHeightErr = max(abs(zHist));
    metrics.maxRollRateDegS = max(abs(pDegS));
    metrics.maxPitchRateDegS = max(abs(qDegS));
    metrics.maxTotalThrust = max(totalThrustHist);
    metrics.maxMotorUsage = max(motorHist(:)) / fmax;
    metrics.satRatio = mean(satFlag);
    metrics.rmsAllocErr = sqrt(mean(allocErrHist.^2));

    metricsForClass.peakThetaDeg = metrics.peakAttDeg;
    metricsForClass.rmsThetaDeg = metrics.rmsAttDeg;
    metricsForClass.iaeDegSec = trapz(t, attDeg);
    metricsForClass.satRatio = metrics.satRatio;
    metrics.judgement = classifyPitchPerformance(metricsForClass, th);

    result.t = t;
    result.q1Deg = traj.q1_deg(:);
    result.q2Deg = traj.q2_deg(:);
    result.phiDeg = phiDeg;
    result.thetaDeg = thetaDeg;
    result.pDegS = pDegS;
    result.qDegS = qDegS;
    result.z = zHist;
    result.totalThrust = totalThrustHist;
    result.motor = motorHist;
    result.motorUsage = motorHist / fmax;
    result.satFlag = satFlag;
    result.allocErr = allocErrHist;
    result.metrics = metrics;
end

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

function f = mixXQuad(T, tauX, tauY, L)
    l = L / sqrt(2);
    f1 = T/4 - tauX/(4*l) + tauY/(4*l);
    f2 = T/4 + tauX/(4*l) + tauY/(4*l);
    f3 = T/4 + tauX/(4*l) - tauY/(4*l);
    f4 = T/4 - tauX/(4*l) - tauY/(4*l);
    f = [f1 f2 f3 f4];
end

function [T, tauX, tauY] = recoverXQuadForceTorque(f, L)
    l = L / sqrt(2);
    f1 = f(1); f2 = f(2); f3 = f(3); f4 = f(4);
    T = f1 + f2 + f3 + f4;
    tauX = l*(-f1 + f2 + f3 - f4);
    tauY = l*( f1 + f2 - f3 - f4);
end

function z = updateESO(z, y, u, b0, beta1, beta2, beta3, dt)
    e = z(1) - y;
    zDot1 = z(2) - beta1*e;
    zDot2 = z(3) + b0*u - beta2*e;
    zDot3 = -beta3*e;
    z = z + dt*[zDot1; zDot2; zDot3];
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

