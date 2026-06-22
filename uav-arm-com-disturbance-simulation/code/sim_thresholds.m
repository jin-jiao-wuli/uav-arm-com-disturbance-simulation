function th = sim_thresholds()
% Unified judgement thresholds for pitch / attitude simulations.

% Good
th.good.peakDeg = 2.0;
th.good.rmsDeg = 0.7;
th.good.iaeDegSec = 3.0;
th.good.satRatio = 0.0;

% Acceptable
th.accept.peakDeg = 5.0;
th.accept.rmsDeg = 2.0;
th.accept.iaeDegSec = 6.0;
th.accept.satRatio = 0.01;

% Invalid / saturation limited
th.invalid.satRatio = 0.05;
end
