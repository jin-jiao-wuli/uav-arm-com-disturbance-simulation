function judgement = classifyPitchPerformance(metric, th)
% Unified pitch / attitude simulation performance classifier.

if metric.satRatio > th.invalid.satRatio || ...
        isnan(metric.peakThetaDeg) || isinf(metric.peakThetaDeg)
    judgement = 'failure';
    return;
end

isGood = metric.peakThetaDeg <= th.good.peakDeg && ...
         metric.rmsThetaDeg  <= th.good.rmsDeg && ...
         metric.iaeDegSec    <= th.good.iaeDegSec && ...
         metric.satRatio     <= th.good.satRatio;

isAccept = metric.peakThetaDeg <= th.accept.peakDeg && ...
           metric.rmsThetaDeg  <= th.accept.rmsDeg && ...
           metric.iaeDegSec    <= th.accept.iaeDegSec && ...
           metric.satRatio     <= th.accept.satRatio;

if isGood
    judgement = 'good';
elseif isAccept
    judgement = 'acceptable';
else
    judgement = 'boundary_exceeded';
end
end
