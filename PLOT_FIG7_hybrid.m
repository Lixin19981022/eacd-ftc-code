clc; clear; close all;

% 图7专用脚本：读取混合故障场景下 EACD-FTC 的结构化仿真结果。
% 该脚本不再依赖根目录下容易被覆盖的 aMatrix.mat、bMatrix.mat 和 kj.mat。
scriptDir = fileparts(mfilename('fullpath'));
resultFile = fullfile(scriptDir, 'Results', 'hybrid', 'EACD_FTC', ...
    'simulation_result.mat');

if ~isfile(resultFile)
    error('Result file not found: %s. Please run Sup_Fault_tolerant_ADP2_hybrid.m first.', ...
        resultFile);
end

data = load(resultFile);
requiredFields = {'alphaEstimateHistory', 'betaEstimateHistory', ...
    'updateTimes', 'detectionTime'};
for fieldIndex = 1:numel(requiredFields)
    if ~isfield(data, requiredFields{fieldIndex})
        error('Missing field "%s" in %s.', requiredFields{fieldIndex}, resultFile);
    end
end

% 混合故障设置，与 Sup_Fault_tolerant_ADP2_hybrid.m 保持一致。
faultTime = 60;
faultAlpha = 0.5;
faultBeta = 0.3;

alphaEstimate = data.alphaEstimateHistory(:).';
betaEstimate = data.betaEstimateHistory(:).';
timeAxis = 0:(numel(alphaEstimate) - 1);

alphaGoal = faultAlpha * ones(size(alphaEstimate));
betaGoal = faultBeta * ones(size(betaEstimate));
alphaGoal(timeAxis <= faultTime) = 1;
betaGoal(timeAxis <= faultTime) = 0;

% updateTimes 记录事件触发策略更新的时间步。
% MATLAB 数组下标从 1 开始，因此时间步 k 对应历史数组中的 k+1。
updateTimes = data.updateTimes(:).';
updateTimes = updateTimes(updateTimes >= 0 & updateTimes <= timeAxis(end));
triggerTimes = [0 updateTimes];
triggerAlpha = [alphaEstimate(1) alphaEstimate(updateTimes + 1)];
triggerBeta = [betaEstimate(1) betaEstimate(updateTimes + 1)];

figure(4);
plot(timeAxis, alphaEstimate, timeAxis, betaEstimate, ...
    timeAxis, alphaGoal, '--', timeAxis, betaGoal, '--', 'LineWidth', 1);
xlabel('Time steps');
ylabel('Estimated Values of Fault Coefficients', 'Interpreter', 'latex');
grid on; hold on;

% 固定竖线显示范围，使故障发生和故障检测标记贯穿主要显示区域。
yLimits = [-0.2 1.2];
ylim(yLimits);
plot([faultTime faultTime], yLimits, '--k', 'LineWidth', 1);
if ~isnan(data.detectionTime)
    plot([data.detectionTime data.detectionTime], yLimits, '--', 'LineWidth', 1);
end
plot(triggerTimes, triggerAlpha, '--o', triggerTimes, triggerBeta, '--o', ...
    'LineWidth', 1);

legend('${{\hat \alpha }_k}$', '${{\hat \beta }_k}$', ...
    '${\alpha}$', '${\beta}$', 'fontsize', 10, 'Interpreter', 'latex');
