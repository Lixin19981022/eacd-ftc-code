function results = Sup_Fault_tolerant_ADP2_scenarios(customScenario)
% Scenario-based supplementary simulations for the EACD-FTC paper.
% The original Sup_Fault_tolerant_ADP2.m is intentionally left unchanged.
% 本脚本默认运行纯乘性故障场景；也可由其他入口文件传入 customScenario，
% 复用同一套仿真、指标统计和结果保存流程。
%
% Default run:
%   pure multiplicative actuator fault, alpha = 0.5, beta = 0.
%
% Results are written under:
%   Results/<scenario_id>/<method_id>/

rootDir = fileparts(mfilename('fullpath'));
oldDir = pwd;
cleanupObj = onCleanup(@() cd(oldDir));
cd(rootDir);

scenario = buildPureMultiplicativeScenario();
if nargin > 0
    % customScenario 用于纯偏置等其他单一故障场景，避免复制整份仿真主循环。
    scenario = customScenario;
end

methods = buildMethods();
methods = applyScenarioTriggerThresholds(methods, scenario);

dependencies = loadDependencies();
outputRoot = fullfile(rootDir, 'Results');
scenarioDir = fullfile(outputRoot, scenario.id);
if ~exist(scenarioDir, 'dir')
    mkdir(scenarioDir);
end

results = struct();
summaryRows = {};

for methodIndex = 1:numel(methods)
    method = methods(methodIndex);
    % 不同场景写入不同 scenario.id 文件夹，因此纯乘性和纯偏置结果不会互相覆盖。
    outputDir = fullfile(scenarioDir, method.id);
    if ~exist(outputDir, 'dir')
        mkdir(outputDir);
    end

    result = runMethodSimulation(scenario, method, dependencies);
    metrics = computeMetrics(result.eMatrix, scenario.faultTime, ...
        result.detectionTime, result.estimationTime, result.updateTimes);

    save(fullfile(outputDir, 'simulation_result.mat'), '-struct', 'result');
    save(fullfile(outputDir, 'metrics.mat'), 'metrics', 'scenario', 'method');

    results.(method.id).result = result;
    results.(method.id).metrics = metrics;

    summaryRows(end+1, :) = {scenario.id, method.id, metrics.rmse, ...
        metrics.finalErrorNorm, metrics.maxPostFaultErrorNorm, ...
        metrics.detectionDelay, metrics.estimationDelay, ...
        metrics.onlineUpdateCount, metrics.totalPolicyComputations}; %#ok<AGROW>
end

writeMetricsSummary(fullfile(scenarioDir, 'metrics_summary.csv'), summaryRows);
save(fullfile(scenarioDir, 'scenario_results.mat'), 'results', 'scenario', 'methods');

end

function scenario = buildPureMultiplicativeScenario()
scenario = struct();
scenario.id = 'pure_multiplicative';
scenario.alpha = 0.5;
scenario.beta = 0;
% 纯乘性故障：真实偏置和偏置估计均保持为 0，只估计 alpha。
scenario.updateAlpha = true;
scenario.updateBeta = false;
% 事件触发条件只考虑乘性故障估计变化，不包含 beta 项。
scenario.triggerOnAlpha = true;
scenario.triggerOnBeta = false;
scenario.triggerAlphaThreshold = 0.05;
scenario.triggerBetaThreshold = 0.02;
scenario.faultTime = 60;
scenario.numSteps = 150;
end

function methods = buildMethods()
methods = repmat(struct( ...
    'id', '', ...
    'enableFaultEstimation', false, ...
    'enablePolicyUpdate', false, ...
    'detectionThreshold', inf, ...
    'triggerAlphaThreshold', inf, ...
    'triggerBetaThreshold', inf), 1, 3);

method = methods(1);
method.id = 'ACD_OTC';
% ACD-OTC: 无故障估计，也不进行故障后的策略更新。
method.enableFaultEstimation = false;
method.enablePolicyUpdate = false;
method.detectionThreshold = inf;
methods(1) = method;

method = methods(2);
method.id = 'ACD_FTC';
% ACD-FTC: 启用故障检测/估计，但反馈策略仍使用初始离线 ACD 结果。
method.enableFaultEstimation = true;
method.enablePolicyUpdate = false;
method.detectionThreshold = 0.03;
methods(2) = method;

method = methods(3);
method.id = 'EACD_FTC';
% EACD-FTC: 在故障估计变化足够大时，事件触发式重新执行 ACD 更新策略。
method.enableFaultEstimation = true;
method.enablePolicyUpdate = true;
method.detectionThreshold = 0.03;
method.triggerAlphaThreshold = 0.05;
method.triggerBetaThreshold = 0.02;
methods(3) = method;
end

function methods = applyScenarioTriggerThresholds(methods, scenario)
if isfield(scenario, 'triggerAlphaThreshold')
    for methodIndex = 1:numel(methods)
        methods(methodIndex).triggerAlphaThreshold = scenario.triggerAlphaThreshold;
    end
end
if isfield(scenario, 'triggerBetaThreshold')
    for methodIndex = 1:numel(methods)
        methods(methodIndex).triggerBetaThreshold = scenario.triggerBetaThreshold;
    end
end
end

function dependencies = loadDependencies()
% 载入原仿真中已经训练好的 MN、AN 和 CN，保证新增场景与原文章设置一致。
S = load('net_mn.mat');
dependencies.net_mn = S.net_mn;

S = load('AN0.mat');
dependencies.AN0 = S.AN0;

S = load('CN0.mat');
dependencies.CN0 = S.CN0;

dependencies.inputWeights = dependencies.net_mn.IW{1,1};
dependencies.hiddenBias = dependencies.net_mn.b{1};
dependencies.outputWeights = dependencies.net_mn.LW{2,1};
dependencies.outputBias = dependencies.net_mn.b{2};
dependencies.inputXmin = dependencies.net_mn.input.processSettings{1}.xmin;
dependencies.inputXmax = dependencies.net_mn.input.processSettings{1}.xmax;
dependencies.outputYmin = dependencies.net_mn.output.processSettings{1}.xmin;
dependencies.outputYmax = dependencies.net_mn.output.processSettings{1}.xmax;
end

function result = runMethodSimulation(scenario, method, dependencies)
numSteps = scenario.numSteps;
n = 2;
m = 1;
Q = 2 * eye(n);
R = 1;
referenceMatrix = [1 0.1; -0.2492 0.9888];

x = [0.3; 0.6];
r = [-0.1; 0.2];
E = x - r;

xMatrix = zeros(n, numSteps + 1);
rMatrix = zeros(n, numSteps + 1);
eMatrix = zeros(n, numSteps + 1);
ueMatrix = zeros(m, numSteps);
udMatrix = zeros(m, numSteps);
uxMatrix = zeros(m, numSteps);
VKrMatrix = zeros(1, numSteps);
VKMatrix = zeros(1, numSteps);

xMatrix(:, 1) = x;
rMatrix(:, 1) = r;
eMatrix(:, 1) = E;

AN = dependencies.AN0;
CN = dependencies.CN0;

alphaEstimate = 1;
betaEstimate = 0;
% previous*Estimate 记录上一次策略更新时的故障估计，用于事件触发判断。
previousAlphaEstimate = alphaEstimate;
previousBetaEstimate = betaEstimate;
alphaEstimateHistory = zeros(1, numSteps + 1);
betaEstimateHistory = zeros(1, numSteps + 1);
alphaEstimateHistory(1) = alphaEstimate;
betaEstimateHistory(1) = betaEstimate;

faultData = [];
faultFlagCount = 0;
detectionTime = NaN;
estimationTime = NaN;
updateTimes = [];
reward = 0;
feedforwardGuess = 0.1;
options = optimset('Display', 'off', 'TolX', eps, 'TolFun', eps, ...
    'LargeScale', 'on', 'Algorithm', 'Levenberg-Marquardt');

learnRateAlpha = 0.05;
learnRateBeta = 0.05;
estimationTolerance = 1e-3;

for timeStep = 1:numSteps
    ue = sim(AN, E);
    rnew = referenceMatrix * r;
    ud = fsolve(@(u) controlledsystem2(r, alphaEstimate * u + betaEstimate) - rnew, ...
        feedforwardGuess, options);
    feedforwardGuess = ud;

    V = sim(CN, E);
    ux = ue + ud;

    ueMatrix(:, timeStep) = ue;
    uxMatrix(:, timeStep) = ux;
    udMatrix(:, timeStep) = ud;

    reward = reward + E' * Q * E + ue' * R * ue;
    VKrMatrix(timeStep) = reward;
    VKMatrix(timeStep) = V;

    if timeStep > scenario.faultTime
        % 故障发生后，系统真实输入变为 alpha*u + beta。
        actualAlpha = scenario.alpha;
        actualBeta = scenario.beta;
    else
        actualAlpha = 1;
        actualBeta = 0;
    end

    xPrevious = x;
    predictedState = dependencies.net_mn([x; alphaEstimate * ux + betaEstimate]);
    x = controlledsystem2(x, actualAlpha * ux + actualBeta);

    if method.enableFaultEstimation
        residual = abs(predictedState - x);
        if max(abs(residual)) > method.detectionThreshold && ...
                max(abs(E)) > method.detectionThreshold
            faultFlagCount = faultFlagCount + 1;
            if isnan(detectionTime)
                detectionTime = timeStep;
            end
        end

        if faultFlagCount > 1
            % 检测到故障后开始累积故障数据，用于低维故障参数估计。
            % 每列依次保存 x(k)、u(k)、观测到的 x(k+1)，估计器不直接使用真实故障参数。
            faultData = [faultData [xPrevious; ux; x]]; %#ok<AGROW>
            [alphaEstimate, betaEstimate] = estimateFaultCoefficients( ...
                faultData, alphaEstimate, betaEstimate, ...
                learnRateAlpha, learnRateBeta, dependencies, n, m, scenario);
            [alphaEstimate, betaEstimate] = normalizeFaultEstimatesForScenario( ...
                scenario, alphaEstimate, betaEstimate);

            if isnan(estimationTime) && isFaultEstimateConverged( ...
                    scenario, alphaEstimate, betaEstimate, estimationTolerance)
                estimationTime = timeStep;
            end

            if method.enablePolicyUpdate && shouldUpdatePolicy( ...
                    scenario, method, previousAlphaEstimate, alphaEstimate, ...
                    previousBetaEstimate, betaEstimate)
                % 只有 EACD-FTC 会进入这里；ACD-FTC 不在线重优化反馈策略。
                updateTimes = [updateTimes timeStep]; %#ok<AGROW>
                previousAlphaEstimate = alphaEstimate;
                previousBetaEstimate = betaEstimate;
                [policyAlpha, policyBeta] = normalizeFaultEstimatesForScenario( ...
                    scenario, alphaEstimate, betaEstimate);
                [CN, AN] = VI2(CN, AN, dependencies.net_mn, policyAlpha, policyBeta);
            end
        end
    end

    alphaEstimateHistory(timeStep + 1) = alphaEstimate;
    betaEstimateHistory(timeStep + 1) = betaEstimate;

    r = rnew;
    E = x - r;
    xMatrix(:, timeStep + 1) = x;
    rMatrix(:, timeStep + 1) = r;
    eMatrix(:, timeStep + 1) = E;
end

VKrMatrix = VKrMatrix(numSteps) - VKrMatrix;

result = struct();
result.methodId = method.id;
result.scenarioId = scenario.id;
result.xMatrix = xMatrix;
result.rMatrix = rMatrix;
result.eMatrix = eMatrix;
result.ueMatrix = ueMatrix;
result.udMatrix = udMatrix;
result.uxMatrix = uxMatrix;
result.VKrMatrix = VKrMatrix;
result.VKMatrix = VKMatrix;
result.alphaEstimateHistory = alphaEstimateHistory;
result.betaEstimateHistory = betaEstimateHistory;
result.updateTimes = updateTimes;
result.detectionTime = detectionTime;
result.estimationTime = estimationTime;
result.onlineUpdateCount = numel(updateTimes);
end

function [alphaEstimate, betaEstimate] = estimateFaultCoefficients( ...
    faultData, alphaEstimate, betaEstimate, ...
    learnRateAlpha, learnRateBeta, dependencies, n, m, scenario)

sampleCount = size(faultData, 2);
for sampleIndex = 1:sampleCount
    x0 = faultData(1:n, sampleIndex);
    ux = faultData(n+1:n+m, sampleIndex);
    measuredNextState = faultData(n+m+1:n+m+n, sampleIndex);
    for iteration = 1:500
        predictedState = dependencies.net_mn([x0; alphaEstimate * ux + betaEstimate]);
        predictionError = predictedState - measuredNextState;

        dxLdxu = grad(x0, ux, dependencies.inputWeights, dependencies.hiddenBias, ...
            dependencies.outputWeights, dependencies.outputBias, dependencies.inputXmin, ...
            dependencies.inputXmax, dependencies.outputYmin, dependencies.outputYmax);

        dErrorAlpha = predictionError' * dxLdxu(:, n + m) * ux;
        dErrorBeta = predictionError' * dxLdxu(:, n + m);

        if scenario.updateAlpha
            alphaEstimate = alphaEstimate - learnRateAlpha * dErrorAlpha;
        else
            % 纯偏置故障中没有乘性故障，alpha 及其估计值固定为 1。
            alphaEstimate = 1;
            % alphaEstimate = alphaEstimate - learnRateAlpha * dErrorAlpha;
        end

        if scenario.updateBeta
            betaEstimate = betaEstimate - learnRateBeta * dErrorBeta;
        else
            % 纯乘性故障中没有偏置故障，beta 及其估计值固定为 0。
            betaEstimate = 0;
            % betaEstimate = betaEstimate - learnRateBeta * dErrorBeta;
        end

        if isActiveGradientSmall(scenario, dErrorAlpha, dErrorBeta)
            break
        end
    end
end
end

function converged = isFaultEstimateConverged( ...
    scenario, alphaEstimate, betaEstimate, estimationTolerance)
% 只检查当前场景中启用估计的故障参数，避免纯乘性场景被 beta 误差影响。
converged = true;
if scenario.updateAlpha
    converged = converged && ...
        abs(alphaEstimate - scenario.alpha) <= estimationTolerance;
end
if scenario.updateBeta
    converged = converged && ...
        abs(betaEstimate - scenario.beta) <= estimationTolerance;
end
end

function shouldUpdate = shouldUpdatePolicy( ...
    scenario, method, previousAlphaEstimate, alphaEstimate, ...
    previousBetaEstimate, betaEstimate)
% 事件触发条件也只包含当前场景存在的故障类型。
shouldUpdate = false;
if scenario.triggerOnAlpha
    alphaChange = abs(alphaEstimate - previousAlphaEstimate);
    shouldUpdate = shouldUpdate || alphaChange > method.triggerAlphaThreshold;
end
if scenario.triggerOnBeta
    betaChange = abs(betaEstimate - previousBetaEstimate);
    shouldUpdate = shouldUpdate || betaChange > method.triggerBetaThreshold;
end
end

function [policyAlpha, policyBeta] = normalizeFaultEstimatesForScenario( ...
    scenario, alphaEstimate, betaEstimate)
% 未启用估计的故障参数在策略更新中固定为无故障值。
policyAlpha = alphaEstimate;
policyBeta = betaEstimate;
if ~scenario.updateAlpha
    policyAlpha = 1;
end
if ~scenario.updateBeta
    policyBeta = 0;
end
end

function isSmall = isActiveGradientSmall(scenario, dErrorAlpha, dErrorBeta)
% 停止准则只看启用估计的梯度项；未启用的参数不参与收敛判断。
isSmall = true;
if scenario.updateAlpha
    isSmall = isSmall && abs(dErrorAlpha) < 1e-5;
end
if scenario.updateBeta
    isSmall = isSmall && abs(dErrorBeta) < 1e-5;
end
end

function metrics = computeMetrics(eMatrix, faultTime, detectionTime, estimationTime, updateTimes)
% RMSE 按故障后的跟踪误差向量范数统计，与论文表格中的量化指标一致。
postFaultColumns = (faultTime + 2):size(eMatrix, 2);
postFaultErrors = eMatrix(:, postFaultColumns);
postFaultNormSquares = sum(postFaultErrors.^2, 1);

metrics = struct();
metrics.rmse = sqrt(mean(postFaultNormSquares));
metrics.finalErrorNorm = norm(eMatrix(:, end));
metrics.maxPostFaultErrorNorm = sqrt(max(postFaultNormSquares));

if isnan(detectionTime)
    metrics.detectionDelay = NaN;
else
    metrics.detectionDelay = detectionTime - faultTime;
end

if isnan(estimationTime)
    metrics.estimationDelay = NaN;
else
    metrics.estimationDelay = estimationTime - faultTime;
end

metrics.onlineUpdateCount = numel(updateTimes);
metrics.totalPolicyComputations = 1 + numel(updateTimes);
end

function writeMetricsSummary(filePath, rows)
fid = fopen(filePath, 'w');
if fid < 0
    error('Unable to open metrics summary file: %s', filePath);
end
cleanupObj = onCleanup(@() fclose(fid));

fprintf(fid, 'scenario,method,rmse,final_error_norm,max_post_fault_error_norm,detection_delay,estimation_delay,online_update_count,total_policy_computations\n');
for rowIndex = 1:size(rows, 1)
    fprintf(fid, '%s,%s,%.10g,%.10g,%.10g,%.10g,%.10g,%d,%d\n', ...
        rows{rowIndex, 1}, rows{rowIndex, 2}, rows{rowIndex, 3}, ...
        rows{rowIndex, 4}, rows{rowIndex, 5}, rows{rowIndex, 6}, ...
        rows{rowIndex, 7}, rows{rowIndex, 8}, rows{rowIndex, 9});
end
end
