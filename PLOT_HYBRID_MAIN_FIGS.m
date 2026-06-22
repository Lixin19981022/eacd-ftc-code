clc; clear; close all;

% 本脚本读取混合故障场景的结构化仿真结果，用于绘制正文图 4-6
% 对应的状态、跟踪误差和控制输入图。
% 数据路径：Results/hybrid/<method_id>/simulation_result.mat

scriptDir = fileparts(mfilename('fullpath'));
scenarioId = 'hybrid';
outputDir = fullfile(scriptDir, 'Results', 'hybrid_main_figures');
if ~exist(outputDir, 'dir')
    mkdir(outputDir);
end

methodIds = {'ACD_OTC', 'ACD_FTC', 'EACD_FTC'};
methodLabels = {'ACD-OTC', 'ACD-FTC', 'EACD-FTC'};

[scenario, results] = loadHybridResults(scriptDir, scenarioId, methodIds);

plotHybridStates(results, scenario.faultTime, methodLabels, 4, outputDir);
plotHybridTrackingErrors(results, scenario.faultTime, methodLabels, 5, outputDir);
plotHybridControlInputs(results, scenario.faultTime, methodLabels, 6, outputDir);

function [scenario, results] = loadHybridResults(scriptDir, scenarioId, methodIds)
scenarioFile = fullfile(scriptDir, 'Results', scenarioId, 'scenario_results.mat');
if ~isfile(scenarioFile)
    error('Scenario result file not found: %s. Please run Sup_Fault_tolerant_ADP2_hybrid.m first.', ...
        scenarioFile);
end

scenarioData = load(scenarioFile, 'scenario');
scenario = scenarioData.scenario;

results = cell(1, numel(methodIds));
for methodIndex = 1:numel(methodIds)
    resultFile = fullfile(scriptDir, 'Results', scenarioId, methodIds{methodIndex}, ...
        'simulation_result.mat');
    if ~isfile(resultFile)
        error('Simulation result file not found: %s. Please run Sup_Fault_tolerant_ADP2_hybrid.m first.', ...
            resultFile);
    end

    data = load(resultFile, 'xMatrix', 'rMatrix', 'eMatrix', 'ueMatrix', 'udMatrix');
    requiredFields = {'xMatrix', 'rMatrix', 'eMatrix', 'ueMatrix', 'udMatrix'};
    for fieldIndex = 1:numel(requiredFields)
        if ~isfield(data, requiredFields{fieldIndex})
            error('Missing %s in %s.', requiredFields{fieldIndex}, resultFile);
        end
    end
    results{methodIndex} = data;
end

validateHybridResults(results);
end

function plotHybridStates(results, faultTime, methodLabels, figureNumber, outputDir)
timeAxis = 0:(size(results{1}.xMatrix, 2) - 1);
referenceMatrix = results{3}.rMatrix;

figure(figureNumber);
set(gcf, 'Color', 'w');

subplot(2, 1, 1);
plotThreeMethods(timeAxis, getFieldMatrices(results, 'xMatrix'), 1);
plot(timeAxis, referenceMatrix(1, :), ':k', 'LineWidth', 1.2);
xlabel('Time steps');
ylabel('$s^{[1]}_k$', 'Interpreter', 'latex');
grid on; hold on;
legend(['$s^{[1]}_k$ for ' methodLabels{1}], ...
    ['$s^{[1]}_k$ for ' methodLabels{2}], ...
    ['$s^{[1]}_k$ for ' methodLabels{3}], ...
    '$d^{[1]}_k$', 'fontsize', 10, 'Interpreter', 'latex');
setNiceYLimits({results{1}.xMatrix(1, :), results{2}.xMatrix(1, :), ...
    results{3}.xMatrix(1, :), referenceMatrix(1, :)}, 0.15, [-0.8 0.8]);
drawFaultLine(faultTime);

subplot(2, 1, 2);
plotThreeMethods(timeAxis, getFieldMatrices(results, 'xMatrix'), 2);
plot(timeAxis, referenceMatrix(2, :), ':k', 'LineWidth', 1.2);
xlabel('Time steps');
ylabel('$s^{[2]}_k$', 'Interpreter', 'latex');
grid on; hold on;
legend(['$s^{[2]}_k$ for ' methodLabels{1}], ...
    ['$s^{[2]}_k$ for ' methodLabels{2}], ...
    ['$s^{[2]}_k$ for ' methodLabels{3}], ...
    '$d^{[2]}_k$', 'fontsize', 10, 'Interpreter', 'latex');
setNiceYLimits({results{1}.xMatrix(2, :), results{2}.xMatrix(2, :), ...
    results{3}.xMatrix(2, :), referenceMatrix(2, :)}, 0.15, [-0.8 0.8]);
drawFaultLine(faultTime);

saveCurrentFigure(outputDir, 'hybrid_state_response');
end

function plotHybridTrackingErrors(results, faultTime, methodLabels, figureNumber, outputDir)
timeAxis = 0:(size(results{1}.eMatrix, 2) - 1);

figure(figureNumber);
set(gcf, 'Color', 'w');

subplot(2, 1, 1);
plotThreeMethods(timeAxis, getFieldMatrices(results, 'eMatrix'), 1);
xlabel('Time steps');
ylabel('$z^{[1]}_k$', 'Interpreter', 'latex');
grid on; hold on;
legend(['$z^{[1]}_k$ for ' methodLabels{1}], ...
    ['$z^{[1]}_k$ for ' methodLabels{2}], ...
    ['$z^{[1]}_k$ for ' methodLabels{3}], ...
    'fontsize', 10, 'Interpreter', 'latex');
setNiceYLimits({results{1}.eMatrix(1, :), results{2}.eMatrix(1, :), ...
    results{3}.eMatrix(1, :)}, 0.15, [-0.6 0.6]);
drawFaultLine(faultTime);

subplot(2, 1, 2);
plotThreeMethods(timeAxis, getFieldMatrices(results, 'eMatrix'), 2);
xlabel('Time steps');
ylabel('$z^{[2]}_k$', 'Interpreter', 'latex');
grid on; hold on;
legend(['$z^{[2]}_k$ for ' methodLabels{1}], ...
    ['$z^{[2]}_k$ for ' methodLabels{2}], ...
    ['$z^{[2]}_k$ for ' methodLabels{3}], ...
    'fontsize', 10, 'Interpreter', 'latex');
setNiceYLimits({results{1}.eMatrix(2, :), results{2}.eMatrix(2, :), ...
    results{3}.eMatrix(2, :)}, 0.15, [-0.6 0.6]);
drawFaultLine(faultTime);

saveCurrentFigure(outputDir, 'hybrid_tracking_error');
end

function plotHybridControlInputs(results, faultTime, methodLabels, figureNumber, outputDir)
timeAxis = 0:(size(results{1}.ueMatrix, 2) - 1);

figure(figureNumber);
set(gcf, 'Color', 'w');

subplot(2, 1, 1);
plotThreeMethods(timeAxis, getFieldMatrices(results, 'ueMatrix'), 1);
xlabel('Time steps');
ylabel('${\mu_k}$', 'Interpreter', 'latex');
grid on; hold on;
legend(['${\mu_k}$ for ' methodLabels{1}], ...
    ['${\mu_k}$ for ' methodLabels{2}], ...
    ['${\mu_k}$ for ' methodLabels{3}], ...
    'fontsize', 10, 'Interpreter', 'latex');
setNiceYLimits({results{1}.ueMatrix(1, :), results{2}.ueMatrix(1, :), ...
    results{3}.ueMatrix(1, :)}, 0.15, [-0.8 0.8]);
drawFaultLine(faultTime);

subplot(2, 1, 2);
plotThreeMethods(timeAxis, getFieldMatrices(results, 'udMatrix'), 1);
xlabel('Time steps');
ylabel('${\nu_k}$', 'Interpreter', 'latex');
grid on; hold on;
legend(['${\nu_k}$ for ' methodLabels{1}], ...
    ['${\nu_k}$ for ' methodLabels{2}], ...
    ['${\nu_k}$ for ' methodLabels{3}], ...
    'fontsize', 10, 'Interpreter', 'latex');
setNiceYLimits({results{1}.udMatrix(1, :), results{2}.udMatrix(1, :), ...
    results{3}.udMatrix(1, :)}, 0.15, [-0.8 0.8]);
drawFaultLine(faultTime);

saveCurrentFigure(outputDir, 'hybrid_control_input');
end

function matrices = getFieldMatrices(results, fieldName)
matrices = cell(1, numel(results));
for methodIndex = 1:numel(results)
    matrices{methodIndex} = results{methodIndex}.(fieldName);
end
end

function plotThreeMethods(timeAxis, matrices, rowIndex)
lineStyles = {'-', '--', '-.'};
markers = {'none', 's', 'o'};
colors = [0 0.4470 0.7410; 0.8500 0.3250 0.0980; 0.9290 0.6940 0.1250];
markerStep = max(1, floor(numel(timeAxis) / 15));

for methodIndex = 1:numel(matrices)
    markerIndices = methodIndex:markerStep:numel(timeAxis);
    plot(timeAxis, matrices{methodIndex}(rowIndex, :), lineStyles{methodIndex}, ...
        'Color', colors(methodIndex, :), 'LineWidth', 1, ...
        'Marker', markers{methodIndex}, 'MarkerIndices', markerIndices, ...
        'MarkerSize', 4);
    hold on;
end
end

function setNiceYLimits(dataSeries, paddingRatio, minimumRange)
values = [];
for dataIndex = 1:numel(dataSeries)
    values = [values dataSeries{dataIndex}(:).']; %#ok<AGROW>
end

lowerValue = min(values);
upperValue = max(values);
if abs(upperValue - lowerValue) < eps
    upperValue = upperValue + 0.1;
    lowerValue = lowerValue - 0.1;
end

padding = paddingRatio * (upperValue - lowerValue);
lowerLimit = min(lowerValue - padding, minimumRange(1));
upperLimit = max(upperValue + padding, minimumRange(2));
ylim([lowerLimit upperLimit]);
end

function drawFaultLine(faultTime)
currentLimits = ylim;
plot([faultTime faultTime], currentLimits, '--k', 'LineWidth', 1, ...
    'HandleVisibility', 'off');
ylim(currentLimits);
end

function saveCurrentFigure(outputDir, outputBaseName)
savefig(gcf, fullfile(outputDir, [outputBaseName '.fig']));
print(gcf, fullfile(outputDir, [outputBaseName '.eps']), '-depsc');
end

function validateHybridResults(results)
referenceStateSize = size(results{1}.xMatrix);
referenceControlSize = size(results{1}.ueMatrix);
for methodIndex = 1:numel(results)
    if ~isequal(size(results{methodIndex}.xMatrix), referenceStateSize) || ...
            ~isequal(size(results{methodIndex}.rMatrix), referenceStateSize) || ...
            ~isequal(size(results{methodIndex}.eMatrix), referenceStateSize)
        error('Inconsistent state, reference, or error matrix size in hybrid results.');
    end

    if ~isequal(size(results{methodIndex}.ueMatrix), referenceControlSize) || ...
            ~isequal(size(results{methodIndex}.udMatrix), referenceControlSize)
        error('Inconsistent control-input matrix size in hybrid results.');
    end
end
end
