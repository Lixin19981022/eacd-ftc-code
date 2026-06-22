clc; clear; close all;

% 本脚本用于回复信中的补充图，不修改论文正文图。
% 数据来自三种故障场景脚本保存的结构化结果：
% Results/<scenario_id>/<method_id>/simulation_result.mat

scriptDir = fileparts(mfilename('fullpath'));
outputDir = fullfile(scriptDir, 'Results', 'response_figures');
if ~exist(outputDir, 'dir')
    mkdir(outputDir);
end

methodIds = {'ACD_OTC', 'ACD_FTC', 'EACD_FTC'};
methodLabels = {'ACD-OTC', 'ACD-FTC', 'EACD-FTC'};

plotTrackingErrorScenario(scriptDir, outputDir, ...
    'pure_multiplicative', 11, 'pure_multiplicative_tracking_error', ...
    methodIds, methodLabels);

plotTrackingErrorScenario(scriptDir, outputDir, ...
    'pure_additive', 12, 'pure_additive_tracking_error', ...
    methodIds, methodLabels);

plotControlInputScenario(scriptDir, outputDir, ...
    'pure_multiplicative', 13, 'pure_multiplicative_control_input', ...
    methodIds, methodLabels);

function plotTrackingErrorScenario(scriptDir, outputDir, scenarioId, figureNumber, ...
    outputBaseName, methodIds, methodLabels)

scenarioFile = fullfile(scriptDir, 'Results', scenarioId, 'scenario_results.mat');
if ~isfile(scenarioFile)
    error('Scenario result file not found: %s. Please run the scenario script first.', ...
        scenarioFile);
end
scenarioData = load(scenarioFile, 'scenario');
faultTime = scenarioData.scenario.faultTime;

eMatrices = cell(1, numel(methodIds));
for methodIndex = 1:numel(methodIds)
    resultFile = fullfile(scriptDir, 'Results', scenarioId, methodIds{methodIndex}, ...
        'simulation_result.mat');
    if ~isfile(resultFile)
        error('Simulation result file not found: %s. Please run the scenario script first.', ...
            resultFile);
    end

    data = load(resultFile, 'eMatrix');
    if ~isfield(data, 'eMatrix')
        error('Missing eMatrix in %s.', resultFile);
    end
    eMatrices{methodIndex} = data.eMatrix;
end

validateErrorMatrices(eMatrices, scenarioId);
timeAxis = 0:(size(eMatrices{1}, 2) - 1);

figure(figureNumber);
set(gcf, 'Color', 'w');

subplot(2, 1, 1);
plotThreeMethods(timeAxis, eMatrices, 1);
xlabel('Time steps');
ylabel('$z^{[1]}_k$', 'Interpreter', 'latex');
grid on; hold on;
legend(['$z^{[1]}_k$ for ' methodLabels{1}], ...
    ['$z^{[1]}_k$ for ' methodLabels{2}], ...
    ['$z^{[1]}_k$ for ' methodLabels{3}], ...
    'fontsize', 10, 'Interpreter', 'latex');
drawFaultLine(faultTime);

subplot(2, 1, 2);
plotThreeMethods(timeAxis, eMatrices, 2);
xlabel('Time steps');
ylabel('$z^{[2]}_k$', 'Interpreter', 'latex');
grid on; hold on;
legend(['$z^{[2]}_k$ for ' methodLabels{1}], ...
    ['$z^{[2]}_k$ for ' methodLabels{2}], ...
    ['$z^{[2]}_k$ for ' methodLabels{3}], ...
    'fontsize', 10, 'Interpreter', 'latex');
drawFaultLine(faultTime);

savefig(gcf, fullfile(outputDir, [outputBaseName '.fig']));
print(gcf, fullfile(outputDir, [outputBaseName '.eps']), '-depsc');
end

function plotControlInputScenario(scriptDir, outputDir, scenarioId, figureNumber, ...
    outputBaseName, methodIds, methodLabels)

scenarioFile = fullfile(scriptDir, 'Results', scenarioId, 'scenario_results.mat');
if ~isfile(scenarioFile)
    error('Scenario result file not found: %s. Please run the scenario script first.', ...
        scenarioFile);
end
scenarioData = load(scenarioFile, 'scenario');
faultTime = scenarioData.scenario.faultTime;

ueMatrices = cell(1, numel(methodIds));
udMatrices = cell(1, numel(methodIds));
for methodIndex = 1:numel(methodIds)
    resultFile = fullfile(scriptDir, 'Results', scenarioId, methodIds{methodIndex}, ...
        'simulation_result.mat');
    if ~isfile(resultFile)
        error('Simulation result file not found: %s. Please run the scenario script first.', ...
            resultFile);
    end

    data = load(resultFile, 'ueMatrix', 'udMatrix');
    if ~isfield(data, 'ueMatrix') || ~isfield(data, 'udMatrix')
        error('Missing ueMatrix or udMatrix in %s.', resultFile);
    end
    ueMatrices{methodIndex} = data.ueMatrix;
    udMatrices{methodIndex} = data.udMatrix;
end

validateControlMatrices(ueMatrices, udMatrices, scenarioId);
timeAxis = 0:(size(ueMatrices{1}, 2) - 1);

figure(figureNumber);
set(gcf, 'Color', 'w');

subplot(2, 1, 1);
plotThreeMethods(timeAxis, ueMatrices, 1);
xlabel('Time steps');
ylabel('${\mu_k}$', 'Interpreter', 'latex');
grid on; hold on;
legend(['${\mu_k}$ for ' methodLabels{1}], ...
    ['${\mu_k}$ for ' methodLabels{2}], ...
    ['${\mu_k}$ for ' methodLabels{3}], ...
    'fontsize', 10, 'Interpreter', 'latex');
drawFaultLine(faultTime);

subplot(2, 1, 2);
plotThreeMethods(timeAxis, udMatrices, 1);
xlabel('Time steps');
ylabel('${\nu_k}$', 'Interpreter', 'latex');
grid on; hold on;
legend(['${\nu_k}$ for ' methodLabels{1}], ...
    ['${\nu_k}$ for ' methodLabels{2}], ...
    ['${\nu_k}$ for ' methodLabels{3}], ...
    'fontsize', 10, 'Interpreter', 'latex');
drawFaultLine(faultTime);

savefig(gcf, fullfile(outputDir, [outputBaseName '.fig']));
print(gcf, fullfile(outputDir, [outputBaseName '.eps']), '-depsc');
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

function validateErrorMatrices(eMatrices, scenarioId)
referenceSize = size(eMatrices{1});
if referenceSize(1) < 2
    error('The error matrix of scenario %s must contain at least two rows.', scenarioId);
end

for methodIndex = 2:numel(eMatrices)
    if ~isequal(size(eMatrices{methodIndex}), referenceSize)
        error('Inconsistent eMatrix size in scenario %s.', scenarioId);
    end
end
end

function validateControlMatrices(ueMatrices, udMatrices, scenarioId)
referenceSize = size(ueMatrices{1});
if referenceSize(1) < 1
    error('The control-input matrix of scenario %s must contain at least one row.', ...
        scenarioId);
end

for methodIndex = 1:numel(ueMatrices)
    if ~isequal(size(ueMatrices{methodIndex}), referenceSize) || ...
            ~isequal(size(udMatrices{methodIndex}), referenceSize)
        error('Inconsistent control-input matrix size in scenario %s.', scenarioId);
    end
end
end

function drawFaultLine(faultTime)
limits = ylim;
plot([faultTime faultTime], [-1.5 1.5], '--k', 'LineWidth', 1, ...
    'HandleVisibility', 'off');
ylim([min(limits(1), -1) max(limits(2), 1)]);
end
