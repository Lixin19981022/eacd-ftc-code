function results = Sup_Fault_tolerant_ADP2_hybrid()
% Scenario entry point for multiplicative-additive hybrid actuator faults.
% 本文件只负责定义“乘性-偏置混合故障”的场景参数；
% 具体仿真流程、指标统计和结果保存均复用 Sup_Fault_tolerant_ADP2_scenarios.m。

scenario = struct();
scenario.id = 'hybrid';
scenario.alpha = 0.5;
scenario.beta = 0.3;
% 混合故障：alphaEstimate 和 betaEstimate 均参与在线估计。
scenario.updateAlpha = true;
scenario.updateBeta = true;
% 混合场景的事件触发条件为：
% abs(alphaEstimate - previousAlphaEstimate) > 0.05 ||
% abs(betaEstimate - previousBetaEstimate) > 0.02。
scenario.triggerOnAlpha = true;
scenario.triggerOnBeta = true;
scenario.triggerAlphaThreshold = 0.05;
scenario.triggerBetaThreshold = 0.02;
scenario.faultTime = 60;
scenario.numSteps = 150;

% 结果会保存到 Results/hybrid/，不会覆盖两个单一故障场景结果。
results = Sup_Fault_tolerant_ADP2_scenarios(scenario);

end
