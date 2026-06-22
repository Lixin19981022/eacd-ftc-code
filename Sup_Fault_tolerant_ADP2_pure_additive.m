function results = Sup_Fault_tolerant_ADP2_pure_additive()
% Scenario entry point for pure additive actuator fault simulations.
% The multiplicative coefficient is fixed at alpha = 1, and only the bias
% fault coefficient beta is estimated and used for event-triggering.
% 本文件只负责定义“无乘性故障、纯偏置故障”的场景参数；
% 具体仿真流程、指标统计和结果保存均复用 Sup_Fault_tolerant_ADP2_scenarios.m。

scenario = struct();
scenario.id = 'pure_additive';
scenario.alpha = 1;
scenario.beta = 0.3;
% 纯偏置故障：alpha 和 alphaEstimate 固定为 1，只更新 betaEstimate。
scenario.updateAlpha = false;
scenario.updateBeta = true;
% 事件触发条件只考虑偏置故障估计变化，不包含 alpha 项。
scenario.triggerOnAlpha = false;
scenario.triggerOnBeta = true;
scenario.triggerAlphaThreshold = 0.05;
scenario.triggerBetaThreshold = 0.02;
scenario.faultTime = 60;
scenario.numSteps = 150;

% 结果会保存到 Results/pure_additive/，不会覆盖纯乘性场景结果。
results = Sup_Fault_tolerant_ADP2_scenarios(scenario);

end
