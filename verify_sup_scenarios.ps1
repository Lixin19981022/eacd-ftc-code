$ErrorActionPreference = "Stop"

$scriptPath = Join-Path $PSScriptRoot "Sup_Fault_tolerant_ADP2_scenarios.m"
if (-not (Test-Path -LiteralPath $scriptPath)) {
    throw "Missing Sup_Fault_tolerant_ADP2_scenarios.m"
}

$content = Get-Content -LiteralPath $scriptPath -Raw -Encoding UTF8

$requiredPatterns = @(
    "scenario.id = 'pure_multiplicative'",
    "scenario.alpha = 0.5",
    "scenario.beta = 0",
    "scenario.updateAlpha = true",
    "scenario.updateBeta = false",
    "scenario.triggerOnAlpha = true",
    "scenario.triggerOnBeta = false",
    "scenario.triggerAlphaThreshold = 0.05",
    "scenario.triggerBetaThreshold = 0.02",
    "% alphaEstimate = alphaEstimate - learnRateAlpha * dErrorAlpha",
    "% betaEstimate = betaEstimate - learnRateBeta * dErrorBeta",
    "isFaultEstimateConverged",
    "shouldUpdatePolicy",
    "normalizeFaultEstimatesForScenario",
    "method.id = 'ACD_OTC'",
    "method.id = 'ACD_FTC'",
    "method.id = 'EACD_FTC'",
    "outputDir = fullfile",
    "computeMetrics",
    "onlineUpdateCount",
    "save(fullfile"
)

foreach ($pattern in $requiredPatterns) {
    if ($content -notlike "*$pattern*") {
        throw "Missing expected pattern: $pattern"
    }
}

if ($content -like "*actualState = controlledsystem2(x0, actualAlpha * ux + actualBeta)*") {
    throw "Fault estimator should use measured next-state data, not true fault parameters"
}

$normalizationPattern = '[alphaEstimate, betaEstimate] = normalizeFaultEstimatesForScenario('
if (-not $content.Contains($normalizationPattern)) {
    throw "Fault estimates should be normalized after estimation"
}

$forbiddenMultiplicativePatterns = @(
    "abs(previousBetaEstimate - betaEstimate) > method.triggerBetaThreshold",
    "&& abs(betaEstimate - scenario.beta) <= estimationTolerance"
)

foreach ($pattern in $forbiddenMultiplicativePatterns) {
    if ($content -like "*$pattern*") {
        throw "Pure multiplicative scenario still contains forbidden beta-dependent logic: $pattern"
    }
}

$biasScriptPath = Join-Path $PSScriptRoot "Sup_Fault_tolerant_ADP2_pure_additive.m"
if (-not (Test-Path -LiteralPath $biasScriptPath)) {
    throw "Missing Sup_Fault_tolerant_ADP2_pure_additive.m"
}

$biasContent = Get-Content -LiteralPath $biasScriptPath -Raw -Encoding UTF8

$requiredBiasPatterns = @(
    "function results = Sup_Fault_tolerant_ADP2_pure_additive()",
    "scenario.id = 'pure_additive'",
    "scenario.alpha = 1",
    "scenario.beta = 0.3",
    "scenario.updateAlpha = false",
    "scenario.updateBeta = true",
    "scenario.triggerOnAlpha = false",
    "scenario.triggerOnBeta = true",
    "scenario.triggerAlphaThreshold = 0.05",
    "scenario.triggerBetaThreshold = 0.02",
    "Sup_Fault_tolerant_ADP2_scenarios(scenario)"
)

foreach ($pattern in $requiredBiasPatterns) {
    if ($biasContent -notlike "*$pattern*") {
        throw "Missing expected pure-additive pattern: $pattern"
    }
}

$forbiddenBiasPatterns = @(
    "abs(previousAlphaEstimate - alphaEstimate) > method.triggerAlphaThreshold",
    "abs(alphaEstimate - scenario.alpha) <= estimationTolerance &&"
)

foreach ($pattern in $forbiddenBiasPatterns) {
    if ($biasContent -like "*$pattern*") {
        throw "Pure additive scenario still contains forbidden alpha-dependent logic: $pattern"
    }
}

$hybridScriptPath = Join-Path $PSScriptRoot "Sup_Fault_tolerant_ADP2_hybrid.m"
if (-not (Test-Path -LiteralPath $hybridScriptPath)) {
    throw "Missing Sup_Fault_tolerant_ADP2_hybrid.m"
}

$hybridContent = Get-Content -LiteralPath $hybridScriptPath -Raw -Encoding UTF8

$requiredHybridPatterns = @(
    "function results = Sup_Fault_tolerant_ADP2_hybrid()",
    "scenario.id = 'hybrid'",
    "scenario.alpha = 0.5",
    "scenario.beta = 0.3",
    "scenario.updateAlpha = true",
    "scenario.updateBeta = true",
    "scenario.triggerOnAlpha = true",
    "scenario.triggerOnBeta = true",
    "scenario.triggerAlphaThreshold = 0.05",
    "scenario.triggerBetaThreshold = 0.02",
    "Sup_Fault_tolerant_ADP2_scenarios(scenario)"
)

foreach ($pattern in $requiredHybridPatterns) {
    if ($hybridContent -notlike "*$pattern*") {
        throw "Missing expected hybrid pattern: $pattern"
    }
}

Write-Output "Supplementary scenario static checks passed."
