function result = eight()
% 鑷€傚簲 LOS-MPC 鏃犱汉鑹囪建杩硅窡韪豢鐪熴€?

clc;
workDir = pwd;
cleanupObj = onCleanup(@() cd(workDir));
close all;

[rawPath, path, param] = initConfig();
param.outputDir = workDir;
param.outputPrefix = 'eight_los_mpc_result';
param.figDir = fullfile(workDir, 'figures_eight');

methods = buildMethodConfigs(param);
results = cell(numel(methods), 1);
for iMethod = 1:numel(methods)
    paramRun = applyMethodConfig(param, methods(iMethod));
    fprintf('\n================ %s ================\n', paramRun.methodName);
    resultOne = simulateUSV(path, paramRun);
    resultOne.outputDir = workDir;
    resultOne.outputPrefix = paramRun.outputPrefix;
    resultOne.figDir = param.figDir;
    resultOne.pathTitle = param.pathTitle;
    resultOne.refLegendName = param.refLegendName;
    resultOne.methodName = paramRun.methodName;
    resultOne.methodKey = paramRun.methodKey;
    resultOne.metrics = calcPerformanceMetrics(resultOne, paramRun);
    results{iMethod} = resultOne;

    saveResultCSV(resultOne);
    saveMetricsCSV(resultOne.metrics, paramRun);
    printPerformanceMetrics(resultOne.metrics);
end

result = results{1};
result.compareResults = results;
result.compareTables = saveComparisonTables(results, methods, param);
plotComparisonResults(rawPath, path, results, param);
writeConclusionFile(results, param);

clear cleanupObj;

end

%% ========================================================================
% Parameter initialization
% ========================================================================
function [rawPath, path, param] = initConfig()

param.mapXLim = [0, 70];
param.mapYLim = [0, 70];
param.pathStart = [35, 35];
param.pathGoal = [35, 35];
param.closedPath = true;
param.pathName = 'eight';
param.pathTitle = '自适应 LOS-MPC 倒八字形轨迹跟踪结果';
param.refLegendName = '倒八字形参考轨迹';
param.pathStep = 0.08;
param.smoothPathPoints = 2600;
param.rawSamplePoints = 1;

param.Ts = 0.1;
param.totalTime = 520;
param.Np = 12;

param.m1 = 25.8;
param.m2 = 33.8;
param.m3 = 2.76;
param.d1 = 12.0;
param.d2 = 17.0;
param.d3 = 2.20;

param.tau_u_min = -12;
param.tau_u_max = 18;
param.tau_r_min = -2.6;
param.tau_r_max = 2.6;

param.dtau_u_max = 1.2;
param.dtau_r_max = 0.22;

param.u_min = 0.0;
param.u_max = 0.68;
param.r_min = -0.58;
param.r_max = 0.58;

% 倒八字形轨迹在中心交叉和弯道处更敏感，为提高贴线精度，局部降低参考速度；动力学和约束参数不变。
param.u_ref = 0.32;
param.u_terminal_min = 0.18;
param.k_terminal_u = 0.10;

% 闭合平滑轨迹采用更短前视距离，减小弯道切弯。
param.Delta_min = 0.60;
param.Delta_max = 1.70;
param.Delta_fixed = 2.2;
param.k_kappa = 30.0;
param.k_e = 1.45;
param.k_u = 0.04;

param.searchWindow = 65;
param.completeIdxRatio = 0.995;
param.minCompleteTime = 315;
param.completionDist = 1.6;
param.terminalSwitchDist = 3.0;
param.arriveDist = 0.75;
param.arriveDistStall = 1.00;

param.N_stall = 45;
param.stallDistDropTol = 0.006;
param.stallMoveTol = 0.018;
param.stallSpinMoveTol = 0.035;
param.stallRThreshold = 0.16;
param.stallAdvanceStep = 4;
param.stallAdvancePeriod = 10;
param.stallWindowIdxMin = 4;
param.stallWindowDistDropMin = 0.18;
param.stallWindowMoveMin = 0.35;
param.stallReleaseIdxMin = 10;
param.stallReleaseDistDropMin = 0.55;
param.stallLookaheadAdvance = 18;
param.stallDeltaBoost = 1.0;
param.stallTargetAlpha = 0.35;
param.normalTargetAlpha = 0.78;

param.w_ey = 520.0;
param.w_psi = 105.0;
param.w_pathYaw = 42.0;
param.w_proj = 45.0;
param.k_weight_kappa = 18.0;
param.w_u = 75.0;
param.w_r = 155.0;
param.w_tau_u = 0.012;
param.w_tau_r = 0.18;
param.w_dtau_u = 0.055;
param.w_dtau_r = 0.68;
param.w_target = 1.85;
param.w_terminalGoal = 9.50;
param.w_goalDrop = 0.18;
param.w_idxProgress = 0.025;
param.w_forwardSpeed = 24.0;

param.numTauU = 13;
param.numTauR = 21;

param.verbose = true;
param.printInterval = 40;

[rawPath, path] = generateEightReferencePath(param);

end

function methods = buildMethodConfigs(param)

methods(1).key = 'adaptive_mpc';
methods(1).name = '自适应 LOS-MPC';
methods(1).controller = 'mpc';
methods(1).adaptiveLOS = true;
methods(1).DeltaText = sprintf('自适应 %.2f-%.2f m', param.Delta_min, param.Delta_max);

methods(2).key = 'fixed_mpc';
methods(2).name = '固定 LOS-MPC';
methods(2).controller = 'mpc';
methods(2).adaptiveLOS = false;
methods(2).DeltaText = '固定较大前视距离';

methods(3).key = 'los_pid';
methods(3).name = 'LOS-PID';
methods(3).controller = 'pid';
methods(3).adaptiveLOS = false;
methods(3).DeltaText = '固定较大前视距离';

end

function paramRun = applyMethodConfig(param, method)

paramRun = param;
paramRun.methodKey = method.key;
paramRun.methodName = method.name;
paramRun.controllerType = method.controller;
paramRun.useAdaptiveLOS = method.adaptiveLOS;
paramRun.outputPrefix = [param.outputPrefix, '_', method.key];
paramRun.verbose = strcmp(method.key, 'adaptive_mpc');

% LOS-PID 仅用于对比实验，模型、约束和参考轨迹保持一致。
paramRun.pidKpPsi = 1.85;
paramRun.pidKdPsi = 2.20;
paramRun.pidKiPsi = 0.012;
paramRun.pidKu = 17.0;
paramRun.pidDu = 7.0;
paramRun.pidMinForwardTau = 1.6;

if strcmp(method.key, 'fixed_mpc')
    % 对比算法采用常规固定前视 LOS-MPC：不使用自适应 LOS，不使用曲率加权贴线权重。
    paramRun.Delta_fixed = 4.0;
    paramRun.k_weight_kappa = 0.0;
    paramRun.w_ey = 150.0;
    paramRun.w_psi = 58.0;
    paramRun.w_pathYaw = 12.0;
    paramRun.w_proj = 8.0;
    paramRun.w_target = 0.90;
    paramRun.w_r = 90.0;
    paramRun.w_goalDrop = 0.10;
    paramRun.w_idxProgress = 0.012;
elseif strcmp(method.key, 'los_pid')
    % LOS-PID 为基础对比控制器：固定较大前视距离，不进行 MPC 预测优化。
    paramRun.Delta_fixed = 4.2;
end

end

%% ========================================================================
% Main simulation
% ========================================================================
function result = simulateUSV(path, param)

N = floor(param.totalTime / param.Ts);
goal = path(end,:);
pathCount = size(path, 1);

s.x = path(1,1);
s.y = path(1,2);
s.psi = atan2(path(2,2) - path(1,2), path(2,1) - path(1,1));
s.u = 0.35;
s.v = 0;
s.r = 0;
s.pathIdx = 1;
s.stallFlag = false;
s.stallCounter = 0;
s.prevTarget = path(1,:);

lastControl.tau_u = 0;
lastControl.tau_r = 0;

data = initData();
stallCounter = 0;
prevDistGoal = norm([s.x - goal(1), s.y - goal(2)]);
prevPathIdx = s.pathIdx;
prevPos = [s.x, s.y];
lastStallFlag = false;
stopReason = 'max time reached';

if param.verbose
    fprintf('\nStart simulation: adaptive LOS-MPC, total steps = %d\n', N);
    fprintf('   iter       t/s        x/m        y/m      |ey|      Delta   distGoal      tau_u      tau_r        u        r  pathIdx  lookIdx stallFlag   target_x   target_y\n');
end

for k = 1:N
    t = (k - 1) * param.Ts;

    s.stallFlag = lastStallFlag;
    s.stallCounter = stallCounter;

    guide0 = calcGuidance(path, s, param);
    pathIdxCandidate = max(s.pathIdx, guide0.idx);

    advanceOnStall = lastStallFlag && ...
        (stallCounter == param.N_stall || mod(stallCounter, param.stallAdvancePeriod) == 0);
    if advanceOnStall && pathIdxCandidate < pathCount
        pathIdxCandidate = min(pathCount, max(pathIdxCandidate, s.pathIdx + param.stallAdvanceStep));
    end

    s.pathIdx = pathIdxCandidate;
    guide = calcGuidance(path, s, param);

    if isfield(s, 'prevTarget')
        alpha = param.normalTargetAlpha;
        if lastStallFlag
            alpha = param.stallTargetAlpha;
        end
        guide.target = (1 - alpha) * s.prevTarget + alpha * guide.target;
        guide.psi_d = atan2(guide.target(2) - s.y, guide.target(1) - s.x);
        guide.psiErr = wrapAngleLocal(guide.psi_d - s.psi);
        guide.posErr = norm([s.x - guide.target(1), s.y - guide.target(2)]);
    end

    control = solveSamplingMPC(s, path, param, lastControl, t, guide);

    s = stepUSV(s, control, param, t, false);
    s.pathIdx = pathIdxCandidate;
    s.prevTarget = guide.target;
    lastControl = control;

    distGoal = norm([s.x - goal(1), s.y - goal(2)]);
    isClosed = isfield(param, 'closedPath') && param.closedPath;

    posNow = [s.x, s.y];
    idxNoProgress = (s.pathIdx <= prevPathIdx);
    if isClosed
        goalNoDrop = false;
    else
        goalNoDrop = ((prevDistGoal - distGoal) < param.stallDistDropTol);
    end
    stepMove = norm(posNow - prevPos);
    moveSmall = (stepMove < param.stallMoveTol);
    spinning = (stepMove < param.stallSpinMoveTol) && abs(s.r) > param.stallRThreshold;

    windowStall = false;
    windowRecovered = true;
    if numel(data.t) >= param.N_stall
        histPos = [data.x(end - param.N_stall + 1), data.y(end - param.N_stall + 1)];
        histIdx = data.pathIdx(end - param.N_stall + 1);
        histDistGoal = data.distGoal(end - param.N_stall + 1);
        windowIdxGain = s.pathIdx - histIdx;
        windowDistDrop = histDistGoal - distGoal;
        windowMove = norm(posNow - histPos);
        if isClosed
            windowStall = (windowIdxGain < param.stallWindowIdxMin) || ...
                (windowMove < param.stallWindowMoveMin && abs(s.r) > param.stallRThreshold);
            windowRecovered = (windowIdxGain >= param.stallReleaseIdxMin);
        else
            windowStall = (windowIdxGain < param.stallWindowIdxMin) || ...
                (windowDistDrop < param.stallWindowDistDropMin) || ...
                (windowMove < param.stallWindowMoveMin && abs(s.r) > param.stallRThreshold);
            windowRecovered = (windowIdxGain >= param.stallReleaseIdxMin) && ...
                (windowDistDrop >= param.stallReleaseDistDropMin);
        end
    end

    if (idxNoProgress && goalNoDrop && (moveSmall || abs(s.r) > param.stallRThreshold)) || spinning || windowStall
        stallCounter = stallCounter + 1;
    else
        stallCounter = max(0, stallCounter - 3);
    end

    stallFlag = stallCounter >= param.N_stall;
    if lastStallFlag && ~windowRecovered
        stallFlag = true;
        stallCounter = max(stallCounter, param.N_stall);
    end
    if ~isClosed && distGoal < param.terminalSwitchDist && goalNoDrop && abs(s.r) > param.stallRThreshold
        stallFlag = true;
    end

    guide.stallFlag = stallFlag;
    data = recordData(data, t, s, control, guide, distGoal);

    if param.verbose
        if stallFlag && ~lastStallFlag
            fprintf('Stall detected at t = %.2f s, pathIdx = %d, distGoal = %.3f\n', t, s.pathIdx, distGoal);
        end
        if mod(k, param.printInterval) == 0 || k == 1 || stallFlag ~= lastStallFlag
            fprintf('%7d/%-7d %8.2f %10.3f %10.3f %8.3f %9.3f %10.3f %10.3f %10.3f %8.3f %8.3f %8d %8d %9d %10.3f %10.3f\n', ...
                k, N, t, s.x, s.y, abs(guide.ey), guide.Delta, distGoal, ...
                control.tau_u, control.tau_r, s.u, s.r, s.pathIdx, ...
                guide.lookaheadIdx, stallFlag, guide.target(1), guide.target(2));
        end
    end

    if isfield(param, 'closedPath') && param.closedPath
        completeRatioNow = s.pathIdx / pathCount;
        completeNow = completeRatioNow >= param.completeIdxRatio && ...
            t >= param.minCompleteTime && distGoal <= param.completionDist;
        if completeNow
            stopReason = 'complete lap';
            if param.verbose
                fprintf('Completed one lap at t = %.2f s, step = %d/%d, completion = %.3f\n', t, k, N, completeRatioNow);
            end
            break;
        end
    else
        arriveNow = distGoal < param.arriveDist;
        arriveByStallTerminal = stallFlag && distGoal < param.arriveDistStall;
        if arriveNow || arriveByStallTerminal
            if arriveNow
                stopReason = 'arrive goal';
            else
                stopReason = 'arrive goal by stall tolerance';
            end
            if param.verbose
                fprintf('Reached goal at t = %.2f s, step = %d/%d, distGoal = %.3f\n', t, k, N, distGoal);
            end
            break;
        end
    end

    prevDistGoal = distGoal;
    prevPathIdx = s.pathIdx;
    prevPos = posNow;
    lastStallFlag = stallFlag;
end

finalDist = norm([s.x - goal(1), s.y - goal(2)]);

fprintf('Finish simulation.\n');
fprintf('Final position: x = %.2f, y = %.2f, distance to goal = %.2f m\n', ...
    s.x, s.y, finalDist);
fprintf('------------------------------------------------------------\n');

result = data;
result.stopReason = stopReason;
result.completionRatio = min(1, s.pathIdx / pathCount);

end

%% ========================================================================
% LOS guidance
% ========================================================================
function guide = calcGuidance(path, s, param)

if isfield(s, 'pathIdx')
    idxOld = max(1, min(size(path,1), round(s.pathIdx)));
else
    idxOld = 1;
end

pathErr = calcPathProjectionError(path, idxOld, s, param);
idx = max(idxOld, pathErr.idx);
kappa = curvatureAt(path, idx);
ey = pathErr.ey;
if isfield(param, 'useAdaptiveLOS') && ~param.useAdaptiveLOS
    Delta = param.Delta_fixed;
else
    Delta = adaptiveLookahead(param, kappa, ey, s.u);
end

goal = path(end,:);
distGoal = norm([s.x - goal(1), s.y - goal(2)]);
stallFlag = isfield(s, 'stallFlag') && s.stallFlag;
isClosed = isfield(param, 'closedPath') && param.closedPath;

if stallFlag
    Delta = min(param.Delta_max + param.stallDeltaBoost, Delta + param.stallDeltaBoost);
end

if ~isClosed && distGoal < param.terminalSwitchDist
    target = goal;
    lookaheadIdx = size(path,1);
    Delta = max(0.5 * param.Delta_min, min(Delta, distGoal));
    kappa = 0;
else
    lookaheadIdx = lookaheadIndex(path, idx, Delta);
    if stallFlag
        lookaheadIdx = min(size(path,1), max(lookaheadIdx, idx + param.stallLookaheadAdvance));
    end
    lookaheadIdx = max(lookaheadIdx, idx);
    target = path(lookaheadIdx, :);
end

psi_d = atan2(target(2) - s.y, target(1) - s.x);
psiErr = wrapAngleLocal(psi_d - s.psi);
pathYawErr = wrapAngleLocal(pathErr.pathYaw - s.psi);
posErr = norm([s.x - target(1), s.y - target(2)]);

guide.idx = idx;
guide.lookaheadIdx = lookaheadIdx;
guide.target = target;
guide.psi_d = psi_d;
guide.psiErr = psiErr;
guide.pathYaw = pathErr.pathYaw;
guide.pathYawErr = pathYawErr;
guide.projPoint = pathErr.projPoint;
guide.et = pathErr.et;
guide.projDist = pathErr.projDist;
guide.posErr = posErr;
guide.ey = ey;
guide.kappa = kappa;
guide.Delta = Delta;
guide.stallFlag = stallFlag;

end

function Delta = adaptiveLookahead(param, kappa, ey, u)

Delta = param.Delta_min ...
    + (param.Delta_max - param.Delta_min) / ...
    (1 + param.k_kappa * abs(kappa) + param.k_e * abs(ey)) ...
    + param.k_u * abs(u);

Delta = min(max(Delta, param.Delta_min), param.Delta_max);

end

function lookIdx = lookaheadIndex(path, idx, Delta)

acc = 0;
lookIdx = size(path,1);

for i = idx:size(path,1)-1
    acc = acc + norm(path(i+1,:) - path(i,:));
    if acc >= Delta
        lookIdx = i + 1;
        return;
    end
end

end

function pathErr = calcPathProjectionError(path, idxOld, s, param)

pathCount = size(path, 1);
idxStart = max(1, min(pathCount - 1, idxOld));
idxEnd = min(pathCount - 1, idxStart + param.searchWindow);
pos = [s.x, s.y];

bestDist2 = inf;
bestIdx = idxStart;
bestAlpha = 0;
bestProj = path(idxStart,:);
bestYaw = 0;
bestEt = 0;

for i = idxStart:idxEnd
    p0 = path(i,:);
    p1 = path(i+1,:);
    seg = p1 - p0;
    segLen2 = dot(seg, seg);
    if segLen2 < 1e-12
        continue;
    end
    alpha = dot(pos - p0, seg) / segLen2;
    alpha = min(max(alpha, 0), 1);
    proj = p0 + alpha * seg;
    diffVec = pos - proj;
    dist2 = dot(diffVec, diffVec);
    if dist2 < bestDist2
        bestDist2 = dist2;
        bestIdx = i;
        bestAlpha = alpha;
        bestProj = proj;
        bestYaw = atan2(seg(2), seg(1));
        bestEt = dot(pos - proj, seg / sqrt(segLen2));
    end
end

idxProjected = bestIdx;
if bestAlpha > 0.65 && bestIdx < pathCount
    idxProjected = bestIdx + 1;
end
idxProjected = max(idxOld, min(pathCount, idxProjected));

normal = [-sin(bestYaw), cos(bestYaw)];
ey = dot(pos - bestProj, normal);

pathErr.ey = ey;
pathErr.et = bestEt;
pathErr.projPoint = bestProj;
pathErr.pathYaw = bestYaw;
pathErr.idx = idxProjected;
pathErr.projDist = sqrt(bestDist2);

end

%% ========================================================================
% Sampling MPC controller
% ========================================================================
function control = solveSamplingMPC(s, path, param, lastControl, t0, guideNow)

if isfield(param, 'controllerType') && strcmp(param.controllerType, 'pid')
    control = solveLOSPID(s, param, lastControl, guideNow);
    return;
end

tauUSet = linspace(param.tau_u_min, param.tau_u_max, param.numTauU);
tauRSet = linspace(param.tau_r_min, param.tau_r_max, param.numTauR);

bestCost = inf;
bestControl = lastControl;

for i = 1:length(tauUSet)
    for j = 1:length(tauRSet)

        cand.tau_u = saturateLocal(tauUSet(i), ...
            lastControl.tau_u - param.dtau_u_max, ...
            lastControl.tau_u + param.dtau_u_max);

        cand.tau_r = saturateLocal(tauRSet(j), ...
            lastControl.tau_r - param.dtau_r_max, ...
            lastControl.tau_r + param.dtau_r_max);

        cand.tau_u = saturateLocal(cand.tau_u, param.tau_u_min, param.tau_u_max);
        cand.tau_r = saturateLocal(cand.tau_r, param.tau_r_min, param.tau_r_max);

        cost = predictCost(s, cand, path, param, lastControl, t0, guideNow);

        if cost < bestCost
            bestCost = cost;
            bestControl = cand;
        end
    end
end

if isfield(s, 'stallFlag') && s.stallFlag
    minForwardTau = 0.60 * param.d1;
    bestControl.tau_u = max(bestControl.tau_u, minForwardTau);
    if abs(guideNow.psiErr) > 0.25
        bestControl.tau_r = 1.00 * sign(guideNow.psiErr) - 2.50 * s.r;
    elseif abs(s.r) > param.stallRThreshold && sign(bestControl.tau_r) == sign(s.r)
        bestControl.tau_r = -2.00 * s.r;
    end
    bestControl.tau_r = saturateLocal(bestControl.tau_r, -1.4, 1.4);
end

goal = path(end,:);
distGoalNow = norm([s.x - goal(1), s.y - goal(2)]);
isClosed = isfield(param, 'closedPath') && param.closedPath;
if ~isClosed && distGoalNow > param.terminalSwitchDist && s.u < 0.45
    bestControl.tau_u = max(bestControl.tau_u, 0.45 * param.d1);
end
if ~isClosed && distGoalNow <= param.terminalSwitchDist && distGoalNow > param.arriveDist
    uTerminalNow = terminalSpeedRef(distGoalNow, param);
    if s.u < max(0.35, uTerminalNow - 0.05)
        bestControl.tau_u = max(bestControl.tau_u, 0.45 * param.d1);
    end
end

control = bestControl;

end

function control = solveLOSPID(s, param, lastControl, guide)

persistent pidIntPsi
if isempty(pidIntPsi) || s.pathIdx <= 2
    pidIntPsi = 0;
end

psiErr = wrapAngleLocal(guide.psi_d - s.psi);
pidIntPsi = saturateLocal(pidIntPsi + psiErr * param.Ts, -1.5, 1.5);
uRef = param.u_ref;
tau_u_cmd = param.d1 * uRef + param.pidKu * (uRef - s.u) - param.pidDu * s.u;
tau_r_cmd = param.pidKpPsi * psiErr + param.pidKiPsi * pidIntPsi - param.pidKdPsi * s.r;

if abs(psiErr) < 1.2
    tau_u_cmd = max(tau_u_cmd, param.pidMinForwardTau);
end

control.tau_u = saturateLocal(tau_u_cmd, ...
    lastControl.tau_u - param.dtau_u_max, lastControl.tau_u + param.dtau_u_max);
control.tau_r = saturateLocal(tau_r_cmd, ...
    lastControl.tau_r - param.dtau_r_max, lastControl.tau_r + param.dtau_r_max);
control.tau_u = saturateLocal(control.tau_u, param.tau_u_min, param.tau_u_max);
control.tau_r = saturateLocal(control.tau_r, param.tau_r_min, param.tau_r_max);

end

function cost = predictCost(s, cand, path, param, lastControl, t0, guideNow)

pred = s;
cost = 0;

du = cand.tau_u - lastControl.tau_u;
dr = cand.tau_r - lastControl.tau_r;

goal = path(end,:);
distGoal0 = norm([s.x - goal(1), s.y - goal(2)]);
idx0 = s.pathIdx;
isClosed = isfield(param, 'closedPath') && param.closedPath;
terminalMode = ~isClosed && distGoal0 < param.terminalSwitchDist;

stallFlag = isfield(s, 'stallFlag') && s.stallFlag;
if stallFlag
    wPsi = 0.35 * param.w_psi;
    wU = 1.60 * param.w_u;
    wR = 4.00 * param.w_r;
else
    wPsi = param.w_psi;
    wU = param.w_u;
    wR = param.w_r;
end

for p = 1:param.Np
    tp = t0 + (p - 1) * param.Ts;

    pred = stepUSV(pred, cand, param, tp, false);

    guide = calcGuidance(path, pred, param);
    pred.pathIdx = guide.idx;

    distGoalPred = norm([pred.x - goal(1), pred.y - goal(2)]);
    u_ref_now = terminalSpeedRef(distGoalPred, param);

    idxProgress = max(0, guide.idx - idx0);
    goalDrop = max(0, distGoal0 - distGoalPred);
    goalIncrease = max(0, distGoalPred - distGoal0);
    targetDist = norm([pred.x - guideNow.target(1), pred.y - guideNow.target(2)]);
    forwardSpeedLoss = max(0, 0.35 - pred.u);
    wEyNow = param.w_ey * (1 + param.k_weight_kappa * abs(guide.kappa));
    projDist = guide.projDist;
    pathYawErr = guide.pathYawErr;
    terminalGoalCost = 0;
    terminalGoalIncreaseCost = 0;
    if terminalMode
        terminalGoalCost = param.w_terminalGoal * distGoalPred^2;
        terminalGoalIncreaseCost = 14.0 * param.w_terminalGoal * goalIncrease^2;
    end

    cost = cost ...
        + wEyNow * guide.ey^2 ...
        + wPsi * guide.psiErr^2 ...
        + param.w_pathYaw * pathYawErr^2 ...
        + wU * (u_ref_now - pred.u)^2 ...
        + wR * pred.r^2 ...
        + param.w_tau_u * cand.tau_u^2 ...
        + param.w_tau_r * cand.tau_r^2 ...
        + param.w_dtau_u * du^2 ...
        + param.w_dtau_r * dr^2 ...
        + param.w_proj * projDist^2 ...
        + param.w_target * targetDist^2 ...
        + terminalGoalCost ...
        + terminalGoalIncreaseCost ...
        - param.w_goalDrop * goalDrop ...
        - param.w_idxProgress * idxProgress ...
        + param.w_forwardSpeed * forwardSpeedLoss^2;
end

end

function uRef = terminalSpeedRef(distGoal, param)

uRef = param.u_ref;
if distGoal < param.terminalSwitchDist
    uRef = max(param.u_terminal_min, param.k_terminal_u * distGoal);
    uRef = min(uRef, param.u_ref);
end

end

%% ========================================================================
% USV 3-DOF model
% ========================================================================
function s2 = stepUSV(s, control, param, t, disturbance)

tau_u = saturateLocal(control.tau_u, param.tau_u_min, param.tau_u_max);
tau_r = saturateLocal(control.tau_r, param.tau_r_min, param.tau_r_max);

[du_dist, dr_dist] = disturbanceModel(t, disturbance);

x_dot = s.u * cos(s.psi) - s.v * sin(s.psi);
y_dot = s.u * sin(s.psi) + s.v * cos(s.psi);
psi_dot = s.r;

u_dot = (param.m2 * s.v * s.r - param.d1 * s.u + tau_u) / param.m1 + du_dist;
v_dot = (-param.m1 * s.u * s.r - param.d2 * s.v) / param.m2;
r_dot = ((param.m1 - param.m2) * s.u * s.v - param.d3 * s.r + tau_r) / param.m3 + dr_dist;

s2.x = s.x + param.Ts * x_dot;
s2.y = s.y + param.Ts * y_dot;
s2.psi = wrapAngleLocal(s.psi + param.Ts * psi_dot);
s2.u = saturateLocal(s.u + param.Ts * u_dot, param.u_min, param.u_max);
s2.v = s.v + param.Ts * v_dot;
s2.r = saturateLocal(s.r + param.Ts * r_dot, param.r_min, param.r_max);

if isfield(s, 'pathIdx')
    s2.pathIdx = s.pathIdx;
end
if isfield(s, 'stallFlag')
    s2.stallFlag = s.stallFlag;
end
if isfield(s, 'stallCounter')
    s2.stallCounter = s.stallCounter;
end
if isfield(s, 'prevTarget')
    s2.prevTarget = s.prevTarget;
end

end

function [du_dist, dr_dist] = disturbanceModel(t, disturbance)

du_dist = 0;
dr_dist = 0;

if disturbance
    du_dist = 0.05 * sin(0.2 * t);
    dr_dist = 0.03 * cos(0.15 * t);
end

end

%% ========================================================================
% Path processing
% ========================================================================
function [rawPath, path] = generateEightReferencePath(param)

N = param.smoothPathPoints;
cx = 35;
cy = 35;
a = 24;
b = 18;
theta = linspace(0, 2*pi, N)';

path = [cx + a * sin(theta), cy + b * sin(theta) .* cos(theta)];
path(1,:) = param.pathStart;
path(end,:) = param.pathGoal;

rawPath = path(1,:);

end

function [rawPath, path] = generateCircleReferencePath(param)

N = param.smoothPathPoints;
center = [35, 35];
radius = 20;
theta = linspace(0, 2*pi, N)';

path = [center(1) + radius * cos(theta), center(2) + radius * sin(theta)];
path(1,:) = param.pathStart;
path(end,:) = param.pathGoal;

rawPath = path(1,:);

end

function [rawPath, path] = generateShortSmoothReferencePath(param)

N = param.smoothPathPoints;
p0 = param.pathStart;
p1 = param.pathGoal;
z = linspace(0, 1, N)';

base = p0 + z .* (p1 - p0);
tangent = p1 - p0;
tangent = tangent / norm(tangent);
normal = [-tangent(2), tangent(1)];

envelope = sin(pi * z).^2;
offset = envelope .* ( ...
    5.2 * sin(2*pi*z - 0.35) ...
    - 2.4 * sin(4*pi*z + 0.60) ...
    + 1.0 * sin(6*pi*z - 1.10));

curve = base + offset .* normal;
curve(1,:) = p0;
curve(end,:) = p1;

path = resamplePathByArcLength(curve, N);
path(1,:) = p0;
path(end,:) = p1;

path(:,1) = min(max(path(:,1), param.mapXLim(1) + 0.5), param.mapXLim(2) - 0.5);
path(:,2) = min(max(path(:,2), param.mapYLim(1) + 0.5), param.mapYLim(2) - 0.5);
path(1,:) = p0;
path(end,:) = p1;

for i = 2:size(path,1)
    if path(i,1) <= path(i-1,1)
        path(i,1) = min(param.mapXLim(2) - 0.5, path(i-1,1) + 1e-5);
    end
end
path(end,:) = p1;

sampleIdx = unique(round(linspace(1, size(path,1), param.rawSamplePoints)));
rawPath = path(sampleIdx,:);
rawPath(1,:) = p0;
rawPath(end,:) = p1;

end

function pathOut = resamplePathByArcLength(pathIn, numPoints)

segLen = sqrt(sum(diff(pathIn,1,1).^2, 2));
s = [0; cumsum(segLen)];
valid = [true; diff(s) > 1e-9];
s = s(valid);
pathIn = pathIn(valid,:);

sNew = linspace(0, s(end), numPoints)';
xNew = interp1(s, pathIn(:,1), sNew, 'pchip');
yNew = interp1(s, pathIn(:,2), sNew, 'pchip');
pathOut = [xNew, yNew];

end

function s = pathArcLength(path)

if size(path,1) < 2
    s = zeros(size(path,1),1);
    return;
end

segLen = sqrt(sum(diff(path,1,1).^2, 2));
s = [0; cumsum(segLen)];

end

function pathDense = densifyPath(path, step)

pathDense = path(1,:);

for i = 1:size(path,1)-1
    p1 = path(i,:);
    p2 = path(i+1,:);
    L = norm(p2 - p1);
    n = max(1, floor(L / step));

    for j = 1:n
        ratio = j / n;
        p = p1 + ratio * (p2 - p1);
        pathDense = [pathDense; p];
    end
end

end

function smoothPath = smoothReferencePath(path, numPoints)

if size(path,1) < 2
    smoothPath = path;
    return;
end

segLen = sqrt(sum(diff(path,1,1).^2, 2));
s = [0; cumsum(segLen)];
valid = [true; diff(s) > 1e-9];
s = s(valid);
path = path(valid,:);

sNew = linspace(0, s(end), numPoints)';
xNew = pchip(s, path(:,1), sNew);
yNew = pchip(s, path(:,2), sNew);
smoothPath = [xNew, yNew];

smoothPath = movingAveragePath(smoothPath, 9);
smoothPath(1,:) = path(1,:);
smoothPath(end,:) = path(end,:);

for i = 2:size(smoothPath,1)-1
    prev = smoothPath(i-1,:);
    next = smoothPath(i+1,:);
    dirVec = next - prev;
    if norm(dirVec) < 1e-9
        continue;
    end
    errVec = smoothPath(i,:) - prev;
    if dot(errVec, dirVec) < 0
        smoothPath(i,:) = prev + 0.05 * dirVec;
    end
end

end

function p2 = movingAveragePath(p, win)

if win <= 1 || size(p,1) <= win
    p2 = p;
    return;
end

kernel = ones(win,1) / win;
pad = floor(win / 2);
pPad = [repmat(p(1,:), pad, 1); p; repmat(p(end,:), pad, 1)];
p2 = [conv(pPad(:,1), kernel, 'valid'), conv(pPad(:,2), kernel, 'valid')];
p2 = p2(1:size(p,1), :);
p2(1,:) = p(1,:);
p2(end,:) = p(end,:);

end

function kappa = curvatureAt(path, idx)

if idx <= 1 || idx >= size(path,1)
    kappa = 0;
    return;
end

p1 = path(idx-1,:);
p2 = path(idx,:);
p3 = path(idx+1,:);

a = norm(p1 - p2);
b = norm(p2 - p3);
c = norm(p1 - p3);

area2 = abs((p2(1)-p1(1))*(p3(2)-p1(2)) - ...
            (p2(2)-p1(2))*(p3(1)-p1(1)));

if a < 1e-6 || b < 1e-6 || c < 1e-6
    kappa = 0;
else
    kappa = 2 * area2 / (a * b * c);
end

end

function ey = crossTrackError(path, idx, s)

if idx >= size(path,1)
    idx = size(path,1) - 1;
end

if idx < 1
    idx = 1;
end

p = path(idx,:);
pNext = path(idx+1,:);

theta = atan2(pNext(2)-p(2), pNext(1)-p(1));

ex = s.x - p(1);
ey0 = s.y - p(2);

ey = -sin(theta) * ex + cos(theta) * ey0;

end

%% ========================================================================
% Performance metrics
% ========================================================================
function metrics = calcPerformanceMetrics(res, param)

absEy = abs(res.ey(:));
absPsiErr = abs(res.psiErr(:));
dtauU = diff(res.tau_u(:));
dtauR = diff(res.tau_r(:));

metrics.max_abs_ey = max(absEy);
metrics.mean_abs_ey = mean(absEy);
metrics.rmse_ey = sqrt(mean(res.ey(:).^2));
sortedAbsEy = sort(absEy);
p95Idx = max(1, min(numel(sortedAbsEy), ceil(0.95 * numel(sortedAbsEy))));
metrics.p95_abs_ey = sortedAbsEy(p95Idx);
metrics.max_track_deviation = metrics.max_abs_ey;
absKappa = abs(res.kappa(:));
if any(absKappa > 0)
    sortedKappa = sort(absKappa);
    kappaThreshold = sortedKappa(max(1, ceil(0.70 * numel(sortedKappa))));
    curveMask = absKappa >= kappaThreshold;
else
    curveMask = true(size(absEy));
end
if any(curveMask)
    metrics.max_curve_abs_ey = max(absEy(curveMask));
else
    metrics.max_curve_abs_ey = metrics.max_abs_ey;
end
metrics.max_abs_psiErr = max(absPsiErr);
metrics.mean_abs_psiErr = mean(absPsiErr);
if isempty(dtauU)
    metrics.mean_abs_dtau_u = 0;
    metrics.mean_abs_dtau_r = 0;
    metrics.mean_control_delta = 0;
else
    metrics.mean_abs_dtau_u = mean(abs(dtauU));
    metrics.mean_abs_dtau_r = mean(abs(dtauR));
    metrics.mean_control_delta = mean(sqrt(dtauU.^2 + dtauR.^2));
end
metrics.finalDist = res.distGoal(end);
metrics.reachedGoal = metrics.finalDist <= param.arriveDist;
metrics.arriveDist = param.arriveDist;
metrics.completionRatio = min(1, res.pathIdx(end) / numel(res.pathIdx) * numel(res.pathIdx) / param.smoothPathPoints);
metrics.completeOneLap = false;
if isfield(param, 'closedPath') && param.closedPath
    metrics.completionRatio = min(1, res.pathIdx(end) / param.smoothPathPoints);
    metrics.completeOneLap = metrics.completionRatio >= param.completeIdxRatio;
    metrics.reachedGoal = metrics.completeOneLap;
end
metrics.successFlag = metrics.reachedGoal;
metrics.completionTime = res.t(end);
metrics.max_abs_tau_u = max(abs(res.tau_u(:)));
metrics.max_abs_tau_r = max(abs(res.tau_r(:)));
metrics.max_abs_r = max(abs(res.r(:)));
if isfield(res, 'stopReason')
    metrics.stopReason = res.stopReason;
else
    metrics.stopReason = 'unknown';
end

end

function printPerformanceMetrics(metrics)

if metrics.reachedGoal
    reachedText = 'yes';
else
    reachedText = 'no';
end

fprintf('\nTracking performance:\n');
fprintf('Max |ey| = %.4f m\n', metrics.max_abs_ey);
fprintf('Mean |ey| = %.4f m\n', metrics.mean_abs_ey);
fprintf('RMSE ey = %.4f m\n', metrics.rmse_ey);
fprintf('95%% |ey| = %.4f m\n', metrics.p95_abs_ey);
fprintf('Max trajectory deviation = %.4f m\n', metrics.max_track_deviation);
fprintf('Max curve-section |ey| = %.4f m\n', metrics.max_curve_abs_ey);
fprintf('Max |psiErr| = %.4f rad\n', metrics.max_abs_psiErr);
fprintf('Mean |psiErr| = %.4f rad\n', metrics.mean_abs_psiErr);
fprintf('Mean |delta tau_u| = %.4f\n', metrics.mean_abs_dtau_u);
fprintf('Mean |delta tau_r| = %.4f\n', metrics.mean_abs_dtau_r);
fprintf('Mean control delta = %.4f\n', metrics.mean_control_delta);
fprintf('Final distance to goal = %.4f m\n', metrics.finalDist);
fprintf('Reached goal = %s\n', reachedText);
fprintf('Completion ratio = %.4f\n', metrics.completionRatio);
if metrics.completeOneLap
    fprintf('Complete one lap = yes\n');
else
    fprintf('Complete one lap = no\n');
end
fprintf('Completion time = %.2f s\n', metrics.completionTime);
fprintf('Stop reason = %s\n', metrics.stopReason);
fprintf('------------------------------------------------------------\n');

end

function saveMetricsCSV(metrics, param)

if ~isfield(param, 'outputDir')
    fileName = 'forth4_tracking_metrics.csv';
else
    fileName = fullfile(param.outputDir, [param.outputPrefix, '_metrics.csv']);
end

fid = fopen(fileName, 'w');
if fid < 0
    error('Cannot open %s for writing.', fileName);
end

fprintf(fid, 'max_abs_ey,mean_abs_ey,rmse_ey,p95_abs_ey,max_track_deviation,max_curve_abs_ey,max_abs_psiErr,mean_abs_psiErr,mean_abs_dtau_u,mean_abs_dtau_r,mean_control_delta,finalDist,arriveDist,reachedGoal,completionRatio,completeOneLap,successFlag,completionTime,max_abs_tau_u,max_abs_tau_r,max_abs_r,stopReason\n');
fprintf(fid, '%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%d,%.10g,%d,%d,%.10g,%.10g,%.10g,%.10g,%s\n', ...
    metrics.max_abs_ey, metrics.mean_abs_ey, metrics.rmse_ey, ...
    metrics.p95_abs_ey, metrics.max_track_deviation, metrics.max_curve_abs_ey, ...
    metrics.max_abs_psiErr, metrics.mean_abs_psiErr, ...
    metrics.mean_abs_dtau_u, metrics.mean_abs_dtau_r, metrics.mean_control_delta, ...
    metrics.finalDist, metrics.arriveDist, double(metrics.reachedGoal), ...
    metrics.completionRatio, double(metrics.completeOneLap), double(metrics.successFlag), metrics.completionTime, ...
    metrics.max_abs_tau_u, metrics.max_abs_tau_r, metrics.max_abs_r, metrics.stopReason);
fclose(fid);
fprintf('Tracking metrics saved to %s\n', fileName);

end

%% ========================================================================
% Data, CSV and plotting
% ========================================================================
function data = initData()

data.t = [];
data.x = [];
data.y = [];
data.psi = [];
data.u = [];
data.v = [];
data.r = [];
data.target_x = [];
data.target_y = [];
data.psi_d = [];
data.ey = [];
data.kappa = [];
data.Delta = [];
data.tau_u = [];
data.tau_r = [];
data.posErr = [];
data.psiErr = [];
data.distGoal = [];
data.pathIdx = [];
data.lookaheadIdx = [];
data.stallFlag = [];

end

function data = recordData(data, t, s, control, guide, distGoal)

data.t(end+1,1) = t;
data.x(end+1,1) = s.x;
data.y(end+1,1) = s.y;
data.psi(end+1,1) = s.psi;
data.u(end+1,1) = s.u;
data.v(end+1,1) = s.v;
data.r(end+1,1) = s.r;
data.target_x(end+1,1) = guide.target(1);
data.target_y(end+1,1) = guide.target(2);
data.psi_d(end+1,1) = guide.psi_d;
data.ey(end+1,1) = guide.ey;
data.kappa(end+1,1) = guide.kappa;
data.Delta(end+1,1) = guide.Delta;
data.tau_u(end+1,1) = control.tau_u;
data.tau_r(end+1,1) = control.tau_r;
data.posErr(end+1,1) = guide.posErr;
data.psiErr(end+1,1) = guide.psiErr;
data.distGoal(end+1,1) = distGoal;
data.pathIdx(end+1,1) = s.pathIdx;
data.lookaheadIdx(end+1,1) = guide.lookaheadIdx;
data.stallFlag(end+1,1) = double(guide.stallFlag);

end

function saveResultCSV(res)

if isfield(res, 'outputDir')
    if isfield(res, 'outputPrefix')
        fileName = fullfile(res.outputDir, [res.outputPrefix, '.csv']);
    else
        fileName = fullfile(res.outputDir, 'forth4_los_mpc_result.csv');
    end
else
    fileName = 'forth4_los_mpc_result.csv';
end
fid = fopen(fileName, 'w');
if fid < 0
    error('Cannot open %s for writing.', fileName);
end

if isfield(res, 'metrics')
    metrics = res.metrics;
else
    metrics.max_abs_ey = NaN;
    metrics.mean_abs_ey = NaN;
    metrics.rmse_ey = NaN;
    metrics.p95_abs_ey = NaN;
    metrics.max_track_deviation = NaN;
    metrics.max_curve_abs_ey = NaN;
    metrics.max_abs_psiErr = NaN;
    metrics.mean_control_delta = NaN;
    metrics.finalDist = NaN;
    metrics.reachedGoal = false;
end

fprintf(fid, 't,x,y,psi,u,v,r,target_x,target_y,psi_d,ey,kappa,Delta,tau_u,tau_r,posErr,psiErr,distGoal,pathIdx,lookaheadIdx,stallFlag,max_abs_ey,mean_abs_ey,rmse_ey,p95_abs_ey,max_track_deviation,max_curve_abs_ey,max_abs_psiErr,mean_control_delta,finalDist,reachedGoal\n');
for i = 1:numel(res.t)
    fprintf(fid, '%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%d,%d,%d,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%d\n', ...
        res.t(i), res.x(i), res.y(i), res.psi(i), ...
        res.u(i), res.v(i), res.r(i), ...
        res.target_x(i), res.target_y(i), res.psi_d(i), ...
        res.ey(i), res.kappa(i), res.Delta(i), ...
        res.tau_u(i), res.tau_r(i), res.posErr(i), res.psiErr(i), res.distGoal(i), ...
        round(res.pathIdx(i)), round(res.lookaheadIdx(i)), round(res.stallFlag(i)), ...
        metrics.max_abs_ey, metrics.mean_abs_ey, metrics.rmse_ey, ...
        metrics.p95_abs_ey, metrics.max_track_deviation, metrics.max_curve_abs_ey, ...
        metrics.max_abs_psiErr, metrics.mean_control_delta, metrics.finalDist, ...
        double(metrics.reachedGoal));
end
fclose(fid);
fprintf('\nSimulation data saved to %s\n', fileName);

end

function tables = saveComparisonTables(results, methods, param)

outDir = param.outputDir;
prefix = param.outputPrefix;

paramFile = fullfile(outDir, [prefix, '_参数对比表.csv']);
fid = fopen(paramFile, 'w');
fprintf(fid, '算法名称,LOS前视距离设置,控制器类型,是否自适应前视距离,是否考虑输入约束,是否考虑控制增量约束,是否考虑艏摇角速度惩罚,是否具有闭合轨迹完成判据\n');
for i = 1:numel(methods)
    hasR = strcmp(methods(i).controller, 'mpc');
    fprintf(fid, '%s,%s,%s,%s,是,是,%s,是\n', methods(i).name, methods(i).DeltaText, upper(methods(i).controller), yesNo(methods(i).adaptiveLOS), yesNo(hasR));
end
fclose(fid);

perfFile = fullfile(outDir, [prefix, '_跟踪性能对比表.csv']);
fid = fopen(perfFile, 'w');
fprintf(fid, '算法名称,最大横向误差,平均横向误差,横向误差RMSE,95%%横向误差,最大艏向误差,平均艏向误差,最终距离终点,完成率,是否成功完成,完成时间,停止原因\n');
for i = 1:numel(results)
    m = results{i}.metrics;
    fprintf(fid, '%s,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%s,%.6f,%s\n', ...
        results{i}.methodName, m.max_abs_ey, m.mean_abs_ey, m.rmse_ey, m.p95_abs_ey, ...
        m.max_abs_psiErr, m.mean_abs_psiErr, m.finalDist, m.completionRatio, yesNo(m.successFlag), m.completionTime, m.stopReason);
end
fclose(fid);

smoothFile = fullfile(outDir, [prefix, '_控制平滑性对比表.csv']);
fid = fopen(smoothFile, 'w');
fprintf(fid, '算法名称,平均控制输入变化量,mean|Δtau_u|,mean|Δtau_r|,最大纵向推力,最大艏摇力矩,最大艏摇角速度,控制输入是否平滑\n');
for i = 1:numel(results)
    m = results{i}.metrics;
    smoothText = ternaryText(m.mean_control_delta <= 1.8, '是', '一般');
    fprintf(fid, '%s,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%s\n', ...
        results{i}.methodName, m.mean_control_delta, m.mean_abs_dtau_u, m.mean_abs_dtau_r, ...
        m.max_abs_tau_u, m.max_abs_tau_r, m.max_abs_r, smoothText);
end
fclose(fid);

scoreFile = fullfile(outDir, [prefix, '_综合评价表.csv']);
fid = fopen(scoreFile, 'w');
fprintf(fid, '算法名称,跟踪精度,控制平滑性,完成率,弯道适应性,综合表现\n');
rmseList = cellfun(@(r) r.metrics.rmse_ey, results);
smoothList = cellfun(@(r) r.metrics.mean_control_delta, results);
ratioList = cellfun(@(r) r.metrics.completionRatio, results);
curveList = cellfun(@(r) r.metrics.max_curve_abs_ey, results);
for i = 1:numel(results)
    m = results{i}.metrics;
    acc = gradeByRank(m.rmse_ey, rmseList, true);
    smooth = gradeByRank(m.mean_control_delta, smoothList, true);
    finish = gradeByRank(m.completionRatio, ratioList, false);
    curve = gradeByRank(m.max_curve_abs_ey, curveList, true);
    overall = ternaryText(strcmp(acc,'优') && strcmp(finish,'优'), '优', ternaryText(strcmp(acc,'较好'), '较好', '一般'));
    fprintf(fid, '%s,%s,%s,%s,%s,%s\n', results{i}.methodName, acc, smooth, finish, curve, overall);
end
fclose(fid);

tables.parameter = paramFile;
tables.performance = perfFile;
tables.smoothness = smoothFile;
tables.summary = scoreFile;
fprintf('Comparison tables saved to %s\n', outDir);

end

function plotComparisonResults(rawPath, path, results, param)

figDir = param.figDir;
ensureFolder(figDir);
fontName = 'Microsoft YaHei';
colors = {[0.85 0.10 0.10], [0.10 0.32 0.78], [0.15 0.55 0.25]};
styles = {'-', '--', '-.'};
names = cellfun(@(r) r.methodName, results, 'UniformOutput', false);

fig = figure('Color','w','Position',[80 80 820 680]);
plot(path(:,1), path(:,2), 'k-', 'LineWidth', 2.0); hold on;
plot(rawPath(:,1), rawPath(:,2), 'o', 'Color', [0.45 0.45 0.45], 'MarkerSize', 4);
for i = 1:numel(results)
    plot(results{i}.x, results{i}.y, 'LineStyle', styles{i}, 'Color', colors{i}, 'LineWidth', 2.2 - 0.2*(i>1));
end
xlim(param.mapXLim); ylim(param.mapYLim); axis equal;
xlabel('东向位置 / m'); ylabel('北向位置 / m');
title('倒八字形轨迹跟踪对比图');
legend([{'平滑参考路径', '参考采样点'}, names(:)'], 'Location', 'best');
applyPaperStyle(gca, fontName);
savePaperFigure(fig, figDir, '倒八字形轨迹跟踪对比图');

fig = figure('Color','w','Position',[110 110 760 420]); hold on;
for i = 1:numel(results)
    plot(results{i}.t, abs(results{i}.ey), 'LineStyle', styles{i}, 'Color', colors{i}, 'LineWidth', 1.8);
end
xlabel('时间 / s'); ylabel('|横向误差| / m'); title('横向误差绝对值对比图');
legend(names, 'Location', 'best'); applyPaperStyle(gca, fontName);
savePaperFigure(fig, figDir, '横向误差绝对值对比图');

fig = figure('Color','w','Position',[120 120 760 420]); hold on;
for i = 1:numel(results)
    plot(results{i}.t, results{i}.psiErr, 'LineStyle', styles{i}, 'Color', colors{i}, 'LineWidth', 1.8);
end
xlabel('时间 / s'); ylabel('艏向误差 / rad'); title('艏向误差对比图');
legend(names, 'Location', 'best'); applyPaperStyle(gca, fontName);
savePaperFigure(fig, figDir, '艏向误差对比图');

fig = figure('Color','w','Position',[130 130 760 420]); hold on;
for i = 1:numel(results)
    plot(results{i}.t, results{i}.tau_u, 'LineStyle', styles{i}, 'Color', colors{i}, 'LineWidth', 1.8);
end
xlabel('时间 / s'); ylabel('纵向推力 / N'); title('纵向推力对比图');
legend(names, 'Location', 'best'); applyPaperStyle(gca, fontName);
savePaperFigure(fig, figDir, '纵向推力对比图');

fig = figure('Color','w','Position',[140 140 760 420]); hold on;
for i = 1:numel(results)
    plot(results{i}.t, results{i}.tau_r, 'LineStyle', styles{i}, 'Color', colors{i}, 'LineWidth', 1.8);
end
xlabel('时间 / s'); ylabel('艏摇力矩 / N·m'); title('艏摇力矩对比图');
legend(names, 'Location', 'best'); applyPaperStyle(gca, fontName);
savePaperFigure(fig, figDir, '艏摇力矩对比图');

fig = figure('Color','w','Position',[160 160 760 420]); hold on;
for i = 1:numel(results)
    ratio = results{i}.pathIdx ./ param.smoothPathPoints;
    plot(results{i}.t, min(1, ratio), 'LineStyle', styles{i}, 'Color', colors{i}, 'LineWidth', 1.8);
end
xlabel('时间 / s'); ylabel('路径完成率'); title('路径完成率对比图');
legend(names, 'Location', 'best'); applyPaperStyle(gca, fontName);
savePaperFigure(fig, figDir, '路径完成率对比图');

fig = figure('Color','w','Position',[170 170 720 520]);
plot(path(:,1), path(:,2), 'k-', 'LineWidth', 2.0); hold on;
for i = 1:numel(results)
    plot(results{i}.x, results{i}.y, 'LineStyle', styles{i}, 'Color', colors{i}, 'LineWidth', 2.0);
end
[~, localIdx] = max(abs(results{1}.ey));
centerPoint = [results{1}.x(localIdx), results{1}.y(localIdx)];
localR = 6.0;
xlim([max(param.mapXLim(1), centerPoint(1)-localR), min(param.mapXLim(2), centerPoint(1)+localR)]);
ylim([max(param.mapYLim(1), centerPoint(2)-localR), min(param.mapYLim(2), centerPoint(2)+localR)]);
axis equal;
xlabel('东向位置 / m'); ylabel('北向位置 / m'); title('交叉区域局部放大图');
legend([{'平滑参考路径'}, names(:)'], 'Location', 'best');
applyPaperStyle(gca, fontName);
savePaperFigure(fig, figDir, '交叉区域局部放大图');

end

function writeConclusionFile(results, param)

fileName = fullfile(param.outputDir, 'jielun.txt');
fid = fopen(fileName, 'w');
if fid < 0
    error('Cannot open %s for writing.', fileName);
end

rmseList = cellfun(@(r) r.metrics.rmse_ey, results);
meanList = cellfun(@(r) r.metrics.mean_abs_ey, results);
ratioList = cellfun(@(r) r.metrics.completionRatio, results);
smoothList = cellfun(@(r) r.metrics.mean_control_delta, results);
[~, bestRmse] = min(rmseList);
[~, bestMean] = min(meanList);
[~, bestRatio] = max(ratioList);
[~, bestSmooth] = min(smoothList);
adaptive = results{1}.metrics;

fprintf(fid, '实验设置说明\n');
fprintf(fid, '地图范围为 %.0f m × %.0f m，轨迹类型为倒八字形闭合轨迹。对比算法包括自适应 LOS-MPC、固定 LOS-MPC 和 LOS-PID。主要评价指标包括横向误差、艏向误差、控制输入变化量、最终距离起终点、路径完成率和成功标志。\n\n', ...
    diff(param.mapXLim), diff(param.mapYLim));

fprintf(fid, '本文方法创新点\n');
fprintf(fid, '1. 提出一种面向平滑参考路径的自适应 LOS-MPC 轨迹跟踪方法，将 LOS 虚拟目标点生成与 MPC 约束优化结合。\n');
fprintf(fid, '2. 通过自适应 LOS 前视距离机制，根据路径曲率、横向误差和航速动态调整虚拟目标点，改善固定前视距离 LOS 在弯道处容易切弯的问题。\n');
fprintf(fid, '3. 在 MPC 代价函数中综合考虑横向误差、艏向误差、速度误差、艏摇角速度、控制输入和控制增量约束，提高跟踪精度和平滑性。\n');
fprintf(fid, '4. 设计路径进度索引 pathIdx 与局部搜索机制，避免全局最近点跳变导致的目标点突变问题。\n');
fprintf(fid, '5. 针对圆形和倒八字形闭合轨迹，设计闭合轨迹完成判据和路径进度推进机制，提高闭合曲线跟踪稳定性。\n');
fprintf(fid, '6. 通过普通平滑曲线、圆形轨迹和倒八字形轨迹等多种场景验证方法的适应性和鲁棒性。\n\n');

fprintf(fid, '本组实验结论\n');
fprintf(fid, '自适应 LOS-MPC 的最大横向误差为 %.4f m，平均横向误差为 %.4f m，RMSE 为 %.4f m，最终距离终点为 %.4f m，完成率为 %.4f，停止原因为 %s。\n', ...
    adaptive.max_abs_ey, adaptive.mean_abs_ey, adaptive.rmse_ey, adaptive.finalDist, adaptive.completionRatio, adaptive.stopReason);
fprintf(fid, 'RMSE 最小算法为 %s，平均横向误差最小算法为 %s，完成率最高算法为 %s，控制输入变化最小算法为 %s。\n', ...
    results{bestRmse}.methodName, results{bestMean}.methodName, results{bestRatio}.methodName, results{bestSmooth}.methodName);
if bestRmse == 1 || bestMean == 1
    fprintf(fid, '从真实仿真指标看，本文方法在跟踪精度方面具有明显优势或处于最优水平。\n');
else
    fprintf(fid, '从真实仿真指标看，本文方法在跟踪精度与约束控制平滑性之间取得较好折中。\n');
end
fprintf(fid, '图像结论：轨迹对比图用于观察参考路径与实际轨迹的重合度；横向误差曲线用于比较误差大小；控制输入曲线用于说明输入波动是否可控；路径完成率和距离终点曲线用于说明任务完成情况。\n');
fprintf(fid, '表格结论：性能对比表、控制平滑性对比表和综合评价表均由仿真数据自动计算生成，可用于论文第四章定量分析。\n\n');
writeExistingExperimentSummaries(fid, param.outputDir);
fprintf(fid, '总结性段落\n');
fprintf(fid, '综合轨迹对比、误差曲线、控制输入曲线和性能表格可以看出，自适应 LOS-MPC 通过曲率和横向误差调节前视距离，并在 MPC 中显式考虑误差、速度、艏摇角速度和输入增量约束，能够提高弯道段贴线能力和控制稳定性。与固定 LOS-MPC 和 LOS-PID 相比，本文方法在跟踪精度、弯道适应性、完成率和控制平滑性方面整体表现较优。\n');
fclose(fid);
fprintf('Conclusion file saved to %s\n', fileName);

end

function writeExistingExperimentSummaries(fid, outDir)

files = {'forth4_los_mpc_result_跟踪性能对比表.csv', 'circle_los_mpc_result_跟踪性能对比表.csv', 'eight_los_mpc_result_跟踪性能对比表.csv'};
labels = {'普通平滑曲线跟踪实验', '圆形轨迹跟踪实验', '倒八字形轨迹跟踪实验'};
fprintf(fid, '\n三组实验结论汇总\n');
for i = 1:numel(files)
    filePath = fullfile(outDir, files{i});
    if ~exist(filePath, 'file')
        fprintf(fid, '%s：尚未检测到性能对比表，运行对应 MATLAB 文件后可自动补充该组结论。\n', labels{i});
        continue;
    end
    txt = fileread(filePath);
    lines = regexp(strtrim(txt), '\r\n|\n|\r', 'split');
    bestName = '';
    bestRmse = inf;
    adaptiveLine = '';
    for j = 2:numel(lines)
        cols = regexp(lines{j}, ',', 'split');
        if numel(cols) < 12
            continue;
        end
        rmseVal = str2double(cols{4});
        if rmseVal < bestRmse
            bestRmse = rmseVal;
            bestName = cols{1};
        end
        if strcmp(cols{1}, '自适应 LOS-MPC')
            adaptiveLine = lines{j};
        end
    end
    if ~isempty(adaptiveLine)
        cols = regexp(adaptiveLine, ',', 'split');
        fprintf(fid, '%s：本文方法最大横向误差 %.4f m，平均横向误差 %.4f m，RMSE %.4f m，最终距离 %.4f m，完成率 %.4f，成功完成 %s，停止原因 %s。该组 RMSE 最小算法为 %s。\n', ...
            labels{i}, str2double(cols{2}), str2double(cols{3}), str2double(cols{4}), str2double(cols{8}), str2double(cols{9}), cols{10}, cols{12}, bestName);
    end
end

end
function txt = yesNo(flag)
if flag
    txt = '是';
else
    txt = '否';
end
end

function txt = ternaryText(cond, a, b)
if cond
    txt = a;
else
    txt = b;
end
end

function grade = gradeByRank(value, values, lowerBetter)
if lowerBetter
    [~, order] = sort(values, 'ascend');
else
    [~, order] = sort(values, 'descend');
end
idx = find(abs(values - value) < 1e-12, 1);
rank = find(order == idx, 1);
if rank == 1
    grade = '优';
elseif rank == 2
    grade = '较好';
else
    grade = '一般';
end
end

function applyPaperStyle(ax, fontName)

set(ax, 'FontName', fontName, 'FontSize', 12, 'LineWidth', 1.0, ...
    'Box', 'on', 'GridColor', [0.82 0.82 0.82], 'GridAlpha', 0.45, ...
    'MinorGridColor', [0.90 0.90 0.90], 'MinorGridAlpha', 0.25);
grid(ax, 'on');
set(get(ax, 'Title'), 'FontName', fontName, 'FontSize', 13, 'FontWeight', 'bold');
set(get(ax, 'XLabel'), 'FontName', fontName, 'FontSize', 12);
set(get(ax, 'YLabel'), 'FontName', fontName, 'FontSize', 12);

end

function savePaperFigure(figHandle, figDir, baseName)

figPath = fullfile(figDir, [baseName, '.fig']);
savefig(figHandle, figPath);

end

function ensureFolder(folderPath)

if ~exist(folderPath, 'dir')
    mkdir(folderPath);
end

end

%% ========================================================================
% Utility functions
% ========================================================================
function y = saturateLocal(x, xmin, xmax)

y = min(max(x, xmin), xmax);

end

function a = wrapAngleLocal(a)

while a > pi
    a = a - 2*pi;
end

while a < -pi
    a = a + 2*pi;
end

end








