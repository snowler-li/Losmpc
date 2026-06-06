function result = forth3()
% 自适应 LOS-MPC 无人艇轨迹跟踪仿真。


clc;
workDir = pwd;
cleanupObj = onCleanup(@() cd(workDir));
close all;

[rawPath, path, param] = initConfig();
param.outputDir = workDir;
param.outputPrefix = 'forth3_los_mpc_result';
param.figDir = fullfile(workDir, 'figures');

result = simulateUSV(path, param);
result.outputDir = workDir;
result.outputPrefix = param.outputPrefix;
result.figDir = param.figDir;
result.metrics = calcPerformanceMetrics(result, param);

saveResultCSV(result);
saveMetricsCSV(result.metrics, param);
printPerformanceMetrics(result.metrics);
plotSingleResult(rawPath, path, result);

clear cleanupObj;

end

%% ========================================================================
% Parameter initialization
% ========================================================================
function [rawPath, path, param] = initConfig()

param.pathStep = 1.0;
param.smoothPathPoints = 2400;
param.rawSamplePoints = 25;

param.Ts = 0.2;
param.totalTime = 960;
param.Np = 8;

param.m1 = 25.8;
param.m2 = 33.8;
param.m3 = 2.76;
param.d1 = 12.0;
param.d2 = 17.0;
param.d3 = 2.20;

param.tau_u_min = -25;
param.tau_u_max = 65;
param.tau_r_min = -3.8;
param.tau_r_max = 3.8;

param.dtau_u_max = 7.0;
param.dtau_r_max = 0.44;

param.u_min = 0.0;
param.u_max = 2.5;
param.r_min = -0.38;
param.r_max = 0.38;

param.u_ref = 1.72;
param.u_terminal_min = 0.28;
param.k_terminal_u = 0.075;

param.Delta_min = 5.2;
param.Delta_max = 12.8;
param.Delta_fixed = 11.0;
param.k_kappa = 24.0;
param.k_e = 0.22;
param.k_u = 0.28;

param.searchWindow = 60;
param.terminalSwitchDist = 55.0;
param.arriveDist = 6.5;
param.arriveDistStall = 6.5;

param.N_stall = 55;
param.stallDistDropTol = 0.03;
param.stallMoveTol = 0.08;
param.stallSpinMoveTol = 0.14;
param.stallRThreshold = 0.20;
param.stallAdvanceStep = 3;
param.stallAdvancePeriod = 12;
param.stallWindowIdxMin = 4;
param.stallWindowDistDropMin = 1.2;
param.stallWindowMoveMin = 2.0;
param.stallReleaseIdxMin = 10;
param.stallReleaseDistDropMin = 3.0;
param.stallLookaheadAdvance = 12;
param.stallDeltaBoost = 3.5;
param.stallTargetAlpha = 0.35;
param.normalTargetAlpha = 0.70;

param.w_ey = 82.0;
param.w_psi = 110.0;
param.w_u = 25.0;
param.w_r = 360.0;
param.w_tau_u = 0.0012;
param.w_tau_r = 0.11;
param.w_dtau_u = 0.016;
param.w_dtau_r = 0.34;
param.w_target = 0.48;
param.w_terminalGoal = 4.50;
param.w_goalDrop = 1.05;
param.w_idxProgress = 0.12;
param.w_forwardSpeed = 70.0;

param.numTauU = 11;
param.numTauR = 13;

param.verbose = true;
param.printInterval = 40;

[rawPath, path] = generateSmoothReferencePath(param);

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

    posNow = [s.x, s.y];
    idxNoProgress = (s.pathIdx <= prevPathIdx);
    goalNoDrop = ((prevDistGoal - distGoal) < param.stallDistDropTol);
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
        windowStall = (windowIdxGain < param.stallWindowIdxMin) || ...
            (windowDistDrop < param.stallWindowDistDropMin) || ...
            (windowMove < param.stallWindowMoveMin && abs(s.r) > param.stallRThreshold);
        windowRecovered = (windowIdxGain >= param.stallReleaseIdxMin) && ...
            (windowDistDrop >= param.stallReleaseDistDropMin);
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
    if distGoal < param.terminalSwitchDist && goalNoDrop && abs(s.r) > param.stallRThreshold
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

    arriveNow = distGoal < param.arriveDist;
    arriveByStallTerminal = stallFlag && distGoal < param.arriveDistStall;
    if arriveNow || arriveByStallTerminal
        if param.verbose
            fprintf('Reached goal at t = %.2f s, step = %d/%d, distGoal = %.3f\n', t, k, N, distGoal);
        end
        break;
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

idxStart = idxOld;
idxEnd = min(size(path,1), idxOld + param.searchWindow);

pos = [s.x, s.y];
localPath = path(idxStart:idxEnd, :);
dist2 = sum((localPath - pos).^2, 2);
[~, localMin] = min(dist2);

idx = idxStart + localMin - 1;
idx = max(idx, idxOld);

kappa = curvatureAt(path, idx);
ey = crossTrackError(path, idx, s);
Delta = adaptiveLookahead(param, kappa, ey, s.u);

goal = path(end,:);
distGoal = norm([s.x - goal(1), s.y - goal(2)]);
stallFlag = isfield(s, 'stallFlag') && s.stallFlag;

if stallFlag
    Delta = min(param.Delta_max + param.stallDeltaBoost, Delta + param.stallDeltaBoost);
end

if distGoal < param.terminalSwitchDist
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
posErr = norm([s.x - target(1), s.y - target(2)]);

guide.idx = idx;
guide.lookaheadIdx = lookaheadIdx;
guide.target = target;
guide.psi_d = psi_d;
guide.psiErr = psiErr;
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

%% ========================================================================
% Sampling MPC controller
% ========================================================================
function control = solveSamplingMPC(s, path, param, lastControl, t0, guideNow)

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
if distGoalNow > param.terminalSwitchDist && s.u < 0.45
    bestControl.tau_u = max(bestControl.tau_u, 0.45 * param.d1);
end
if distGoalNow <= param.terminalSwitchDist && distGoalNow > param.arriveDist
    uTerminalNow = terminalSpeedRef(distGoalNow, param);
    if s.u < max(0.35, uTerminalNow - 0.05)
        bestControl.tau_u = max(bestControl.tau_u, 0.45 * param.d1);
    end
end

control = bestControl;

end

function cost = predictCost(s, cand, path, param, lastControl, t0, guideNow)

pred = s;
cost = 0;

du = cand.tau_u - lastControl.tau_u;
dr = cand.tau_r - lastControl.tau_r;

goal = path(end,:);
distGoal0 = norm([s.x - goal(1), s.y - goal(2)]);
idx0 = s.pathIdx;
terminalMode = distGoal0 < param.terminalSwitchDist;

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
    terminalGoalCost = 0;
    terminalGoalIncreaseCost = 0;
    if terminalMode
        terminalGoalCost = param.w_terminalGoal * distGoalPred^2;
        terminalGoalIncreaseCost = 14.0 * param.w_terminalGoal * goalIncrease^2;
    end

    cost = cost ...
        + param.w_ey * guide.ey^2 ...
        + wPsi * guide.psiErr^2 ...
        + wU * (u_ref_now - pred.u)^2 ...
        + wR * pred.r^2 ...
        + param.w_tau_u * cand.tau_u^2 ...
        + param.w_tau_r * cand.tau_r^2 ...
        + param.w_dtau_u * du^2 ...
        + param.w_dtau_r * dr^2 ...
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
function [rawPath, path] = generateSmoothReferencePath(param)

N = param.smoothPathPoints;
x = linspace(10, 1000, N)';
z = (x - 10) / (1000 - 10);
envelope = sin(pi * z).^2;

offset = envelope .* ( ...
    34.0 * sin(2*pi*z) ...
    + 16.0 * sin(4*pi*z + 0.35) ...
    + 7.0  * sin(6*pi*z - 0.60));

y = x + offset;
curve = [x, y];
curve(1,:) = [10, 10];
curve(end,:) = [1000, 1000];

path = resamplePathByArcLength(curve, N);
path(1,:) = [10, 10];
path(end,:) = [1000, 1000];

% 解析曲线本身 x 单调，弧长重采样后仍保持向前推进；这里保留轻量保护。
for i = 2:size(path,1)
    if path(i,1) <= path(i-1,1)
        path(i,1) = path(i-1,1) + 1e-6;
    end
end
path(end,:) = [1000, 1000];

sampleIdx = unique(round(linspace(1, size(path,1), param.rawSamplePoints)));
rawPath = path(sampleIdx,:);
rawPath(1,:) = [10, 10];
rawPath(end,:) = [1000, 1000];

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

% 保证参考路径沿弧长单调推进，避免样条在密集点附近产生微小回头。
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
fprintf('Max |psiErr| = %.4f rad\n', metrics.max_abs_psiErr);
fprintf('Mean |psiErr| = %.4f rad\n', metrics.mean_abs_psiErr);
fprintf('Mean |delta tau_u| = %.4f\n', metrics.mean_abs_dtau_u);
fprintf('Mean |delta tau_r| = %.4f\n', metrics.mean_abs_dtau_r);
fprintf('Mean control delta = %.4f\n', metrics.mean_control_delta);
fprintf('Final distance to goal = %.4f m\n', metrics.finalDist);
fprintf('Reached goal = %s\n', reachedText);
fprintf('------------------------------------------------------------\n');

end

function saveMetricsCSV(metrics, param)

if ~isfield(param, 'outputDir')
    fileName = 'forth3_tracking_metrics.csv';
else
    fileName = fullfile(param.outputDir, [param.outputPrefix, '_metrics.csv']);
end

fid = fopen(fileName, 'w');
if fid < 0
    error('Cannot open %s for writing.', fileName);
end

fprintf(fid, 'max_abs_ey,mean_abs_ey,rmse_ey,max_abs_psiErr,mean_abs_psiErr,mean_abs_dtau_u,mean_abs_dtau_r,mean_control_delta,finalDist,arriveDist,reachedGoal\n');
fprintf(fid, '%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%d\n', ...
    metrics.max_abs_ey, metrics.mean_abs_ey, metrics.rmse_ey, ...
    metrics.max_abs_psiErr, metrics.mean_abs_psiErr, ...
    metrics.mean_abs_dtau_u, metrics.mean_abs_dtau_r, metrics.mean_control_delta, ...
    metrics.finalDist, metrics.arriveDist, double(metrics.reachedGoal));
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
        fileName = fullfile(res.outputDir, 'forth3_los_mpc_result.csv');
    end
else
    fileName = 'forth3_los_mpc_result.csv';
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
    metrics.max_abs_psiErr = NaN;
    metrics.mean_control_delta = NaN;
    metrics.finalDist = NaN;
    metrics.reachedGoal = false;
end

fprintf(fid, 't,x,y,psi,u,v,r,target_x,target_y,psi_d,ey,kappa,Delta,tau_u,tau_r,posErr,psiErr,distGoal,pathIdx,lookaheadIdx,stallFlag,max_abs_ey,mean_abs_ey,rmse_ey,max_abs_psiErr,mean_control_delta,finalDist,reachedGoal\n');
for i = 1:numel(res.t)
    fprintf(fid, '%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%d,%d,%d,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%d\n', ...
        res.t(i), res.x(i), res.y(i), res.psi(i), ...
        res.u(i), res.v(i), res.r(i), ...
        res.target_x(i), res.target_y(i), res.psi_d(i), ...
        res.ey(i), res.kappa(i), res.Delta(i), ...
        res.tau_u(i), res.tau_r(i), res.posErr(i), res.psiErr(i), res.distGoal(i), ...
        round(res.pathIdx(i)), round(res.lookaheadIdx(i)), round(res.stallFlag(i)), ...
        metrics.max_abs_ey, metrics.mean_abs_ey, metrics.rmse_ey, ...
        metrics.max_abs_psiErr, metrics.mean_control_delta, metrics.finalDist, ...
        double(metrics.reachedGoal));
end
fclose(fid);
fprintf('\nSimulation data saved to %s\n', fileName);

end

function plotSingleResult(rawPath, path, res)

if isfield(res, 'figDir')
    figDir = res.figDir;
else
    figDir = fullfile(pwd, 'figures');
end
ensureFolder(figDir);

fontName = 'Microsoft YaHei';
colorRef = [0.10 0.10 0.10];
colorTrack = [0.72 0.12 0.10];
colorBlue = [0.10 0.32 0.62];
colorGreen = [0.16 0.48 0.32];
colorGray = [0.45 0.45 0.45];

figure('Color','w','Position',[100 100 780 620]);
hRef = plot(path(:,1), path(:,2), '-', 'Color', colorRef, 'LineWidth', 2.2); hold on;
hTrack = plot(res.x, res.y, '-', 'Color', colorTrack, 'LineWidth', 2.0);
hRaw = plot(rawPath(:,1), rawPath(:,2), 'o', 'Color', colorGray, ...
    'MarkerFaceColor', [0.88 0.88 0.88], 'MarkerSize', 4.6, 'LineWidth', 0.8);
axis equal;
warning('off', 'MATLAB:legend:IgnoringExtraEntries');
xlabel('东向位置 / m');
ylabel('北向位置 / m');
title('自适应 LOS-MPC 轨迹跟踪结果');
legend('原始路径点', '平滑参考路径', '实际跟踪轨迹', 'LOS 虚拟目标点', 'Location', 'best');
legend([hRef, hTrack, hRaw], '平滑参考路径', '实际跟踪轨迹', '参考采样点', 'Location', 'best');
applyPaperStyle(gca, fontName);
savePaperFigure(gcf, figDir, '轨迹跟踪结果');

pathS = pathArcLength(path);
pathKappa = zeros(size(path,1),1);
for i = 1:size(path,1)
    pathKappa(i) = curvatureAt(path, i);
end
figure('Color','w','Position',[110 110 760 420]);
plot(pathS, pathKappa, '-', 'Color', colorBlue, 'LineWidth', 1.8);
xlabel('路径弧长 / m');
ylabel('曲率 / 1/m');
title('参考路径曲率变化曲线');
applyPaperStyle(gca, fontName);
savePaperFigure(gcf, figDir, '参考路径曲率变化曲线');

figure('Color','w','Position',[120 120 760 420]);
plot(res.t, abs(res.ey), '-', 'Color', colorTrack, 'LineWidth', 1.8);
xlabel('时间 / s');
ylabel('横向误差 / m');
title('横向跟踪误差变化曲线');
applyPaperStyle(gca, fontName);
savePaperFigure(gcf, figDir, '横向跟踪误差变化曲线');

figure('Color','w','Position',[140 140 760 420]);
plot(res.t, res.psiErr, '-', 'Color', colorBlue, 'LineWidth', 1.8);
xlabel('时间 / s');
ylabel('艏向误差 / rad');
title('艏向误差变化曲线');
applyPaperStyle(gca, fontName);
savePaperFigure(gcf, figDir, '艏向误差变化曲线');

figure('Color','w','Position',[160 160 760 430]);
plot(res.t, res.tau_u, '-', 'Color', colorBlue, 'LineWidth', 1.7); hold on;
plot(res.t, res.tau_r, '-', 'Color', colorTrack, 'LineWidth', 1.7);
xlabel('时间 / s');
ylabel('控制输入');
title('控制输入变化曲线');
legend('纵向推力', '艏摇力矩', 'Location', 'best');
applyPaperStyle(gca, fontName);
savePaperFigure(gcf, figDir, '控制输入变化曲线');

figure('Color','w','Position',[180 180 760 420]);
plot(res.t, res.Delta, '-', 'Color', colorGreen, 'LineWidth', 1.8);
xlabel('时间 / s');
ylabel('前视距离 / m');
title('自适应前视距离变化曲线');
applyPaperStyle(gca, fontName);
savePaperFigure(gcf, figDir, '自适应前视距离变化曲线');

figure('Color','w','Position',[200 200 760 420]);
plot(res.t, res.distGoal, '-', 'Color', colorBlue, 'LineWidth', 1.8);
xlabel('时间 / s');
ylabel('距离终点距离 / m');
title('距离终点变化曲线');
applyPaperStyle(gca, fontName);
savePaperFigure(gcf, figDir, '距离终点变化曲线');

figure('Color','w','Position',[220 220 760 420]);
plot(res.t, res.pathIdx, '-', 'Color', colorBlue, 'LineWidth', 1.7); hold on;
plot(res.t, res.lookaheadIdx, '--', 'Color', colorTrack, 'LineWidth', 1.7);
xlabel('时间 / s');
ylabel('路径点索引');
title('路径进度索引变化曲线');
legend('最近路径点索引', '前视目标点索引', 'Location', 'best');
applyPaperStyle(gca, fontName);
savePaperFigure(gcf, figDir, '路径进度索引变化曲线');

figure('Color','w','Position',[240 240 760 430]);
yyaxis left;
plot(res.t, res.u, '-', 'Color', colorBlue, 'LineWidth', 1.7);
ylabel('纵荡速度 / (m/s)');
yyaxis right;
plot(res.t, res.r, '-', 'Color', colorTrack, 'LineWidth', 1.7);
ylabel('艏摇角速度 / (rad/s)');
xlabel('时间 / s');
title('无人艇速度状态变化曲线');
legend('纵荡速度', '艏摇角速度', 'Location', 'best');
applyPaperStyle(gca, fontName);
savePaperFigure(gcf, figDir, '无人艇速度状态变化曲线');

figure('Color','w','Position',[260 260 760 360]);
stairs(res.t, res.stallFlag, '-', 'Color', colorGray, 'LineWidth', 1.6);
xlabel('时间 / s');
ylabel('停滞标志');
ylim([-0.1, 1.1]);
title('局部停滞检测标志变化曲线');
applyPaperStyle(gca, fontName);
savePaperFigure(gcf, figDir, '局部停滞检测标志变化曲线');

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
pngPath = fullfile(figDir, [baseName, '.png']);
savefig(figHandle, figPath);
try
    exportgraphics(figHandle, pngPath, 'Resolution', 300);
catch
    print(figHandle, pngPath, '-dpng', '-r300');
end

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
