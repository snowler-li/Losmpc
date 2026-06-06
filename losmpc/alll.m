function result = alll()
% 自适应 LOS-MPC 无人艇轨迹跟踪仿真
% 文件名必须保存为 alll.m
% 运行方式：在 MATLAB 命令行输入 alll

clc;
clear;
close all;

[rawPath, path, param] = initConfig();

result = simulateUSV(path, param);

saveResultCSV(result);
plotSingleResult(rawPath, path, result);

end

%% ========================================================================
% 参数初始化
% ========================================================================
function [rawPath, path, param] = initConfig()

rawPath = [
     10,   10;
     28,   35;
     50,   62;
     76,   82;
    105,   95;
    132,  125;
    150,  165;
    180,  195;
    220,  210;
    260,  205;
    295,  230;
    315,  270;
    300,  315;
    325,  355;
    370,  375;
    415,  365;
    455,  390;
    475,  435;
    465,  480;
    490,  520;
    530,  540;
    565,  535;
    590,  555;
    610,  590;
    595,  625;
    560,  650;
    530,  630;
    550,  600;
    575,  590;
    600,  600
];

% 路径加密步长
param.pathStep = 1.0;
path = densifyPath(rawPath, param.pathStep);

% 仿真基本参数
param.Ts = 0.2;
param.totalTime = 960;
param.Np = 8;

% 三自由度无人艇动力学参数
param.m1 = 25.8;
param.m2 = 33.8;
param.m3 = 2.76;
param.d1 = 12.0;
param.d2 = 17.0;
param.d3 = 2.20;

% 控制输入约束
param.tau_u_min = -25;
param.tau_u_max = 65;
param.tau_r_min = -4.0;
param.tau_r_max = 4.0;

% 控制输入增量约束
param.dtau_u_max = 8.0;
param.dtau_r_max = 0.55;

% 状态约束
param.u_min = 0.0;
param.u_max = 2.5;
param.r_min = -0.40;
param.r_max = 0.40;

% 期望纵向速度
param.u_ref = 1.55;

% 终端速度衰减参数
param.u_terminal_min = 0.18;
param.k_terminal_u = 0.10;

% 自适应 LOS 参数
param.Delta_min = 7.0;
param.Delta_max = 18.0;
param.Delta_fixed = 11.0;
param.k_kappa = 24.0;
param.k_e = 0.12;
param.k_u = 0.55;

% 路径搜索与终端制导参数
param.searchWindow = 35;
param.terminalSwitchDist = 28.0;
param.arriveDist = 3.0;

% MPC 权重
param.w_ey = 26.0;
param.w_psi = 90.0;
param.w_u = 26.0;
param.w_r = 120.0;
param.w_tau_u = 0.0008;
param.w_tau_r = 0.02;
param.w_dtau_u = 0.006;
param.w_dtau_r = 0.15;

% 采样式 MPC 候选数量
param.numTauU = 11;
param.numTauR = 13;

% 命令行显示参数
param.verbose = true;
param.printInterval = 40;

end

%% ========================================================================
% 主仿真函数
% ========================================================================
function result = simulateUSV(path, param)

N = floor(param.totalTime / param.Ts);

% 初始状态
s.x = path(1,1);
s.y = path(1,2);
s.psi = atan2(path(2,2) - path(1,2), path(2,1) - path(1,1));
s.u = 0.35;
s.v = 0;
s.r = 0;
s.pathIdx = 1;

lastControl.tau_u = 0;
lastControl.tau_r = 0;

data = initData();

if param.verbose
    fprintf('\nStart simulation: adaptive LOS-MPC, total steps = %d\n', N);
    fprintf('   iter       t/s        x/m        y/m      |ey|      Delta   distGoal      tau_u      tau_r   pathIdx  lookIdx\n');
end

for k = 1:N
    t = (k - 1) * param.Ts;

    guide = calcGuidance(path, s, param);

    % 路径进度只允许向前更新，避免最近点跳回
    s.pathIdx = guide.idx;

    control = solveSamplingMPC(s, path, param, lastControl, t);

    s = stepUSV(s, control, param, t, false);
    lastControl = control;

    goal = path(end,:);
    distGoal = norm([s.x - goal(1), s.y - goal(2)]);

    data = recordData(data, t, s, control, guide, distGoal);

    if param.verbose
        if mod(k, param.printInterval) == 0 || k == 1
            fprintf('%7d/%-7d %8.2f %10.3f %10.3f %8.3f %9.3f %10.3f %10.3f %10.3f %8d %8d\n', ...
                k, N, t, s.x, s.y, abs(guide.ey), guide.Delta, distGoal, ...
                control.tau_u, control.tau_r, guide.idx, guide.lookaheadIdx);
        end
    end

    if distGoal < param.arriveDist
        if param.verbose
            fprintf('Reached goal at t = %.2f s, step = %d/%d\n', t, k, N);
        end
        break;
    end
end

goal = path(end,:);
finalDist = norm([s.x - goal(1), s.y - goal(2)]);

fprintf('Finish simulation.\n');
fprintf('Final position: x = %.2f, y = %.2f, distance to goal = %.2f m\n', ...
    s.x, s.y, finalDist);
fprintf('------------------------------------------------------------\n');

result = data;

end

%% ========================================================================
% LOS 制导模块
% ========================================================================
function guide = calcGuidance(path, s, param)

% 当前路径进度索引
if isfield(s, 'pathIdx')
    idxOld = s.pathIdx;
else
    idxOld = 1;
end

% 只在当前路径索引前方窗口内搜索最近点，避免全路径搜索导致索引跳变
idxStart = max(1, idxOld);
idxEnd = min(size(path,1), idxOld + param.searchWindow);

pos = [s.x, s.y];
localPath = path(idxStart:idxEnd, :);
dist2 = sum((localPath - pos).^2, 2);
[~, localMin] = min(dist2);

idx = idxStart + localMin - 1;
idx = max(idx, idxOld);

% 曲率和横向误差
kappa = curvatureAt(path, idx);
ey = crossTrackError(path, idx, s);

% 自适应前视距离
Delta = adaptiveLookahead(param, kappa, ey, s.u);

goal = path(end,:);
distGoal = norm([s.x - goal(1), s.y - goal(2)]);

% 终点附近直接瞄准终点，避免最后几个路径点附近绕圈
if distGoal < param.terminalSwitchDist
    target = goal;
    lookaheadIdx = size(path,1);
    Delta = distGoal;
    ey = 0;
    kappa = 0;
else
    lookaheadIdx = lookaheadIndex(path, idx, Delta);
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
% 采样式 MPC 控制器
% ========================================================================
function control = solveSamplingMPC(s, path, param, lastControl, t0)

% 先构造全局候选，再通过增量约束限制变化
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

        cost = predictCost(s, cand, path, param, lastControl, t0);

        if cost < bestCost
            bestCost = cost;
            bestControl = cand;
        end
    end
end

control = bestControl;

end

function cost = predictCost(s, cand, path, param, lastControl, t0)

pred = s;
cost = 0;

du = cand.tau_u - lastControl.tau_u;
dr = cand.tau_r - lastControl.tau_r;

goal = path(end,:);

for p = 1:param.Np
    tp = t0 + (p - 1) * param.Ts;

    pred = stepUSV(pred, cand, param, tp, false);

    guide = calcGuidance(path, pred, param);
    pred.pathIdx = guide.idx;

    distGoalPred = norm([pred.x - goal(1), pred.y - goal(2)]);

    % 终点附近速度自动降低，避免冲过终点后绕圈
    u_ref_now = param.u_ref;
    if distGoalPred < param.terminalSwitchDist
        u_ref_now = max(param.u_terminal_min, param.k_terminal_u * distGoalPred);
        u_ref_now = min(u_ref_now, param.u_ref);
    end

    cost = cost ...
        + param.w_ey * guide.ey^2 ...
        + param.w_psi * guide.psiErr^2 ...
        + param.w_u * (u_ref_now - pred.u)^2 ...
        + param.w_r * pred.r^2 ...
        + param.w_tau_u * cand.tau_u^2 ...
        + param.w_tau_r * cand.tau_r^2 ...
        + param.w_dtau_u * du^2 ...
        + param.w_dtau_r * dr^2;
end

end

%% ========================================================================
% 无人艇三自由度模型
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
% 路径处理函数
% ========================================================================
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
% 数据记录、保存与绘图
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
data.pathIdx(end+1,1) = guide.idx;
data.lookaheadIdx(end+1,1) = guide.lookaheadIdx;

end

function saveResultCSV(res)

T = table( ...
    res.t(:), res.x(:), res.y(:), res.psi(:), ...
    res.u(:), res.v(:), res.r(:), ...
    res.target_x(:), res.target_y(:), res.psi_d(:), ...
    res.ey(:), res.kappa(:), res.Delta(:), ...
    res.tau_u(:), res.tau_r(:), ...
    res.distGoal(:), res.pathIdx(:), res.lookaheadIdx(:), ...
    'VariableNames', {'t','x','y','psi','u','v','r','target_x','target_y','psi_d','ey','kappa','Delta','tau_u','tau_r','distGoal','pathIdx','lookaheadIdx'} ...
);

writetable(T, 'adaptive_los_mpc_result.csv');
fprintf('\n仿真数据已保存为 adaptive_los_mpc_result.csv\n');

end

function plotSingleResult(rawPath, path, res)

figure;
plot(rawPath(:,1), rawPath(:,2), 'ko--', 'LineWidth', 1.0); hold on;
plot(path(:,1), path(:,2), 'k-', 'LineWidth', 1.2);
plot(res.x, res.y, 'r-', 'LineWidth', 1.8);
grid on;
axis equal;
xlabel('x / m');
ylabel('y / m');
legend('原始路径点', '参考路径', '自适应 LOS-MPC', 'Location', 'best');
title('自适应 LOS-MPC 轨迹跟踪结果');

figure;
plot(res.t, abs(res.ey), 'r-', 'LineWidth', 1.5);
grid on;
xlabel('t / s');
ylabel('|e_y| / m');
title('横向跟踪误差');

figure;
plot(res.t, res.Delta, 'b-', 'LineWidth', 1.5); hold on;
plot(res.t, res.kappa, 'k--', 'LineWidth', 1.2);
grid on;
xlabel('t / s');
legend('\Delta(t)', '\kappa(s)', 'Location', 'best');
title('自适应前视距离与路径曲率变化');

figure;
plot(res.t, res.tau_u, 'LineWidth', 1.4); hold on;
plot(res.t, res.tau_r, 'LineWidth', 1.4);
grid on;
xlabel('t / s');
ylabel('控制输入');
legend('\tau_u', '\tau_r', 'Location', 'best');
title('控制输入');

figure;
plot(res.t, res.distGoal, 'LineWidth', 1.5);
grid on;
xlabel('t / s');
ylabel('Distance to goal / m');
title('距离终点变化');

figure;
plot(res.t, res.pathIdx, 'LineWidth', 1.4); hold on;
plot(res.t, res.lookaheadIdx, '--', 'LineWidth', 1.4);
grid on;
xlabel('t / s');
ylabel('路径索引');
legend('pathIdx', 'lookaheadIdx', 'Location', 'best');
title('路径进度索引变化');

end

%% ========================================================================
% 工具函数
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