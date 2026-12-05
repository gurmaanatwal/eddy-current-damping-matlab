%% Semi-Active Eddy-Current Damper
%clear; clc; close all;
%{
This program simulates a quarter-car mass-spring-damper system equipped with 
a semi-active electromagnetic eddy-current damper whose damping coefficient 
varies dynamically with coil current, and generates graphs comparing its 
response across three road scenarios: a flat road with no bumps, a 
constant-frequency sinusoidal road, and a random multi-frequency bump road.
%}

%% Constants
k = 1.0;
m = 10.0; %(kg)
b_crit = 2*sqrt(k * m); %Critical Damping Coefficient value,  found using b = 2sqrt(k*m)
y0 = [0.0;0.0]; %Initial position (m) and initial velocity (m/s). 
omega = sqrt(k/m);
tspan = 0:0.01:100;
tmax = 100;
height = 0.5; %m
frequency = 0.05; %Hz
b_max = 15; % (N*s/m), maximum damping for this sim
i_max = 2; % Amps, maximum current for this sim
b_high = 12;
b_med_high = 9;
b_medium = 4;
b = b_crit;
b_low = 1;
alpha = b_max/i_max^2;
d1 = 0.0329; %m/s
d2 = 0.0658; %m/s
d3 = 0.0900; % m/s
b_levels = [b_low, b_medium, b, b_med_high, b_high];
% This program is using 5 different damping levels and the function
% DampControl uses logic and returns a level that a damping should be at.
% The levels are from 1-4 so the DampControl function returns a number
% between 1-5 and inside the for loop below, this function is called during
% each iteration and that decides the level of damping for that interval.





%% Generating random values for r
rng(42);
r = 0.5 + rand(1, 3);  % Draws 3 multipliers in [0.5, 1.5]

%% ODE Solution
Ts = 0.01;
N = round(tmax/Ts);
tAll = 0;
solutionsAll = [0 0];
xCurrent = y0;
bAll = b_crit;

for n = 1:N
    tStart = (n-1)*Ts;
    tEnd = n*Ts;
    [~, vr] = RoadSimulation(tStart,height,frequency,r);
    b_level = DampControl(xCurrent(2),vr,d1,d2,d3);
    b_wanted = b_levels(b_level);
    b_wanted = max(b_wanted,0);
    i = sqrt(b_wanted/alpha);
    i = min(i,i_max);
    b2 = alpha * i^2;
    if n == 1
        bAll = b2;
    end

    [tc, solutionsc] = ode45(@(t,x) springmass(t, x, m, b2,k,height,frequency,r), [tStart tEnd], xCurrent);
    bAll = [bAll; b2 * ones(numel(tc) - 1, 1)]; %ODE45 chooses its own steps so every loop it has multiple steps it can make. For that reason, we need to make sure we are noting the value of b at each step so that the b column vector has the same number of elements as the time vector

    tAll = [tAll; tc(2:end)];
    solutionsAll = [solutionsAll; solutionsc(2:end,:)];
    xCurrent = solutionsc(end,:).';
end

position1 = solutionsAll(:,1);
velocity1 = solutionsAll(:,2);
[y1, ydot1] = RoadSimulation(tAll,height,frequency,r);
acceleration1 = (-bAll.*(velocity1 - ydot1) - k.*(position1 - y1))/m;

%% Plotting

%% Plotting
set(0, 'DefaultFigureWindowStyle', 'docked');

figure(4);
tiledlayout(3, 1);

nexttile;
plot(tAll, position1, 'b', 'LineWidth', 2);
grid on;
title('Position vs Time: Random Road Bumps');
ylabel('Position (m)');

nexttile;
plot(tAll, velocity1, 'b', 'LineWidth', 2);
grid on;
title('Velocity vs Time: Random Road Bumps');
ylabel('Velocity (m/s)');

nexttile;
plot(tAll, acceleration1, 'b', 'LineWidth', 2);
grid on;
title('Acceleration vs Time: Random Road Bumps');
xlabel('Time (s)');
ylabel('Acceleration (m/s^2)');


%% Metrics Table (t >= 20 s)
mask_adp = tAll >= 20;
rms_acc_adp = sqrt(mean(acceleration1(mask_adp).^2));
peak_acc_adp = max(abs(acceleration1(mask_adp)));
rms_rel_adp = sqrt(mean((position1(mask_adp) - y1(mask_adp)).^2));

pct_rms_acc = ((rms_acc_adp - rms_acc_fix) / rms_acc_fix) * 100;
pct_peak_acc = ((peak_acc_adp - peak_acc_fix) / peak_acc_fix) * 100;
pct_rms_rel = ((rms_rel_adp - rms_rel_fix) / rms_rel_fix) * 100;

fprintf('\n%-12s | %-18s | %-19s | %-18s\n', 'Case', 'RMS Accel (m/s^2)', 'Peak Accel (m/s^2)', 'RMS (x - y) (m)');
fprintf('-------------+--------------------+---------------------+-------------------\n');
fprintf('%-12s | %-18.4f | %-19.4f | %-18.4f\n', 'Fixed', rms_acc_fix, peak_acc_fix, rms_rel_fix);
fprintf('%-12s | %-18.4f | %-19.4f | %-18.4f\n', 'Adaptive', rms_acc_adp, peak_acc_adp, rms_rel_adp);
fprintf('%-12s | %-+17.2f%% | %-+18.2f%% | %-+17.2f%%\n\n', 'Change', pct_rms_acc, pct_peak_acc, pct_rms_rel);