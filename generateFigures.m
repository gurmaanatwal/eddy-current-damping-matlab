%% Unified Quarter-Car Simulation & Figure Export
clear; clc; close all;
%{
This program simulates a quarter-car mass-spring-damper system comparing a 
fixed critically damped baseline against a semi-active electromagnetic 
eddy-current damper on a random multi-frequency bump road, prints performance 
metrics, and exports four figures.
%}

%% Constants
% Parameters that are constant for both sims
k = 1.0;
m = 10.0; %(kg)
b_crit = 2*sqrt(k * m); %Critical Damping Coefficient value, found using b = 2sqrt(k*m)
y0 = [0.0;0.0]; %Initial position (m) and initial velocity (m/s). 
omega = sqrt(k/m);
tspan = 0:0.01:100;
tmax = 100;
height = 0.5; %m
frequency = 0.05; %Hz

% Semi-active eddy-current damper parameters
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

% Generating random values for r
rng(42);
r = 0.5 + rand(1, 3);  % Draws 3 multipliers in [0.5, 1.5]

%% Fixed Damping ODE Solver
b_fixed = b_crit;
[t2, solutions2] = ode45(@(t,x) springmass(t, x, m, b_fixed,k,height,frequency,r), tspan, y0);

position_fix = solutions2(:,1);
velocity_fix = solutions2(:,2);
[y2, ydot2] = RoadSimulation(t2,height,frequency,r);
acceleration_fix = (-b_fixed.*(velocity_fix - ydot2) - k.*(position_fix - y2))/m;

%% Semi-Active Eddy-Current Damper ODE Solver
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
    bAll = [bAll; b2 * ones(numel(tc) - 1, 1)];

    tAll = [tAll; tc(2:end)];
    solutionsAll = [solutionsAll; solutionsc(2:end,:)];
    xCurrent = solutionsc(end,:).';
end

position_adp = solutionsAll(:,1);
velocity_adp = solutionsAll(:,2);
[y1, ydot1] = RoadSimulation(tAll,height,frequency,r);
acceleration_adp = (-bAll.*(velocity_adp - ydot1) - k.*(position_adp - y1))/m;
currentAll = sqrt(bAll ./ alpha);

%% Metrics Table (t >= 20 s)
% The calculations below start from t>=20s so that we can disregard the
% initial transient startup phase. The goal here is the compare the
% steady-state performance rather than including artificial jumps that are
% being created at the start when the program starts running. The natural
% decay time for the system with m = 10 and k = 1.0 N/m is omega =
% sqrt(k/m) = 0.316 which results in a  period of roughly 19.9s. So to disregard that whole part of the
% motion the time vector we use below is filtered out to only have values
% from t >= 20s.
mask_fix = t2 >= 20;
rms_acc_fix = sqrt(mean(acceleration_fix(mask_fix).^2)); %calculating the rms acceleration of the fixed damper
peak_acc_fix = max(abs(acceleration_fix(mask_fix))); %peak acceleration of fixed damper
rms_rel_fix = sqrt(mean((position_fix(mask_fix) - y2(mask_fix)).^2)); % rms travel of spring

mask_adp = tAll >= 20;
rms_acc_adp = sqrt(mean(acceleration_adp(mask_adp).^2)); % rms acceleration of semi active damper
peak_acc_adp = max(abs(acceleration_adp(mask_adp))); % peak acceleration 
rms_rel_adp = sqrt(mean((position_adp(mask_adp) - y1(mask_adp)).^2)); % rms travel of spring

pct_rms_acc = ((rms_acc_adp - rms_acc_fix) / rms_acc_fix) * 100;
pct_peak_acc = ((peak_acc_adp - peak_acc_fix) / peak_acc_fix) * 100;
pct_rms_rel = ((rms_rel_adp - rms_rel_fix) / rms_rel_fix) * 100;

fprintf('\n%-12s | %-18s | %-19s | %-18s\n', 'Case', 'RMS Accel (m/s^2)', 'Peak Accel (m/s^2)', 'RMS (x - y) (m)');
fprintf('-------------+--------------------+---------------------+-------------------\n');
fprintf('%-12s | %-18.4f | %-19.4f | %-18.4f\n', 'Fixed', rms_acc_fix, peak_acc_fix, rms_rel_fix);
fprintf('%-12s | %-18.4f | %-19.4f | %-18.4f\n', 'Adaptive', rms_acc_adp, peak_acc_adp, rms_rel_adp);
fprintf('%-12s | %-18s | %-19s | %-18s\n\n', 'Change', ...
    sprintf('%+.2f%%', pct_rms_acc), ...
    sprintf('%+.2f%%', pct_peak_acc), ...
    sprintf('%+.2f%%', pct_rms_rel));

%% Plotting & Exporting
set(0, 'DefaultFigureWindowStyle', 'docked');

% Figure 1: Position vs Time (Fixed, Adaptive, and Road)
fig1 = figure(1);
plot(tAll, y1, 'Color', [0.6 0.6 0.6], 'LineWidth', 2.0, 'DisplayName', 'Road Profile');
hold on;
plot(t2, position_fix, 'r--', 'LineWidth', 2, 'DisplayName', 'Fixed (b_{crit})');
plot(tAll, position_adp, 'b', 'LineWidth', 2, 'DisplayName', 'Semi-active');
hold off;
grid on;
xlabel('Time (s)');
ylabel('Position (m)');
legend('Location', 'best');


% Figure 2: Acceleration vs Time (Fixed and Adaptive)
fig2 = figure(2);
plot(t2, acceleration_fix, 'r--', 'LineWidth', 2, 'DisplayName', 'Fixed (b_{crit})');
hold on;
plot(tAll, acceleration_adp, 'b', 'LineWidth', 2, 'DisplayName', 'Semi-active');
hold off;
grid on;
xlabel('Time (s)');
ylabel('Acceleration (m/s^2)');
legend('Location', 'best');


% Figure 3: Active Damping Coefficient bAll vs Time
fig3 = figure(3);
stairs(tAll, bAll, 'r', 'LineWidth', 2); % using the stairs function because this would be discrete not continuous
grid on;
xlabel('Time (s)');
ylabel('Damping Coefficient b (N\cdots/m)');
ylim([0, b_max]);


% Figure 4: Coil Current vs Time
fig4 = figure(4);
stairs(tAll, currentAll, 'b', 'LineWidth', 2); % using the stairs function because this would be discrete not continuous
grid on;
xlabel('Time (s)');
ylabel('Current (A)');
ylim([0, i_max + 0.2]);
