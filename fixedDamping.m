%% Fixed Damping
%clear; clc; close all;
%{
This program simulates a quarter-car mass-spring-damper system with a 
constant damping coefficient and generates graphs comparing its response 
across three road scenarios: a flat road with no bumps, a constant-frequency 
sinusoidal road, and a random multi-frequency bump road.
%}

%% Constants
k = 1.0;
m = 10.0; %(kg)
b_crit = 2*sqrt(k * m); %Critical Damping Coefficient value,  found using b = 2sqrt(k*m)
y0 = [0.0;0.0]; %Initial position (m) and initial velocity (m/s). 
b2 = b_crit;
omega = sqrt(k/m);
tspan = 0:0.01:100;
height = 0.5; %m
frequency = 0.05; %Hz

%generating random values for r
rng(42);
r = 0.5 + rand(1, 3);  % Draws 3 multipliers in [0.5, 1.5]


%% ODE Solver

[t1, solutions1] = ode45(@(t,x) springmass(t, x, m, b2,k,0,frequency,r), tspan, y0); %when height is equal to zero
[t2, solutions2] = ode45(@(t,x) springmass(t, x, m, b2,k,height,frequency,r), tspan, y0);
[t3, solutions3] = ode45(@(t,x) springmass(t, x, m, b2,k,height,frequency,0), tspan, y0); %when r = 0

position1 = solutions1(:,1);
velocity1 = solutions1(:,2);
[y1, ydot1] = RoadSimulation(t1,0,frequency,r);
acceleration1 = (-b2.*(velocity1 - ydot1) - k.*(position1 - y1))/m;

position2 = solutions2(:,1);
velocity2 = solutions2(:,2);
[y2, ydot2] = RoadSimulation(t2,height,frequency,r);
acceleration2 = (-b2.*(velocity2 - ydot2) - k.*(position2 - y2))/m;

position3 = solutions3(:,1);
velocity3 = solutions3(:,2);
[y3, ydot3] = RoadSimulation(t3,height,frequency,0);
acceleration3 = (-b2.*(velocity3 - ydot3) - k.*(position3 - y3))/m;

%% Plotting 
set(0, 'DefaultFigureWindowStyle', 'docked');


% Figure 1: Position vs Time
figure(1);
tiledlayout(3, 1);
%{
nexttile;
plot(t1, position1, 'r', 'LineWidth', 2);
grid on;
title('Position vs Time: No Road Bumps');
ylabel('Position (m)');
%}
nexttile;
plot(t2, position2, 'b', 'LineWidth', 2);
grid on;
title('Position vs Time: Random Road Bumps');
ylabel('Position (m)');


%{
nexttile;
plot(t3, position3, 'g', 'LineWidth', 2);
grid on;
title('Position vs Time: Single-Frequency Road');
xlabel('Time (s)');
ylabel('Position (m)');
%}
% Figure 2: Velocity vs Time
figure(2);
tiledlayout(3, 1);
%{
nexttile;
plot(t1, velocity1, 'r', 'LineWidth', 2);
grid on;
title('Velocity vs Time: No Road Bumps');
ylabel('Velocity (m/s)');

nexttile;
plot(t2, velocity2, 'b', 'LineWidth', 2);
grid on;
title('Velocity vs Time: Random Road Bumps');
ylabel('Velocity (m/s)');

nexttile;
plot(t3, velocity3, 'g', 'LineWidth', 2);
grid on;
title('Velocity vs Time: Single-Frequency Road');
xlabel('Time (s)');
ylabel('Velocity (m/s)');
%}

% Figure 3: Acceleration vs Time
figure(3);
tiledlayout(3, 1);

nexttile;
plot(t1, acceleration1, 'r', 'LineWidth', 2);
grid on;
title('Acceleration vs Time: No Road Bumps');
ylabel('Acceleration (m/s^2)');

nexttile;
plot(t2, acceleration2, 'b', 'LineWidth', 2);
grid on;
title('Acceleration vs Time: Random Road Bumps');
ylabel('Acceleration (m/s^2)');

nexttile;
plot(t3, acceleration3, 'g', 'LineWidth', 2);
grid on;
title('Acceleration vs Time: Single-Frequency Road');
xlabel('Time (s)');
ylabel('Acceleration (m/s^2)');

%% Metrics (t >= 20 s)
mask_fix = t2 >= 20;
rms_acc_fix = sqrt(mean(acceleration2(mask_fix).^2));
peak_acc_fix = max(abs(acceleration2(mask_fix)));
rms_rel_fix = sqrt(mean((position2(mask_fix) - y2(mask_fix)).^2));

fprintf('Fixed    | RMS Accel: %.4f m/s^2 | Peak Accel: %.4f m/s^2 | RMS (x - y): %.4f m\n', rms_acc_fix, peak_acc_fix, rms_rel_fix);