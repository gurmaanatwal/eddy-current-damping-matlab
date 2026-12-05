clear;
clc;



k = 1.0;
m = 10.0; %(kg)
b_crit = 2*sqrt(k * m); %Critical Damping Coefficient value,  found using b = 2sqrt(k*m)

b1 = 1.0; %Damping Coefficient (N*s/m) (Underdamped) Using b = 2sqrt(k*m) to find
b2 = b_crit; %Critically Damped
b3 = 12.0; %Overdamped
F= 0;

omega = sqrt(k/m);

tspan = [0 100];

%Using the differential equation that defines mass-spring motion.
% mx'' + bx' + kx = F
% We need to use state variable:
% Let y1 = x, y2 = x', so that means y1' = y2, and y2' = x'' = 1/m(F-b(y2)
% - k(y1))

%System of differential equations: 
% y1' = y2
% y2' = 1/m(F-b(y2) - k(y1))

ode_system1 = @(t,y) [y(2); (F - b1*y(2) - k*y(1))/m]; %underdamped
ode_system2 = @(t,y) [y(2); (F - b2*y(2) - k*y(1))/m]; % critical damp
ode_system3 = @(t,y) [y(2); (F - b3*y(2) - k*y(1))/m]; %overdamped

y0 = [10.0;0.0]; %Initial position (m) and initial velocity (m/s). 

[t1, solutions1] = ode45(ode_system1,tspan,y0); %Using ode45 to solve the system and get the positions and velocities
[t2, solutions2] = ode45(ode_system2,tspan,y0);
[t3, solutions3] = ode45(ode_system3,tspan,y0);

position1 = solutions1(:,1);
velocity1 = solutions1(:,2);
acceleration1 = (F - b1.*velocity1 - k.*position1)/m;

position2 = solutions2(:,1);
velocity2 = solutions2(:,2);
acceleration2 = (F - b2.*velocity2 - k.*position2)/m;

position3 = solutions3(:,1);
velocity3 = solutions3(:,2);
acceleration3 = (F - b3.*velocity3 - k.*position3)/m;



figure(1);
plot(t1, position1, 'r', 'LineWidth', 2, "DisplayName",'Underdamped');
hold on;
plot(t2, position2, 'b', 'LineWidth',2, 'DisplayName','Critically Damped');
plot(t3, position3, 'Color', [0 0.4 0], 'LineWidth',2, 'DisplayName','Overdamped')
hold off;
grid on;
xlabel('Time (s)');
ylabel('Position (m)');
legend('Location','southeast');

figure(2);
plot(t1, velocity1, 'r', 'LineWidth', 2, "DisplayName",'Underdamped');
hold on;
plot(t2, velocity2, 'b', 'LineWidth',2, 'DisplayName','Critically Damped');
plot(t3, velocity3, 'Color', [0 0.4 0], 'LineWidth', 2, 'DisplayName', 'Overdamped');
hold off;
grid on;
title('Velocity vs Time (All Cases)');
xlabel('Time (s)');
ylabel('Velocity (m/s)');
legend('Location','southeast');

figure(3);
plot(t1, acceleration1, 'r', 'LineWidth', 2, "DisplayName",'Underdamped');
hold on;
plot(t2, acceleration2, 'b', 'LineWidth',2, 'DisplayName','Critically Damped');
plot(t3, acceleration3, 'g', 'LineWidth',2, 'DisplayName','Overdamped');
hold off;
grid on;
title('Acceleration vs Time (All cases)');
xlabel('Time (s)');
ylabel('Acceleration (m/s^2)');
legend('Location','southeast');



fprintf('Natural Frequency: %f rad/s\n', omega);
fprintf('Critical Damping Coefficient: %f \n',b_crit);
fprintf('Damping Ratio (Critical Damping): %f \n', (b2/b_crit));
fprintf('Damping Ratio (Underdamping): %f \n', b1/b_crit);
fprintf('Damping Ratio (Overdamping): %f \n',b3/b_crit);




%{
figure(1);
plot(t1, position1, 'LineWidth', 2);
grid on;
title('Position vs Time (Underdamped)')
xlabel('Time (s)');
ylabel('Position (m)')

figure(2);
plot(t1, velocity1, 'LineWidth',2);
grid on;
title('Velocity vs Time (Underdamped)')
xlabel('Time (s)');
ylabel('Velocity (m/s)')


figure(3);
plot(t2, position2, 'LineWidth', 2);
grid on;
title('Position vs Time (Critically damped)')
xlabel('Time (s)');
ylabel('Position (m)')

figure(4);
plot(t2, velocity2, 'LineWidth',2);
grid on;
title('Velocity vs Time (Critically damped)')
xlabel('Time (s)');
ylabel('Velocity (m/s)')


figure(5);
plot(t3, position3, 'LineWidth', 2);
grid on;
title('Position vs Time (Overdamped)')
xlabel('Time (s)');
ylabel('Position (m)')

figure(6);
plot(t3, velocity3, 'LineWidth',2);
grid on;
title('Velocity vs Time (Overdamped)')
xlabel('Time (s)');
ylabel('Velocity (m/s)')
%}