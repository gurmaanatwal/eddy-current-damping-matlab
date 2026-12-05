function xdot = springmass(t,x,m,b,k,height,frequency,r)
% springmass returns state variable derivatives for a base-excited
% spring-mass-damper. It takes in the values for the current time (t in
% seconds), the current position and velocity (x), the mass (m), the damping
% coefficient (b), the spring coefficient (k), the road bump height (height),
% the road frequency (frequency), and an optional random frequency vector (r).
% x(1) is mass position (m) and x(2) is mass velocity (m/s).
 
if (nargin < 7 || height == 0)
    y = 0;
    ydot = 0;
elseif (nargin == 7 || isequal(r, 0))
    [y, ydot] = RoadSimulation(t, height, frequency);
else
    [y, ydot] = RoadSimulation(t, height, frequency, r);
end
xdot = [x(2); (0 - b*(x(2)-ydot) - k*(x(1)-y))/m];
end
