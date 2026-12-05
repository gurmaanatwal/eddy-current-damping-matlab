function [y,ydot] = RoadSimulation(t,height,frequency,r)
% RoadSimulation simulates bumps in a road using sinusoidal functions

    omega = 2*pi*frequency;

    if(nargin == 3 ||isequal(r,0))
        y = height * sin(omega * t);
        ydot = height * omega * cos(omega * t);
    else
        y = (height/3) * (sin(omega * t * r(1)) + sin(omega * t * r(2)) + sin(omega * t * r(3)));
        ydot = (height/3) * omega  * ((r(1) * cos(omega * t * r(1))) + (r(2) * cos(omega * t * r(2))) + (r(3) * cos(omega * t * r(3))));
    end
end