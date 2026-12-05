function b_level = DampControl(v,vr,d1,d2,d3)
% Controlling the value of b based on the the direction of the road
% velocity and mass velocity. v is the velocity of the mass and rel is the
% relative velocity between the spring and the rate of change of the road
% which is known as the road velocity. It is calculated by rel = v-vr.
rel = v - vr;

if (v * rel > 0)
    % Braking case (v and rel have the same sign, and neither is 0)
    if abs(rel) >= d3
        b_level = 5;      % large relative speed
    elseif abs(rel) >= d2
        b_level = 4;      % middle critical damping
    elseif abs(rel) >= d1
        b_level = 3;    % small
    else
        b_level = 2;
    end
else
    % Pushing case (signs differ, or v or rel is 0)
    b_level = 1;
end


end