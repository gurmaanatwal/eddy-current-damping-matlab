# Adjustable Eddy-Current Damping of a Mass-Spring System (MATLAB)

MATLAB simulation for my honors differential equations paper.
A base-excited single-mass model is solved with ode45 in 0.01 s chunks,
with the damping coefficient held constant within each chunk.
Damping is b = alpha * I^2 (alpha = 3.75 N*s/m per A^2, I_max = 2 A),
switched between five levels using a skyhook-style sign rule.
Results are compared against a fixed critically damped baseline.

Run: open generateFigures.m in MATLAB and run it. It simulates the fixed
and semi-active cases, prints the metrics table, and plots the four figures.
Other files: DampControl.m (controller), RoadSimulation.m (road profile),
springmass.m (ODE function), fixedDamping.m and semiactivedamper.m
(separate versions of each simulation; run fixedDamping.m first),
mass_spring_system.m (free-decay comparison for Figure 1).
