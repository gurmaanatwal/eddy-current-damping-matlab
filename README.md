# Adjustable Eddy-Current Damping of a Mass-Spring System (MATLAB)

MATLAB simulation for my honors differential equations paper.
A base-excited single-mass model is solved with ode45 in 0.01 s chunks,
with the damping coefficient held constant within each chunk.
Damping is b = alpha * I^2 (alpha = 3.75 N*s/m per A^2, I_max = 2 A),
switched between five levels using a skyhook-style sign rule.
Results are compared against a fixed critically damped baseline.

Run: open the .m file in MATLAB and run it.
Scope: simulation only, single road profile, hand-tuned, scaled-down
parameters. No hardware was tested.
