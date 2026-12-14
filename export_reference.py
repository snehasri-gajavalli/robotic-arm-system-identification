"""Export one reference run (excitation torque + simulated positions of the identified-structure model,
true parameters) so the MATLAB script can verify the dynamics independently."""
import numpy as np

import arm
import config as C
import trajectories as TR

rng = np.random.default_rng(7)
u = TR.multisine_input(rng)
d = arm.simulate(C.THETA_TRUE, u, truth=False)
data = np.column_stack([TR.T, u, d["q"]])
np.savetxt("matlab/reference_run.csv", data, delimiter=",", header="t,u1,u2,u3,q1,q2,q3", comments="")
print("wrote matlab/reference_run.csv", data.shape)
