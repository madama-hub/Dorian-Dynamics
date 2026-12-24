"""Compare the production coast with an independently integrated restricted N-body problem."""
import csv
import io
import subprocess
import sys

import numpy as np
from scipy.integrate import solve_ivp

runner, epoch = sys.argv[1:]
data = list(csv.DictReader(io.StringIO(subprocess.check_output([epoch], text=True))))
gm = np.array([float(b["gm_m3_s2"]) for b in data])
earth = [int(b["id"]) for b in data].index(399)
states = np.array([[float(b[k]) for k in ("x_m","y_m","z_m","vx_m_s","vy_m_s","vz_m_s")]
                   for b in data])
radius = 6378137 + 400000
i = np.deg2rad(51.6)
speed = np.sqrt(gm[earth]/radius)
start = np.vstack([states,[radius,0,0,0,speed*np.cos(i),speed*np.sin(i)]])
times = np.arange(25)*3600


def rhs(t, flat):
    # Simultaneously integrate solar states and the local state. Subtract
    # Earth's full acceleration from the probe's, using stage positions.
    state = flat.reshape(-1,6)
    pos = state[:-1,:3]
    displacements = pos[None,:,:] - pos[:,None,:]
    dist = np.linalg.norm(displacements,axis=2)
    np.fill_diagonal(dist,np.inf)
    acc = np.sum(displacements*(gm/dist**3)[:,:,None],axis=1)
    to_source = (pos-pos[earth])-state[-1,:3]
    probe = np.sum(to_source*(gm/np.linalg.norm(to_source,axis=1)**3)[:,None],axis=0)
    return np.column_stack((state[:,3:],np.vstack([acc,probe-acc[earth]]))).ravel()


def independent(rtol):
    solution = solve_ivp(rhs,(0,86400),start.ravel(),method="DOP853",t_eval=times,rtol=rtol,
                         atol=np.tile([1e-7]*3+[1e-10]*3,len(start)))
    if not solution.success:
        raise RuntimeError(solution.message)
    return solution.y.T[:,-6:]


def peak(delta):
    return np.linalg.norm(delta[:,:3],axis=1).max()


coarse, tight = independent(2e-12), independent(4e-14)
sensitivity = peak(coarse-tight)
print("DOP853 tightening (m)",sensitivity)
trials = []
for n in [1536,3072,6144]:
    result = np.loadtxt(io.BytesIO(subprocess.check_output([runner,str(n)])),delimiter=",")
    np.testing.assert_array_equal(result[:,0],times)
    error = result[:,1:]-tight
    trials.append(result[:,1:])
    print("solar steps/day",n,"RK4 h (s)",86400/n/4,"peak position (m)",peak(error),
          "peak velocity (m/s)",np.linalg.norm(error[:,3:],axis=1).max())
# Control for the physics model, separate from the step-size check.
# With Earth's monopole alone this initial condition has an exact circle.
phase = times*(speed/radius)
circle = radius*np.column_stack((np.cos(phase), np.sin(phase)*np.cos(i),
                                np.sin(phase)*np.sin(i)))
for name, path in [("App",trials[1]), ("Refined",trials[2]), ("DOP853",tight)]:
    separation = np.linalg.norm(path[:,:3]-circle, axis=1)
    print(name, "vs Earth-only circle (m) at 24 h",separation[-1],
          "peak hourly",separation.max())
change = peak(trials[1]-trials[2])
print("Last refinement change (m)",change)
if not (sensitivity < .1 and change < 5 and peak(trials[1]-tight) < 5):
    raise AssertionError("Inspect spacecraft propagation over one day")
