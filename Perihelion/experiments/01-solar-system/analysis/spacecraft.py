"""Compare the production coast with an independently integrated restricted N-body problem."""
import csv
import io
import subprocess
import sys

import numpy as np
from scipy.integrate import solve_ivp

runner, epoch = sys.argv[1:3]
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


def rhs(t, flat, zonal):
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
    # Gradient of the quadrupole potential in fixed-pole ICRF coordinates.
    # Differentiate r^-3 - 3 z^2 r^-5 before grouping vector terms.
    p = state[-1,:3]
    r = np.linalg.norm(p)
    j2 = 0.00108262982 if zonal else 0.
    probe += 0.5*gm[earth]*j2*6378137.**2*((-3/r**5+15*p[2]**2/r**7)*p
                                           - np.array([0.,0.,6*p[2]/r**5]))
    return np.column_stack((state[:,3:],np.vstack([acc,probe-acc[earth]]))).ravel()


def independent(rtol, zonal=True):
    solution = solve_ivp(rhs,(0,86400),start.ravel(),method="DOP853",args=(zonal,),t_eval=times,rtol=rtol,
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
point = independent(4e-14, zonal=False)
print("Same solar sources, J2 on vs off at 24 h (m)",np.linalg.norm(tight[-1,:3]-point[-1,:3]))
for name, path in [("Point-mass control",point), ("App",trials[1]), ("Refined",trials[2]), ("DOP853",tight)]:
    separation = np.linalg.norm(path[:,:3]-circle, axis=1)
    print(name, "vs spherical Earth-only circle (m) at 24 h",separation[-1],
          "peak hourly",separation.max())
change = peak(trials[1]-trials[2])
print("Last refinement change (m)",change)
if not (sensitivity < .1 and change < 5 and peak(trials[1]-tight) < 5):
    raise AssertionError("Inspect spacecraft propagation over one day")

# Optional teaching plot. CTest only needs the two executables.
if len(sys.argv) == 4:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    hours = times/3600
    def node(path):
        h = np.cross(path[:, :3], path[:, 3:])
        return np.rad2deg(np.unwrap(np.arctan2(h[:, 0], -h[:, 1])))

    fig, (main, residual) = plt.subplots(2, 1, figsize=(10, 6.6), sharex=True,
                                         height_ratios=(2.25, 1))
    fig.subplots_adjust(left=.115, right=.965, top=.805, bottom=.155, hspace=.26)
    fig.patch.set_facecolor("#f6f8fa")
    ink, sea, amber = "#172b40", "#007669", "#ba530c"
    fig.text(.115, .92, "How far does the orbital plane turn in a day?",
             color=ink, size=19, weight="bold")
    fig.text(.115, .863, "Perihelion 0.36    /    400 km    /    51.6°    /    Identical starting states",
             color=ink, size=11)
    for axis in (main, residual):
        axis.set_axisbelow(True)
        axis.grid(axis="y", color="#e1e8ed")
        axis.tick_params(colors=ink, length=0, pad=6)
        axis.spines[:].set_visible(False)
    main.plot(hours, node(point), color=amber, lw=2, label="Spherical Earth")
    main.plot(hours, node(tight), color=sea, lw=2, label="Earth with J₂")
    main.plot(hours, node(trials[1]), "o", ms=4, color=sea)
    main.set_ylim(-5.52, .45)
    main.set_ylabel("Ascending node (°)", color=ink, labelpad=9)
    main.legend(loc="center right", frameon=False, labelcolor=ink)
    main.annotate(f"{node(trials[1])[-1]:.3f}°", (24, node(trials[1])[-1]),
                  xytext=(0, 13), textcoords="offset points", ha="right", color=sea, weight="bold")
    for run, color, label in [(trials[1], sea, "Flight step"), (trials[2], amber, "Half step")]:
        residual.plot(hours, 100*np.linalg.norm(run[:, :3]-tight[:, :3], axis=1),
                      color=color, lw=2, label=label)
    residual.set_ylabel("Difference (cm)", color=ink, labelpad=9)
    residual.set_xlabel("Elapsed hours", labelpad=6, color=ink)
    residual.set_xticks(np.arange(0, 25, 3))
    residual.set_xlim(-.15, 24.15)
    residual.legend(loc="upper left", frameon=False, labelcolor=ink, ncol=2)
    fig.text(.115, .025, "Both panels include the same solar sources. The lower panel compares position with DOP853 using J₂.",
             color=ink, size=9)
    fig.savefig(sys.argv[3], dpi=150)
