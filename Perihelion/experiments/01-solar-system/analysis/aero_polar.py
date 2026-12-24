"""Fit the first flight day, then predict the second day's sink rates offline."""
from pathlib import Path
import io
import subprocess
import sys

import numpy as np


source = Path(__file__).resolve().parents[1] / "reference/aero36/twin-II.csv"
flight, x, y = np.loadtxt(source, delimiter=",", skiprows=1, unpack=True)
# Chart calibration in AERO36.md. Reduce the calibrated speeds and sink
# rates as standard-sea-level equivalents without a small-angle assumption.
speed = (40 + 60*(x-478.5)/(1147-478.5))*1852/3600
sink = (100 + 500*(1833.5-y)/(1833.5-721.5))*0.3048/60
fit = flight <= 2
if list(np.bincount(flight.astype(int))) != [0, 8, 8, 12, 11]:
    raise AssertionError("Unexpected number of measured points per flight")
weight = 1234 * 0.45359237 * 9.80665
area = (1234 / 6.58) * 0.3048**2
aspect = 17.5**2 / area
r = weight / (0.5*1.225*area*speed**2)
cd = r*sink/speed
cl2 = r**2-cd**2
matrix = np.column_stack((np.ones(fit.sum()), cl2[fit]))
profile, k = np.linalg.lstsq(matrix, cd[fit], rcond=None)[0]
penalty = k - 1/(np.pi*aspect)
print(f"Nov 6 fit, n={fit.sum()}  CD0={profile:.7f}  k={k:.7f}  extra={penalty:.7f}")
# Coefficients in C++ are rounded to six decimal places.
np.testing.assert_allclose([profile, penalty], [0.010396, 0.007143], rtol=0, atol=5e-7)


def exact(c0, slope, velocity=speed):
    # Solve B*s² + s - (B + c0/r) = 0 for s=sin(glide angle).
    loading = weight / (0.5*1.225*area*velocity**2)
    b = slope*loading
    c = b + c0/loading
    return velocity*2*c/(1+np.sqrt(1+4*b*c))


# The C++ predictor receives airspeeds only. No measured sink or angle
# from the reserved flights can enter the prediction.
run = subprocess.run([sys.argv[1]], input="\n".join(map(str, speed)),
                     check=True, stdout=subprocess.PIPE, text=True)
trials = np.loadtxt(io.StringIO(run.stdout)).T
coefficients = (round(profile, 6), 1/(np.pi*aspect) + round(penalty, 6))
reference = exact(*coefficients)
errors = np.max(np.abs(trials-reference), axis=1)
print("Peak sink error vs exact root at 12, 24 and 48 bisections (m/s)", errors)
if not (errors[2] < 2e-12 and errors[2] < errors[1] < errors[0]):
    raise AssertionError("C++ steady-glide root failed to converge")


def metrics(label, prediction, subset):
    difference = prediction[subset]-sink[subset]
    rmse = np.sqrt(np.mean(difference**2))
    peak = np.max(np.abs(difference))
    print(f"{label} n={subset.sum()}  RMSE {rmse:.5f} m/s  peak {peak:.5f} m/s  "
          f"bias {np.mean(difference):+.5f} m/s")
    return rmse, peak


# Give the old fixed-efficiency choice its own fitted whole-aircraft
# intercept on the same day. The old fictional jet CD0 would be unfair.
old_k = 1/(np.pi*aspect*0.8)
old_profile = np.mean(cd[fit]-old_k*cl2[fit])
metrics("Control e=0.8, Nov 13", exact(old_profile, old_k), ~fit)
metrics("Production, Nov 6", trials[-1], fit)
rmse, peak = metrics("Production, Nov 13", trials[-1], ~fit)
for test in (3, 4):
    metrics(f"  Flight {test}", trials[-1], flight == test)
if not (rmse < 0.14 and peak < 0.33):
    raise AssertionError("Sink error exceeds the archived case's regression limits")

if len(sys.argv) > 2:
    # Optional offline teaching graphic. The app and numerical test need
    # no plotting backend or network access.
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, (main, residual) = plt.subplots(2, 1, figsize=(10, 6.6), sharex=True,
                                         height_ratios=(2.7, 1))
    fig.subplots_adjust(left=.115, right=.97, top=.82, bottom=.15, hspace=.27)
    fig.patch.set_facecolor("#f6f8fa")
    ink, sea, amber = "#172b40", "#007669", "#ba530c"
    fig.text(.115, .92, "How quickly does the glider lose altitude?", color=ink,
             size=19, weight="bold")
    fig.text(.115, .865, "Grob 103 Twin II    /    560 kg    /    Four flights over two days in 1982",
             color=ink, size=11)
    for ax in (main, residual):
        ax.set_axisbelow(True)
        ax.grid(axis="y", color="#dce4ea")
        ax.tick_params(colors=ink, length=0, pad=7)
        ax.spines[:].set_visible(False)
    points = np.linspace(speed.min(), speed.max(), 200)
    main.plot(points, exact(*coefficients, points), color=ink, lw=2.2, label="Drag model")
    main.scatter(speed[fit], sink[fit], color=sea, marker="o", s=32, label="Nov 6  ·  fit", zorder=3)
    main.scatter(speed[~fit], sink[~fit], color=amber, marker="^", s=45,
                 label="Nov 13  ·  held out", zorder=3)
    main.set_ylabel("Sink rate (m/s)", labelpad=12, color=ink)
    main.legend(frameon=False, loc="upper left", labelcolor=ink)
    residual.axhline(0, color=ink, lw=1.1)
    residual.scatter(speed[~fit], trials[-1, ~fit]-sink[~fit], color=amber, marker="^", s=37)
    residual.set_ylabel("Prediction − data\n(m/s)", labelpad=9, color=ink)
    residual.set_xlabel("Calibrated airspeed (m/s)", labelpad=7, color=ink)
    residual.set_ylim(-.39, .39)
    residual.set_yticks([-.3, 0, .3])
    fig.text(.115, .024, "Source  ·  R. H. Johnson, Soaring, February 1983, Fig. 2. "
             f"Digitized estimates. Held-out RMS error {rmse:.3f} m/s.", color=ink, size=9)
    fig.savefig(sys.argv[2], dpi=150)
