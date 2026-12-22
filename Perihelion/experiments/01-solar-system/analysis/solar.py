"""Stages 6 and 7. Check convergence before reading a single later Horizons vector."""
import argparse
import csv
import io
from pathlib import Path
import subprocess

import numpy as np
from scipy.integrate import solve_ivp

DAYS = [1, 7, 30, 90, 180, 365]
IDS = [10, 1, 2, 3, 4, 5, 6, 7, 8]
LUNAR_IDS = [10, 1, 2, 399, 4, 5, 6, 7, 8, 301]
GRIDS = [24 * 2**k for k in range(8)]


def check(ok, reason):
    if not ok:
        raise ValueError(reason)


def norm(x):
    return np.linalg.norm(x, axis=-1)


def independent(initial, gm, rtol, metres):
    # Directed sum on all sources at once, independently of the C++ pair loop.
    def rhs(t, flat):
        state = flat.reshape(len(gm), 6)
        r = state[:, :3]
        delta = r[None, :, :] - r[:, None, :]
        distances = norm(delta)
        np.fill_diagonal(distances, np.inf)
        acc = ((gm / distances**3)[:, :, None] * delta).sum(axis=1)
        return np.column_stack((state[:, 3:], acc)).ravel()

    times = np.array(DAYS)*86400
    atol = np.tile([metres]*3 + [metres*1e-6]*3, len(gm))
    sol = solve_ivp(rhs, (0, times[-1]), initial.ravel(), method="DOP853",
                    t_eval=times, rtol=rtol, atol=atol)
    check(sol.success, sol.message)
    print(f"DOP853 rtol={rtol}, atol={metres} m, {metres*1e-6} m/s, {sol.nfev} evaluations")
    return sol.y.T.reshape(len(DAYS), len(gm), 6)


def measure(args):
    ids = IDS if args.baseline else LUNAR_IDS
    flags = ["--baseline"] if args.baseline else []

    def execute(program, *options):
        return subprocess.check_output([program, *options, *flags], text=True)

    epoch = list(csv.DictReader(io.StringIO(execute(args.epoch))))
    check([int(r["id"]) for r in epoch] == ids, "initial roster")
    names = [r["name"] for r in epoch]
    gm = np.array([float(r["gm_m3_s2"]) for r in epoch])
    initial = np.array([[float(r[k]) for k in ("x_m","y_m","z_m","vx_m_s","vy_m_s","vz_m_s")]
                        for r in epoch])
    def observables(states):
        if args.baseline:
            return states
        earth, moon = ids.index(399), ids.index(301)
        relative = states[:,moon]-states[:,earth]
        center = states[:,earth]+gm[moon]/(gm[earth]+gm[moon])*relative
        return np.concatenate((states,center[:,None,:],relative[:,None,:]),axis=1)

    labels = ids if args.baseline else ids + [3, "301-399"]
    if not args.baseline:
        names += ["Earth-Moon", "Moon from Earth"]
    solutions, changes = [], []
    if args.output:
        args.output.mkdir(parents=True, exist_ok=True)
    for n in GRIDS:
        raw = execute(args.runner, str(n))
        data = np.loadtxt(io.StringIO(raw), delimiter=",", skiprows=1).reshape(366, len(ids), 14)
        check(np.isfinite(data).all(), "nonfinite state")
        check((data[:, :, 0] == np.arange(366)[:, None]).all() and
              (data[:, :, 1] == ids).all(), "days or IDs")
        check((data[:, :, 8] == n*data[:, :, 0]).all() and
              (data[:, :, 9] == data[:, :, 8]+1).all(), "step or force count")
        check(np.array_equal(initial, data[0, :, 2:8]), "different start")
        if args.output:
            (args.output / f"daily_{n}.csv").write_text(raw)
        states = observables(data[DAYS, :, 2:8])
        if solutions:
            changes.append(norm((states-solutions[-1])[:, :, :3]))
        solutions.append(states)
        print(f"h={86400/n:9g} s, calls={365*n+1:8d}, max change (m)",
              f"{changes[-1].max():.6g}" if changes else "—")
    print("Daily peak |dE/E|, |dL|/|L|, |dP|/sum|p|, COM drift (m)",
          np.abs(data[:, 0, 10:]).max(axis=0))
    fine = solutions[-1]
    check(changes[-1].max() < 1000, "refine the Verlet grid")
    # Small changes may be dominated by subtracting large barycentric coordinates.
    resolved = changes[-1] > 1
    order = np.zeros_like(changes[-1])
    order[resolved] = np.log2(changes[-2][resolved]/changes[-1][resolved])
    print("Resolved order (>1 m)", order[resolved].min(), order[resolved].max(),
          "cases", resolved.sum())
    check(resolved.any() and np.all((order[resolved] >= 1.8) & (order[resolved] <= 2.2)),
          "inspect convergence")
    coarse = observables(independent(initial, gm, 2e-12, 1e-3))
    tight = observables(independent(initial, gm, 5e-14, 1e-5))
    sensitivity = norm((coarse-tight)[:, :, :3])
    pos = norm((fine-tight)[:, :, :3])
    vel = norm((fine-tight)[:, :, 3:])
    print("DOP853 tightening (m)", sensitivity.max(), "Verlet discrepancy (m, m/s)",
          pos.max(), vel.max())
    check(sensitivity.max() < 100 and pos.max() < 1000, "independent check failed")
    if args.numerical_only:
        return
    from checkpoints import reference
    observed = reference(DAYS, ids)
    if not args.baseline:
        relative = observed[:,ids.index(301)] - observed[:,ids.index(399)]
        observed = np.concatenate((observed,reference(DAYS,[3]),relative[:,None,:]),axis=1)
    check(observed.shape == fine.shape and np.isfinite(observed).all(), "invalid comparison states")
    dr, dv = norm((fine-observed)[:, :, :3]), norm((fine-observed)[:, :, 3:])
    # Qualify the position comparison with a conservative empirical scale.
    scale = np.maximum.reduce([pos, sensitivity, changes[-1]/3])
    speed_scale = np.maximum.reduce([vel, norm((coarse-tight)[:, :, 3:]),
                                    norm((fine-solutions[-2])[:, :, 3:])/3])
    rows = [["day", "id", "name", "position_km", "velocity_m_s", "refinement_m",
             "order_above_1m", "dop853_m", "dop853_m_s", "tightening_m", "position_flag", "velocity_flag"]]
    for k, day in enumerate(DAYS):
        for i, name in enumerate(names):
            flag = "comparable" if dr[k,i] <= 3*scale[k,i] else ""
            speed_flag = "comparable" if dv[k,i] <= 3*speed_scale[k,i] else ""
            rows.append([day, labels[i], name, dr[k,i]/1000, dv[k,i], changes[-1][k,i],
                         order[k,i] if resolved[k,i] else "", pos[k,i], vel[k,i], sensitivity[k,i],
                         flag, speed_flag])
            print(f"{day:3} {name:11} {dr[k,i]/1000:.7g} km {dv[k,i]:.7g} m/s {flag} {speed_flag}")
    if args.output:
        with (args.output / "comparison.csv").open("w", newline="") as stream:
            csv.writer(stream).writerows(rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runner")
    parser.add_argument("epoch")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--baseline", action="store_true")
    parser.add_argument("--numerical-only", action="store_true")
    measure(parser.parse_args())
