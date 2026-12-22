"""Independent evaluator for the fixed 4:1 benchmark. Requires only Python 3.10+."""
import argparse
import csv
import json
import math
from pathlib import Path

# Independently specified from BENCHMARK.md, never estimated from the trajectory.
G = 6.67430e-11
MU = (8e13, 2e13)
M1, M2 = (mu / G for mu in MU)
R = 1e8
SPEED = 1000.0
T = 200000 * math.pi
COUNTS = (1000, 2000, 4000)
DEFAULT_OUTPUT = Path(__file__).resolve().parents[1] / "outputs"


def vector(row, name, unit):
    return tuple(row[f"{name}_{a}_{unit}"] for a in "xyz")


def sub(a, b):
    return tuple(x-y for x, y in zip(a, b))


def dot(a, b):
    return math.fsum(x*y for x, y in zip(a, b))


def cross(a, b):
    x, y, z = a
    u, v, w = b
    return (y*w-z*v, z*u-x*w, x*v-y*u)


def weighted(a, b):
    return tuple(M1*x + M2*y for x, y in zip(a, b))


def invariants(r1, r2, v1, v2):
    energy = 0.5*(M1*dot(v1, v1) + M2*dot(v2, v2)) - G*M1*M2/math.dist(r1, r2)
    momentum = weighted(v1, v2)
    angular = weighted(cross(r1, v1), cross(r2, v2))
    center = tuple(x/(M1+M2) for x in weighted(r1, r2))
    return energy, momentum, angular, center


def reference(k, n):
    # At exactly one period the target is exactly the initial position.
    phase = 0.0 if k == n else math.tau*k/n
    radial = (math.cos(phase), math.sin(phase), 0.0)
    tangent = (-radial[1], radial[0], 0.0)
    return tuple(R*x for x in radial), radial, tangent


def require(condition, message):
    if not condition:
        raise ValueError(message)


def measure_run(directory, n):
    with (directory / f"trajectory_{n}.csv").open() as stream:
        samples = [{key: float(value) for key, value in row.items()}
                   for row in csv.DictReader(stream)]
    require(len(samples) == n+1, f"Need all {n+1} samples, rerun with stride 1")
    diagnostics = []
    for k, row in enumerate(samples):
        require(all(map(math.isfinite, row.values())), f"Nonfinite sample {k}/{n}")
        require(row["step"] == k and abs(row["time_s"] - k*T/n) < 1e-8,
                f"Wrong time at {k}/{n}")
        r1, r2 = vector(row, "r1", "m"), vector(row, "r2", "m")
        v1, v2 = vector(row, "v1", "m_s"), vector(row, "v2", "m_s")
        energy, momentum, angular, center = invariants(r1, r2, v1, v2)
        if k == 0:
            e0, p0, l0, c0 = energy, momentum, angular, center
            require(math.hypot(*p0)/((M1+M2)*SPEED) < 1e-15, "Initial momentum")
            require(math.hypot(*c0) < 1e-6, "Initial centering")
            require(sub(r2, r1) == (R, 0, 0) and sub(v2, v1) == (0, SPEED, 0),
                    "Unexpected starting state")
            reduced_mass = M1*M2/(M1+M2)
            require(abs(e0/reduced_mass + 500000) < 1e-8, "Initial energy")
            require(abs(l0[2]/reduced_mass - 1e11) < 1e-3, "Initial angular momentum")

        q, radial, tangent = reference(k, n)
        error = sub(sub(r2, r1), q)
        target_cm = tuple(x + row["time_s"]*p/(M1+M2) for x, p in zip(c0, p0))
        values = dict(step=k, time_s=row["time_s"], ref_qx_m=q[0], ref_qy_m=q[1],
                      position_error_m=math.hypot(*error),
                      radial_m=dot(error, radial), tangential_m=dot(error, tangent),
                      energy_J=energy, energy_change_rel=(energy-e0)/abs(e0),
                      angular_error_rel=math.dist(angular, l0)/math.hypot(*l0),
                      cm_drift_m=math.dist(center, target_cm),
                      momentum_kg_m_s=math.hypot(*momentum),
                      momentum_error_scaled=math.dist(momentum, p0)/((M1+M2)*SPEED))
        require(all(map(math.isfinite, values.values())), f"Nonfinite diagnostic {k}/{n}")
        diagnostics.append(values)
    write_csv(directory / f"diagnostics_{n}.csv", diagnostics)
    last = diagnostics[-1]
    result = dict(steps=n, h_s=T/n, predicted_m=R*math.tau/3*(math.tau/n)**2,
                  final_m=last["position_error_m"], final_tangential_m=last["tangential_m"],
                  final_energy_rel=last["energy_change_rel"], ratio="", order="")
    for key in ("position_error_m", "energy_change_rel", "angular_error_rel", "cm_drift_m",
                "momentum_kg_m_s", "momentum_error_scaled"):
        peak = max(diagnostics, key=lambda row: abs(row[key]))
        result[f"max_{key}"] = abs(peak[key])
        result[f"step_max_{key}"] = peak["step"]
    return result


def write_csv(path, rows):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def validate(results):
    # Predeclared limits in BENCHMARK.md. Check the maximum over every step.
    for r in results:
        n = r["steps"]
        limits = {"max_energy_change_rel": 1e-8, "max_angular_error_rel": 1e-11,
                  "max_cm_drift_m": 1e-3, "max_momentum_error_scaled": 1e-11}
        for name, limit in limits.items():
            require(r[name] < limit, f"N={n}: {name} = {r[name]} exceeds {limit}")
        require(r["final_tangential_m"] < 0, f"N={n}: expected phase lag")
        if n in (1000, 2000):
            require(r["final_m"]/R < {1000: 1e-4, 2000: 2.5e-5}[n], f"N={n}: endpoint")
            require(abs(r["final_m"]/r["predicted_m"] - 1) < 0.01, f"N={n}: prediction")
        if r["order"] != "":
            require(1.9 <= r["order"] <= 2.1, f"N={n}: convergence order {r['order']}")


def evaluate(directory):
    meta = json.loads((directory / "manifest.json").read_text())
    require(meta["stride_steps"] == 1, "Full diagnostics require --stride 1")
    require(tuple(meta["mu_m3_s2"]) == MU and meta["G_m3_kg_s2"] == G and
            meta["separation_m"] == R and abs(meta["period_s"]-T) < 1e-8,
            "This evaluator only accepts the idealized 4:1 binary")
    results = [measure_run(directory, n) for n in COUNTS]
    for coarse, fine in zip(results, results[1:]):
        require(fine["final_m"] > 0 and coarse["final_m"] > 0, "Unresolved error")
        fine["ratio"] = coarse["final_m"] / fine["final_m"]
        fine["order"] = math.log2(fine["ratio"])
    write_csv(directory / "summary.csv", results)
    print("steps   final (m)    peak (m)    max |dE/E|   max |dL|/L   COM (m)    scaled dP    p")
    for r in results:
        p = f"{r['order']:.7f}" if r["order"] != "" else "—"
        print(f"{r['steps']:5}  {r['final_m']:11.5f}  {r['max_position_error_m']:11.5f}"
              f"  {r['max_energy_change_rel']:11.3e}  {r['max_angular_error_rel']:11.3e}"
              f"  {r['max_cm_drift_m']:9.2e}  {r['max_momentum_error_scaled']:11.3e}    {p}")
    validate(results)
    return results


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", nargs="?", type=Path, default=DEFAULT_OUTPUT)
    evaluate(parser.parse_args().directory)
    print("Benchmark passed.")
