"""Independent check of the binary64 state exported by the shared C++ catalogue."""

import csv
from decimal import Decimal as D, getcontext
import io
import json
from pathlib import Path
import re
import subprocess
import sys

study = Path(__file__).resolve().parents[1]
world = study.parents[1] / "worlds" / "solar-system"
sys.path.insert(0, str(world))
from import_epoch import read_source, vector
from sources import request

getcontext().prec = 50
archive = world / "jd2451545-v1"


def raw(key):
    return "".join(json.loads((archive / f"{key}.json").read_text())["lines"])


def norm(values):
    return sum(x*x for x in values).sqrt()


def subtract(a, b):
    return [x-y for x, y in zip(a, b, strict=True)]


def relative_error(a, b):
    return norm(subtract(a, b)) / norm(b)


def check(valid, message):
    if not valid:
        raise AssertionError(message)


table = subprocess.check_output([sys.argv[1]], text=True)
rows = list(csv.DictReader(io.StringIO(table)))
check([int(r["id"]) for r in rows] == [10,1,2,3,4,5,6,7,8], "mass IDs or order")
kernel = raw("gm")
states = {}
errors = []
for row in rows:
    key = int(row["id"])
    check(int(row["horizons_id"]) == {1:199,2:299}.get(key,key), "returned ID mismatch")
    check(row["origin"] == "0" and row["frame"] == "ICRF" and D(row["jd_tdb"]) == 2451545,
          "exported frame or epoch")
    # Read the original decimal strings separately. Recover exact C++ binary64
    # values through their 17-digit CSV representation, then undo the SI scaling.
    original = raw(key).split("$$SOE")[1].split("$$EOE")[0].strip().rstrip(",")
    reference = [D(x) for x in original.split(",")[2:]]
    fields = ("x_m","y_m","z_m","vx_m_s","vy_m_s","vz_m_s")
    state = [D.from_float(float(row[k])) for k in fields]
    states[key] = state
    converted = [x/1000 for x in state]
    gm_text = re.search(rf"BODY{key}_GM\s*=\s*\(\s*(\S+)", kernel).group(1)
    gm = D(gm_text.replace("D","E"))
    gm_back = D.from_float(float(row["gm_m3_s2"])) / 10**9
    diff = (relative_error(converted[:3], reference[:3]),
            relative_error(converted[3:], reference[3:]), abs(gm_back/gm-1))
    print(f'{row["name"]:12} relative errors r, v, GM', *(f"{x:.4e}" if x else "0" for x in diff))
    check(max(diff) < D("1e-14"), f"failed SI round trip for {key}")
    errors.append(diff)
print("Max relative errors r, v, GM", *(f"{max(col):.6e}" for col in zip(*errors)))

# Same epoch, different query center. Only the test can see this response.
control = read_source(study / "reference/check-3-from-sun.json", request(3,10))
direct = [x*1000 for x in vector(control, 3, 10)]
relative = subtract(states[3], states[10])
residual = subtract(relative, direct)
dr, dv = norm(residual[:3]), norm(residual[3:])
print(f"Sun to Earth-Moon {norm(relative[:3])/1000:.6f} km, {norm(relative[3:])/1000:.9f} km/s")
print(f"Sun-relative cross-check {dr:.6e} m and {dv:.6e} m/s")
check(dr < D("0.001") and dv < D("1e-9"), "inconsistent Sun-relative vectors")
