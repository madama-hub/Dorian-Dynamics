"""Offline compiler for the frozen JPL epoch. No networking or trajectory propagation."""

import csv
from datetime import datetime, timedelta
from decimal import Decimal
from hashlib import sha256
import json
import math
from pathlib import Path
import re
import sys

from sources import GM_URL, IDS, PAIR, request

ARCHIVE = Path(__file__).parent / "jd2451545-v1"
LUNAR = ARCHIVE.parent / "earth-moon-v1"
RESOLVED = tuple(399 if key == 3 else key for key in IDS) + (301,)
NAMES = {10: "Sun", 1: "Mercury", 2: "Venus", 3: "Earth-Moon", 4: "Mars",
         5: "Jupiter", 6: "Saturn", 7: "Uranus", 8: "Neptune", 399: "Earth", 301: "Moon"}
# Horizons returns the center number for these two satellite-free systems.
REPORTED = {1: 199, 2: 299}
CALENDAR = "A.D. 2000-Jan-01 12:00:00.0000"


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def read_source(path, expected_url):
    record = json.loads(path.read_text(encoding="utf-8"))
    require(record["url"] == expected_url, f"{path}: unexpected source or request settings")
    retrieved = datetime.fromisoformat(record["retrieved_utc"])
    require(retrieved.utcoffset() == timedelta(0), f"{path}: missing UTC retrieval time")
    raw = "".join(record["lines"])
    require(sha256(raw.encode("ascii")).hexdigest() == record["sha256"],
            f"{path}: response checksum mismatch")
    return raw


def gravitational_parameters(raw):
    require(raw.startswith("KPL/PCK") and "All units are km^3/s^2" in raw, "GM units")
    # Pin this specific NAIF kernel even if its upstream URL later serves different data.
    require(sha256(raw.encode("ascii")).hexdigest() ==
            "924ddf4fb9ead9fe8a1aa55780bcabde40b09d00065d58226e24b68d8092f140",
            "expected the archived DE440 GM kernel")
    gm = {}
    for key in (*IDS, 199, 299, 399, 301):
        matches = re.findall(rf"^\s*BODY{key}_GM\s*=\s*\(\s*(\S+)\s*\)", raw, re.MULTILINE)
        require(len(matches) == 1, f"missing or duplicate GM for {key}")
        value = Decimal(matches[0].replace("D", "E"))
        require(value.is_finite() and value > 0, f"invalid GM for {key}")
        gm[key] = value
    require(gm[1] == gm[199] and gm[2] == gm[299], "inconsistent Mercury/Venus GM")
    require(abs(gm[3]-gm[399]-gm[301]) < Decimal("1e-9"), "inconsistent Earth-Moon GM")
    return gm


def vectors(raw, target, center, dates):
    require(raw.count("$$SOE") == raw.count("$$EOE") == 1, "expected one data block")
    header, data = raw.split("$$SOE")
    header = [" ".join(line.split()) for line in header.splitlines()]
    name = NAMES[target] + ("" if target in (10, *PAIR) else " Barycenter")
    number = REPORTED.get(target, target)
    origin = {0: "Solar System Barycenter (0)", 10: "Sun (10)"}[center]
    for field in (
        "API SOURCE: NASA/JPL Horizons API",
        f"Target body name: {name} ({number}) {{source: DE441}}",
        f"Center body name: {origin} {{source: DE441}}",
        "Center-site name: BODY CENTER",
        f"Start time : {dates[0][1]} TDB", f"Stop time : {dates[-1][1]} TDB",
        "Output units : KM-S", "Output type : GEOMETRIC cartesian states",
        "Output format : 2 (position and velocity)", "Reference frame : ICRF",
        "JDTDB, Calendar Date (TDB), X, Y, Z, VX, VY, VZ,",
    ):
        key = field.split(":")[0] + ":" if ":" in field else "JDTDB,"
        require([line for line in header if line.startswith(key)] == [field],
                f"target {target}: expected {field}")
    rows = list(csv.reader(data.split("$$EOE")[0].strip().splitlines(), skipinitialspace=True))
    require(len(rows) == len(dates),
            "expected one state" if len(dates)==1 else f"expected {len(dates)} states")
    result = []
    for row, (jd, calendar) in zip(rows, dates):
        require(len(row) == 9 and row[-1] == "", "invalid state columns")
        require(row[0] == jd and row[1] == calendar, "unexpected epoch")
        values = tuple(Decimal(x) for x in row[2:8])
        require(all(x.is_finite() for x in values), f"nonfinite state for {target}")
        result.append(values)
    return result


def vector(raw, target, center=0):
    return vectors(raw, target, center, [("2451545.000000000", CALENDAR)])[0]


def catalogue(directory=ARCHIVE, lunar=None):
    # This edition has a closed roster. In particular 3 already contains 399 and 301.
    expected = {f"{i}.json" for i in IDS} | {"gm.json"}
    require({p.name for p in directory.glob("*.json")} == expected,
            "incomplete or overlapping mass roster")
    gm = gravitational_parameters(read_source(directory / "gm.json", GM_URL))
    ids = IDS
    states = {key: vector(read_source(directory / f"{key}.json", request(key)), key)
              for key in IDS}
    if lunar is not None:
        require({p.name for p in lunar.glob("*.json")} == {f"{i}.json" for i in PAIR},
                "incomplete or overlapping lunar roster")
        for key in PAIR:
            states[key] = vector(read_source(lunar / f"{key}.json", request(key)), key)
        # Compare all six coordinates before rounding. Never propagate the aggregate too.
        for j, value in enumerate(states[3]):
            center = sum(gm[i]*states[i][j] for i in PAIR) / sum(gm[i] for i in PAIR)
            require(abs(center-value) < Decimal("1e-7" if j < 3 else "1e-10"),
                    "inconsistent Earth-Moon barycenter")
        ids = RESOLVED
    output = []
    seen_positions = set()
    for key in ids:
        state = states[key]
        # Scale the decimal source first, then round to binary64 exactly once.
        mu = float(gm[key] * 10**9)
        xyz = [float(x * 1000) for x in state]
        require(all(math.isfinite(x) for x in xyz), f"SI overflow for {key}")
        require(all(x != 0 or y == 0 for x, y in zip(xyz, state)), f"SI underflow for {key}")
        r, v = xyz[:3], xyz[3:]
        require(math.hypot(*r) > 0 and math.hypot(*v) > 0, f"zero vector for {key}")
        require(tuple(r) not in seen_positions, f"coincident position for {key}")
        seen_positions.add(tuple(r))
        output.append(f'    {{{key}, {REPORTED.get(key,key)}, "{NAMES[key]}", '
                      f'{{{mu}, {{{r[0]}, {r[1]}, {r[2]}}}, {{{v[0]}, {v[1]}, {v[2]}}}}}}},')
    return "\n".join(output) + "\n"


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit("usage: python3 import_epoch.py BASELINE.inc LUNAR.inc")
    Path(sys.argv[1]).write_text(catalogue(), encoding="ascii")
    Path(sys.argv[2]).write_text(catalogue(lunar=LUNAR), encoding="ascii")
