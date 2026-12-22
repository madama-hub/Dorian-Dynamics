"""Exercise the actual command-line writer in an isolated output directory."""
import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile


def capture(directory, stride):
    subprocess.run([sys.argv[1], directory, "--stride", str(stride)], check=True)
    metadata = json.loads((directory / "manifest.json").read_text())
    if metadata["stride_steps"] != stride:
        raise ValueError("Wrong recorded stride")
    result = {}
    for n in (1000, 2000, 4000):
        with (directory / f"trajectory_{n}.csv").open() as stream:
            rows = list(csv.DictReader(stream))
        expected = sorted(set(range(0, n + 1, stride)) | {n})
        if [int(row["step"]) for row in rows] != expected:
            raise ValueError(f"Incorrect recording schedule for {n} steps")
        result[n] = rows
    return result


with tempfile.TemporaryDirectory() as tmp:
    root = Path(tmp)
    full = capture(root / "full", 1)
    sparse = capture(root / "sparse", 37)
    for n, rows in sparse.items():
        for row in rows:
            if row != full[n][int(row["step"])]:
                raise ValueError(f"Cadence changed state at step {row['step']} of {n}")
    for invalid in ("0", "-1", "1.5", "2x"):
        status = subprocess.run([sys.argv[1], root / "bad", "--stride", invalid])
        if status.returncode == 0:
            raise ValueError(f"Accepted invalid stride {invalid}")
    print("All recorded fields match at every shared step, including the three endpoints.")
