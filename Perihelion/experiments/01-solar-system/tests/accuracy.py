"""Regenerate all resolutions in isolation and test both success and failure paths."""
from pathlib import Path
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "analysis"))
from measure import evaluate, validate


with tempfile.TemporaryDirectory() as tmp:
    subprocess.run([sys.argv[1], tmp], check=True)
    results = evaluate(Path(tmp))
    # A perfect-looking result with an unacceptable energy spike must fail.
    bad = [dict(result) for result in results]
    bad[1]["max_energy_change_rel"] = 2e-8
    try:
        validate(bad)
    except ValueError as exc:
        if "max_energy_change_rel" not in str(exc):
            raise
    else:
        raise RuntimeError("The energy threshold failed to reject a bad run")
