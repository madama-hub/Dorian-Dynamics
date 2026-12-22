"""Six held-out epochs. This module is never imported by the catalogue compiler."""
from datetime import date, timedelta
from pathlib import Path
import sys

import numpy as np

STUDY = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(STUDY.parents[1] / "worlds" / "solar-system"))
from import_epoch import read_source, vectors
from sources import PAIR, record, request


def query(key, days):
    epochs = ",".join(f"'{2451545+d}.0'" for d in days)
    return request(key, epochs=epochs)


def reference(days, ids):
    dates = []
    for d in days:
        stamp = date(2000, 1, 1) + timedelta(days=d)
        month = "Jan Feb Mar Apr May Jun Jul Aug Sep Oct Nov Dec".split()[stamp.month-1]
        dates.append((f"{2451545+d}.000000000", f"A.D. {stamp.year}-{month}-{stamp.day:02} 12:00:00.0000"))
    values = []
    for key in ids:
        folder = STUDY / "reference" / ("lunar-year-v1" if key in PAIR else "year-v1")
        raw = read_source(folder / f"{key}.json", query(key, days))
        values.append(vectors(raw, key, 0, dates))
    return np.array(np.array(values, dtype=object)*1000, dtype=float).transpose(1,0,2)


if __name__ == "__main__":
    from solar import DAYS, IDS
    lunar = sys.argv[2:] == ["--lunar"]
    if len(sys.argv) != 2 and not lunar:
        sys.exit("usage: checkpoints.py NEW_DIRECTORY [--lunar]")
    directory = Path(sys.argv[1])
    directory.mkdir(exist_ok=True)
    for key in PAIR if lunar else IDS:
        path = directory / f"{key}.json"
        if path.exists():
            read_source(path, query(key, DAYS))
        else:
            record(path, query(key, DAYS))
