"""Record the public inputs for the JD 2451545.0 TDB example, only on explicit request."""

from datetime import datetime, timezone
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys
from urllib.parse import urlencode

IDS = (10, 1, 2, 3, 4, 5, 6, 7, 8)
PAIR = (399, 301)
GM_URL = "https://naif.jpl.nasa.gov/pub/naif/generic_kernels/pck/gm_de440.tpc"


def request(target, center=0, epochs="2451545.0"):
    query = dict(format="text", COMMAND=target, OBJ_DATA="NO", MAKE_EPHEM="YES",
                 EPHEM_TYPE="VECTORS", CENTER=f"500@{center}", TLIST=epochs,
                 TLIST_TYPE="JD", REF_SYSTEM="ICRF", REF_PLANE="FRAME", VEC_TABLE=2,
                 VEC_CORR="NONE", OUT_UNITS="KM-S", TIME_TYPE="TDB", CSV_FORMAT="YES")
    return "https://ssd.jpl.nasa.gov/api/horizons.api?" + urlencode(query)


def record(path, url):
    # Keep even trailing spaces and line endings, so the digest covers the response bytes.
    data = subprocess.check_output(["curl", "--silent", "--show-error", "--fail",
                                    "--retry", "2", "--max-time", "40", url])
    if not (b"$$SOE" in data if url != GM_URL else b"BODY10_GM" in data):
        raise ValueError(f"{url} returned no data")
    archive = dict(url=url, retrieved_utc=datetime.now(timezone.utc).isoformat(timespec="seconds"),
                   sha256=sha256(data).hexdigest(), lines=data.decode("ascii").splitlines(True))
    with path.open("x", encoding="utf-8") as out:
        json.dump(archive, out, indent=2)
        out.write("\n")
    print(path, archive["sha256"], flush=True)


if __name__ == "__main__":
    lunar = sys.argv[2:] == ["--lunar"]
    if len(sys.argv) != 2 and not lunar:
        sys.exit("usage: python3 sources.py NEW_DIRECTORY [--lunar]")
    directory = Path(sys.argv[1])
    directory.mkdir()
    # Horizons accepts one API request at a time.
    for target in PAIR if lunar else IDS:
        record(directory / f"{target}.json", request(target))
    if lunar:
        sys.exit(0)  # Reuse the pinned kernel from the baseline archive.
    record(directory / "gm.json", GM_URL)
    # This independent origin check belongs only in the experiment's tests.
    record(directory / "check-3-from-sun.json", request(3, 10))
