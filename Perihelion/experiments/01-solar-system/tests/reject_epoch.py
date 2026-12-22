"""The offline input checks must run even when a changed response has a new checksum."""

from hashlib import sha256
import json
from pathlib import Path
from shutil import copytree
import sys
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "worlds" / "solar-system"))
from import_epoch import ARCHIVE, LUNAR, catalogue


def rejects(directory, reason, lunar=None):
    try:
        catalogue(directory, lunar)
    except ValueError as error:
        if reason not in str(error):
            raise AssertionError(f"expected {reason!r}, got {error}") from error
    else:
        raise AssertionError(f"accepted invalid fixture for {reason}")


cases = [
    (3,"KM-S","AU-D","Output units"),
    (3,"2451545.000000000","2451546.000000000","epoch"),
    (3,".0000 TDB",".0000 UTC","Start time"),
    (3,"ICRF","Ecliptic of J2000.0","Reference frame"),
    (3,"Barycenter (0)","Barycenter (3)","Center body"),
    (3,"GEOMETRIC","APPARENT","Output type"),
    (3,"DE441","DE431","Target body"),
    (3,"Earth-Moon Barycenter (3)","Earth (399)","Target body"),
    (2,"Venus Barycenter (299)","Mercury Barycenter (199)","Target body"),
    (1,"Mercury Barycenter (199)","Mercury Barycenter (399)","Target body"),
    (3,"-2.757028369509406E+07","NaN","nonfinite"),
    (3,"$$EOE","2451546.0,another epoch,\n$$EOE","one state"),
    ("gm","km^3/s^2","m^3/s^2","GM units"),
    ("gm","4.0350323562548019E+05","3.9860043550702266E+05","GM kernel"),
]
with TemporaryDirectory() as tmp:
    directory = Path(tmp) / "epoch"
    copytree(ARCHIVE, directory)
    for key, old, new, reason in cases:
        path = directory / f"{key}.json"
        data = json.loads(path.read_text())
        response = "".join(data["lines"])
        if old not in response:
            raise AssertionError(f"stale test fixture for {reason}")
        response = response.replace(old,new)
        data["lines"] = response.splitlines(True)
        data["sha256"] = sha256(response.encode("ascii")).hexdigest()
        path.write_text(json.dumps(data))
        rejects(directory,reason)
        path.write_bytes((ARCHIVE / path.name).read_bytes())
    original = (ARCHIVE / "3.json").read_text()
    path = directory / "3.json"
    path.write_text(original.replace("REF_PLANE=FRAME", "REF_PLANE=ECLIPTIC"))
    rejects(directory,"request settings")
    path.write_text(original.replace("1.323581","1.323582"))
    rejects(directory,"checksum")
    path.write_text(original)
    for extra in ("399", "301", "3-copy"):
        other=directory / f"{extra}.json"
        other.write_text(original)
        rejects(directory,"mass roster")
        other.unlink()
    path.unlink()
    rejects(directory,"mass roster")
    lunar = Path(tmp) / "lunar"
    copytree(LUNAR, lunar)
    extra = lunar / "3.json"
    extra.write_text(original)
    rejects(ARCHIVE,"lunar roster",lunar)
    extra.unlink()
    moon = lunar / "301.json"
    data = json.loads(moon.read_text())
    lines = data["lines"]
    index = lines.index("$$SOE\n")+1
    row = lines[index].split(",")
    row[2] = "0.0"
    lines[index] = ",".join(row)
    data["sha256"] = sha256("".join(lines).encode("ascii")).hexdigest()
    moon.write_text(json.dumps(data))
    rejects(ARCHIVE,"inconsistent Earth-Moon",lunar)
    moon.unlink()
    rejects(ARCHIVE,"lunar roster",lunar)
print(f"{len(cases)+9} incompatible or corrupt catalogues rejected")
