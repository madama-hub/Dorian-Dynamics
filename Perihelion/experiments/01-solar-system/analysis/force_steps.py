"""Repeat the asymmetric flights at three time steps without changing app saves."""

import argparse
from pathlib import Path
import shutil
import subprocess
import tempfile

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--refine", action="store_true", help="Include two finer time steps")
args = parser.parse_args()
root = Path(__file__).resolve().parents[3]
sim = root / "simulation"
probe = r"""
#include "aircraft.hpp"
#include "ascent.hpp"
#include <iostream>
#include <iomanip>
int main() {
    using namespace solar;
    using namespace std::chrono_literals;
    Aircraft d;
    d.parts={{PartKind::jet,0,.78,0,2.1,1}};
    PlaneFlight f(d);
    f.launch();
    f.advance(24s);
    Rocket r;
    r.parts={{PartKind::booster,0,0,0,1,1}};
    Ascent a(r);
    a.rate=0;
    a.launch();
    auto locked=a;
    locked.setGimbal(false);
    locked.advance(10s);
    a.advance(10s);
    if (f.done() || a.done() || locked.done() || f.seconds()!=24 ||
        a.seconds()!=10 || locked.seconds()!=10) return 1;
    std::cout << std::setprecision(12)
              << f.hz << " Hz aircraft, 24 s   z " << f.z << " m, heading " << f.heading << " deg\n"
              << a.hz << " Hz rocket,   10 s   z " << a.state.position.z
              << " m, yaw " << a.yaw << " deg, locked z " << locked.state.position.z << " m\n";
}
"""

with tempfile.TemporaryDirectory() as tmp:
    work = Path(tmp)
    (work / "probe.cpp").write_text(probe)
    for name in ("ascent", "aircraft"):
        shutil.copyfile(sim / f"{name}.cpp", work / f"{name}.cpp")
    for scale in ((1, 2, 4, 8, 16) if args.refine else (1, 2, 4)):
        # The world tick stays fixed at 28.125 s. Keep the 8 rotation
        # substeps per ascent step as both intervals are refined together.
        for name, old, new in [
            ("aircraft", "int hz=120", f"int hz={120 * scale}"),
            ("ascent", "int hz=8, stepsPerWorld=225",
             f"int hz={8 * scale}, stepsPerWorld={225 * scale}"),
        ]:
            source = (sim / f"{name}.hpp").read_text()
            if source.count(old) != 1:
                raise RuntimeError(f"Check the step size in {name}.hpp")
            (work / f"{name}.hpp").write_text(source.replace(old, new))
        subprocess.run([
            "clang++", "-O2", "-std=c++20", "-I", sim, "-I", root / "engine/include",
            "-I", root / "worlds/solar-system", "probe.cpp", "ascent.cpp", "aircraft.cpp",
            root / "build/libsolar_session.a", root / "build/libsolar_catalogue.a",
            root / "build/libperihelion.a",
            "-o", "probe"
        ], cwd=work, check=True)
        subprocess.run([work / "probe"], check=True)
