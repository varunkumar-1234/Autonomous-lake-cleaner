"""Generate staged three-hull diagnostics from the V0.2 case builder."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from dataclasses import dataclass

BASE = Path(__file__).resolve().parent
V02 = BASE.parent / "AQUA-HIVE-V0.2"
sys.path.insert(0, str(V02))
from cfd import create_file
from overset import overset


@dataclass(frozen=True)
class Coupling:
    initial_dt: float
    maximum_dt: float
    acceleration_relaxation: float
    pressure_corrections: int
    outer_corrections: int
    correct_fringe_flux: bool
    move_outer: bool


TRIALS = {
    "relaxed": Coupling(.0005, .002, .08, 3, 2, True, True),
    "small-step": Coupling(.00025, .0005, .12, 3, 1, False, False),
    "geometric": Coupling(.00025, .0005, .12, 3, 1, False, False),
    "extended-geometric": Coupling(.00025, .005, .12, 3, 1, False, False),
}


def rewrite(path, edits):
    data = path.read_text(encoding="ascii")
    for old, new in edits:
        if old not in data:
            raise RuntimeError(f"Missing expected V0.2 setting {old!r} in {path.name}")
        data = data.replace(old, new)
    path.write_text(data, encoding="ascii", newline="\n")


def make(root, variant, duration, *, hardware="clear", collector=False, coupled=True, jets=True, mesh="coarse", interpolation="inverseDistance", fixed_hulls=False):
    coeff = TRIALS[variant]
    if fixed_hulls and coupled:
        raise ValueError("The fixed-hull diagnostic cannot attach the actuator restraint.")
    spec = overset(root, 3, True, .25, "cross", duration, mesh, coeff.maximum_dt,
                   coupled=coupled, steering_jets=jets, hardware=hardware, collector=collector, ramp=15)
    bg = root / "background"
    rewrite(bg / "constant" / "dynamicMeshDict", [
        ("accelerationRelaxation .6;", f"accelerationRelaxation {coeff.acceleration_relaxation:g};"),
        ("accelerationDamping .9;", "accelerationDamping 1;"),
    ])
    rewrite(bg / "system" / "fvSolution", [
        ("nOuterCorrectors 1;", f"nOuterCorrectors {coeff.outer_corrections};"),
        ("nCorrectors 2;", f"nCorrectors {coeff.pressure_corrections};"),
        ("oversetAdjustPhi no;", "oversetAdjustPhi " + ("yes" if coeff.correct_fringe_flux else "no") + ";\n"
         + "    moveMeshOuterCorrectors " + ("yes" if coeff.move_outer else "no") + ";"),
    ])
    restart_output = f"writeInterval {min(2.,duration/4):g};"
    rewrite(bg / "system" / "controlDict", [
        (f"deltaT {coeff.maximum_dt:g};", f"deltaT {coeff.initial_dt:g};"),
        ("maxCo .42;", "maxCo .35;"),
        ("maxAlphaCo .3;", "maxAlphaCo .2;"),
        (restart_output, f"writeInterval {min(duration, 15):g};"),
    ])
    if variant.endswith("geometric"):
        geometric_water(bg)
    if interpolation == "trackingInverseDistance":
        rewrite(bg / "system" / "fvSchemes", [
            ("method inverseDistance;",
             "method trackingInverseDistance; searchBoxDivisions ((48 48 48) (48 48 48) (48 48 48) (48 48 48));")])
    elif interpolation != "inverseDistance":
        rewrite(bg / "system" / "fvSchemes", [("method inverseDistance;", f"method {interpolation};")])
    if fixed_hulls:
        create_file(bg, "constant/dynamicMeshDict", "dynamicFvMesh dynamicOversetFvMesh;\nsolvers {}")
    extrema = """    fieldExtrema
    {
        type fieldMinMax; libs (fieldFunctionObjects);
        fields (U p_rgh alpha.water); location true;
        writeControl timeStep; writeInterval 1;
        executeControl timeStep; executeInterval 1;
    }
"""
    append = bg / "system/controlDict"
    rewrite(append, [("    gauges\n", extrema+"    gauges\n")])
    spec["interpolation"] = interpolation
    spec["fixed_hulls"] = fixed_hulls
    spec["stabilization"] = vars(coeff)
    spec["diagnostic"] = duration < 180
    spec["setup_variant"] = variant
    notice = json.dumps(spec, indent=2) + "\n"
    (root / "case.json").write_text(notice, encoding="utf-8", newline="\n")
    return spec


def geometric_water(case):
    water = """field alpha.water;
type plane;
origin (0 0 0);
normal (0 0 -1);
"""
    create_file(case, "system/setAlphaFieldDict", water)




def make_fixed_refinement(case, mesh, *, boundary_refined=False):
    from cfd import generate

    generate(case, mesh=mesh, dt=.015 if boundary_refined else .01)
    geometric_water(case)
    if boundary_refined:
        rewrite(case/"system"/"snappyHexMeshDict", [
            ("hull0 {level (1 1)", "hull0 {level (2 2)")])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--variant", choices=tuple(TRIALS), default="relaxed")
    parser.add_argument("--duration", type=float, default=.025)
    parser.add_argument("--hardware", choices=("clear","pump","baffles"), default="clear")
    parser.add_argument("--mesh", choices=("coarse","medium","fine"), default="coarse")
    parser.add_argument("--interpolation", choices=("inverseDistance","cellVolumeWeight","trackingInverseDistance"),
                        default="inverseDistance")
    parser.add_argument("--fixed-hulls", action="store_true")
    parser.add_argument("--collector", action="store_true")
    parser.add_argument("--passive", dest="coupled", action="store_false")
    parser.add_argument("--jets-off", dest="jets", action="store_false")
    options=vars(parser.parse_args())
    output=options.pop("output")
    print(json.dumps(make(output, **options), indent=2))
