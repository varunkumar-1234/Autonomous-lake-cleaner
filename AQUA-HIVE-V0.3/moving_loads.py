"""Matched body-axis force measurements on the original three moving hulls."""
import argparse
import json
import math
from pathlib import Path
import re
import subprocess

from stabilize import make, rewrite, V02
from inspect_cfd import series


SETTINGS = {"coarse": ("coarse", .001), "medium": ("medium", .001),
            "fine": ("fine", .001), "fine-half": ("fine", .0005)}


def solve(root, label, duration):
    case = root / label
    src = case / "input"
    if case.exists():
        raise FileExistsError(case)
    mesh, dt = SETTINGS[label]
    spec = make(src, "extended-geometric", duration, mesh=mesh, interpolation="cellVolumeWeight")
    control = src / "background/system/controlDict"
    objects = []
    for i in range(3):
        objects.append(f"""    hull{i}Loads
    {{
        type forces; libs (forces); patches (hull{i}); p p; U U; rho rho;
        CofR (0 0 0); writeControl timeStep; writeInterval 1;
    }}
""")
    rewrite(control, [("adjustTimeStep true;", "adjustTimeStep false;"),
                      ("deltaT 0.00025;", f"deltaT {dt:g};"),
                      ("maxDeltaT 0.005;", f"maxDeltaT {dt:g};"),
                      ("    gauges\n", "".join(objects) + "    gauges\n")])
    spec.update(dt_max_s=dt, fixed_time_step_s=dt)
    (src/"case.json").write_text(json.dumps(spec,indent=2)+"\n",encoding="utf-8")
    subprocess.run(["bash",str(V02/"run_overset.sh"),str(src),str(case/"result")],check=True)


def axial(root, label):
    result=root/label/"result"
    bg=result/"background"
    log=(bg/"log.overInterDyMFoam").read_text()
    spec=json.loads((result/"case.json").read_text())
    if (result/"exit-status").read_text().strip()!="0" or not re.search(r"^End$",log,re.M):
        raise ValueError(f"{label} did not finish cleanly")
    steps=re.split(r"^Time = ([\d.eE+-]+)\s*$",log,flags=re.M)
    stamp=float(steps[-2])
    if abs(stamp-spec["duration_s"])>1e-8:
        raise ValueError(f"{label} ended at {stamp}")
    orientations=re.findall(r"Orientation:\s*\(([^()]*)\)",steps[-1])
    if len(orientations)!=3:
        raise ValueError(f"{label} has {len(orientations)} terminal hull orientations")
    values=[]
    for i,orientation in enumerate(orientations):
        rotation=list(map(float,orientation.split()))
        samples=list(series(bg/f"postProcessing/hull{i}Loads/0/force.dat"))
        if len(rotation)!=9 or abs(samples[-1][0]-stamp)>1e-8:
            raise ValueError(f"{label} hull {i} lacks a synchronized force sample")
        values.append(sum(a*b for a,b in zip(samples[-1][1:4],rotation[::3])))
    if not all(map(math.isfinite,values)):
        raise ValueError("Nonfinite body force")
    return values


def report(root):
    forces={label:axial(root,label) for label in SETTINGS}
    def change(first,second):
        return [100*abs(b-a)/abs(a) if a else None for a,b in zip(forces[first],forces[second])]
    mesh=change("medium","fine")
    time=change("fine","fine-half")
    data={"terminal_body_axis_forces_N":forces,"medium_to_fine_percent":mesh,
          "fine_time_step_halving_percent":time,"startup_pass":all(
              x is not None and x<10 for x in mesh+time)}
    (root/"moving-loads.json").write_text(json.dumps(data,indent=2,allow_nan=False)+"\n")
    print(json.dumps(data,indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("output",type=Path)
    p.add_argument("case",choices=(*SETTINGS,"report"))
    p.add_argument("--duration",type=float,default=.012)
    args=p.parse_args()
    if args.case=="report":
        report(args.output)
    else:
        solve(args.output,args.case,args.duration)
