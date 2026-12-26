"""Generate inputs, reproduce case evidence, and qualify long 3D CFD runs."""
from __future__ import annotations

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

from checks import cfd_gates, hydraulic_refinement, qualified_runs, summarize
from stabilize import geometric_water, make, make_fixed_refinement
import cfd

HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
V01=ROOT/"AQUA-HIVE-V0.1"
V02=ROOT/"AQUA-HIVE-V0.2"
PYTHON=[sys.executable,"-B"]


class Pipeline:
    def __init__(self, out):
        self.out=out
        self.logs=out/"logs"
        self.logs.mkdir(parents=True,exist_ok=True)

    def step(self, label, command, *, required=True):
        log=self.logs/f"{label}.log"
        print(f"\n[{label}] Starting. Log {log}",flush=True)
        argv=[str(item) for item in command]
        with log.open("w",encoding="utf-8",newline="\n") as stream:
            stream.write(f"Arguments {json.dumps(argv)}\n")
            stream.flush()
            with subprocess.Popen(argv,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                                  text=True,encoding="utf-8",errors="replace",bufsize=1) as process:
                for line in process.stdout:
                    stream.write(line)
                    stream.flush()
                    print(line,end="",flush=True)
                code=process.wait()
            stream.write(f"\nExit status {code}\n")
        if required and code:
            raise RuntimeError(f"{label} failed with exit {code}. See {log}.")
        return code

    def report(self, name, body):
        destination=self.out/name
        destination.write_text(json.dumps(body,indent=2,allow_nan=False)+"\n",encoding="utf-8")
        return destination

    def software_checks(self):
        baseline=V01/"results"
        if not all((baseline/name).is_file() for name in ("playback.html","trajectories.zip")):
            self.step("v01-bootstrap-results",PYTHON+[V01/"run.py","batch","--out",baseline])
        for root in (V01,V02,HERE):
            file=root/("checks.py" if root==HERE else "verify.py")
            self.step(root.name+"-checks",PYTHON+[file])

    def solve_fixed(self, label, options, *, geometric=False):
        run=self.out/"fixed"/label
        source=self.out/"inputs"/f"fixed-{label}"
        cfd.generate(source,**options)
        if geometric:
            geometric_water(source)
        self.step("fixed-"+label,["bash",V02/"run_cfd.sh",source,run],required=False)
        return run

    def solve_overset(self, base, variant, duration, *, coupled=True, hardware="clear", collector=False, jets=True,
                      interpolation="inverseDistance", fixed_hulls=False):
        case=self.out/base
        source,result=case/"input",case/"result"
        make(source,variant,duration,hardware=hardware,collector=collector,coupled=coupled,jets=jets,
             interpolation=interpolation,fixed_hulls=fixed_hulls)
        default_limit = "1200" if interpolation=="cellVolumeWeight" else "480"
        limit = int(os.environ.get("AQUAHIVE_DIAGNOSTIC_LIMIT_S",default_limit))
        if limit < 0:
            raise ValueError("AQUAHIVE_DIAGNOSTIC_LIMIT_S must be non-negative.")
        solver_limit=limit if duration<180 else 0
        self.step(base,["env",f"AQUAHIVE_CASE_LIMIT_S={solver_limit}","bash",V02/"run_overset.sh",source,result],
                  required=False)
        return result

    def depth_work(self):
        for selection in ("hardware","fleet"):
            self.step("depth-"+selection,PYTHON+[HERE/"basin_run.py",self.out/f"depth-{selection}",
                                                "--matrix",selection])
        roots=[]
        for label,spacing in (("coarse",.6),("medium",.4),("fine",.3)):
            path=self.out/"depth-refinement"/label
            self.step("depth-"+label,PYTHON+[HERE/"basin_run.py",path,
                      "--duration",180,"--spacing",spacing,"--fleet",0,"--hardware","pump"])
            self.step("depth-clear-"+label,PYTHON+[HERE/"basin_run.py",self.out/"depth-clear"/label,
                      "--duration",180,"--spacing",spacing,"--fleet",0,"--hardware","clear"])
            roots.append(path)
        self.report("depth-refinement.json",hydraulic_refinement(roots))
        for number in range(1,7):
            self.step(f"depth-fleet-12-S{number:02}",PYTHON+[HERE/"basin_run.py",
                      self.out/"fleet-12-layouts"/f"S{number:02}", "--fleet",12,
                      "--scenario",f"S{number:02}","--seed",40901+100*number])


    def reproduce(self):
        self.step("v01-batch",PYTHON+[V01/"run.py","batch","--out",self.out/"v01"])
        self.step("gazebo-scene",PYTHON+[V02/"gazebo_world.py",self.out/"gazebo","--fleet",3])
        self.step("ros-2-loopback",["bash",V02/"verify_ros.sh"],required=False)
        self.step("build-openfoam-actuator",["bash",V02/"build_foam.sh"])
        for label,options in (
            ("coarse",{}),("medium",{"mesh":"medium"}),("fine",{"mesh":"fine"}),
            ("half-step",{"dt":.005}),("water-only",{"hulls":0}),
        ):
            self.solve_fixed(label,options)
        for hardware in ("clear","pump","baffles"):
            self.solve_fixed("startup-"+hardware,dict(full=True,heading="cross",hulls=3,
                                                      collector=True,hardware=hardware,duration=.05))
        one=self.out/"one-vessel-pilot"
        self.step("one-input",PYTHON+[V02/"overset.py",one/"input","--coupled","--duration",.105])
        self.step("one-vessel-pilot",["bash",V02/"run_overset.sh",one/"input",one/"result"],required=False)
        self.step("integration-v02",PYTHON+[V02/"study.py",self.out/"v02-integration","--integration"])
        if shutil.which("xvfb-run"):
            self.step("paraview-replay",["xvfb-run","-a"]+PYTHON+[V02/"foam_preview.py",
                      self.out/"fixed"/"coarse"/"basin.foam",self.out/"viewer"],required=False)
        for study,refined in (("geometric-fixed",False),("fixed-hull-refined",True)):
            for name in ("medium","fine"):
                case=self.out/study/name
                make_fixed_refinement(case/"input",name,boundary_refined=refined)
                self.step(study+"-"+name,["bash",V02/"run_cfd.sh",case/"input",case/"result"],required=False)
        for name,mesh,dt in (("medium","medium",.02),("fine","fine",.02),("fine-half-step","fine",.01),
                             ("medium-half-step","medium",.01),("fine-quarter-step","fine",.005)):
            case=self.out/"fixed-extended"/name
            cfd.generate(case/"input",mesh=mesh,duration=8.,dt=dt)
            geometric_water(case/"input")
            self.step("fixed-extended-"+name,["bash",V02/"run_cfd.sh",case/"input",case/"result"],required=False)
        for name in ("coarse","medium","fine","fine-half"):
            self.step("moving-loads-"+name,PYTHON+[HERE/"moving_loads.py",self.out/"moving-loads",name],required=False)
        if all((self.out/"moving-loads"/name/"result"/"exit-status").is_file()
               for name in ("coarse","medium","fine","fine-half")):
            self.step("moving-loads-report",PYTHON+[HERE/"moving_loads.py",self.out/"moving-loads","report"],
                      required=False)
        candidates=(
            ("small-step","small-step",True,"inverseDistance",False),
            ("relaxed","relaxed",True,"inverseDistance",False),
            ("passive","small-step",False,"inverseDistance",False),
            ("fixed-overset","small-step",False,"inverseDistance",True),
            ("cutcell","geometric",True,"inverseDistance",False),
            ("volume-cut-fixed","geometric",False,"cellVolumeWeight",True),
            ("volume-cut-moving","geometric",True,"cellVolumeWeight",False),
            ("tracking-configured","extended-geometric",True,"trackingInverseDistance",False),
            ("volume-extended","extended-geometric",True,"cellVolumeWeight",False),
        )
        for label,variant,coupled,interpolation,frozen in candidates:
            duration=.12 if label=="volume-extended" else .018 if variant in ("relaxed","extended-geometric") else .012
            self.solve_overset("diagnostic-"+label,variant,duration,coupled=coupled,
                               interpolation=interpolation,fixed_hulls=frozen)
        for hardware in ("pump","baffles"):
            self.solve_overset("diagnostic-hardware-"+hardware,"extended-geometric",.025,
                               hardware=hardware,collector=True,interpolation="cellVolumeWeight")
        field=self.out/"diagnostic-volume-extended"/"result"/"background"
        if (field/"0.12"/"U").is_file() and shutil.which("xvfb-run"):
            self.step("paraview-three-usv",["xvfb-run","-a"]+PYTHON+[V02/"foam_preview.py",
                      field/"basin.foam",self.out/"viewer","--name","three-usv-velocity","--velocity-max",.25],required=False)


    def run_long_cases(self):
        fixed=self.out/"fixed"
        if not all((fixed/name/"exit-status").exists() and
                   (fixed/name/"exit-status").read_text().strip()=="0" for name in ("medium","fine")):
            print("The new fixed cases did not complete. Qualification uses the released diagnostics.",flush=True)
            fixed=None
        evidence=cfd_gates(self.out,fixed)
        gate=self.report("3d-qualification.json",evidence)
        print(f"\n3D qualification {gate}",flush=True)
        if not evidence["qualified_for_180_s"]:
            print("The 180 s three-dimensional comparison is blocked by its numerical qualification.",flush=True)
            return 3
        manifest=(self.out/evidence["stable_candidate"]/"result"/"case.json")
        selected=json.loads(manifest.read_text(encoding="utf-8"))
        candidate=selected["setup_variant"]
        results=[self.solve_overset("180s-"+label,candidate,180.,hardware=hardware,
                                    collector=True,jets=jets,interpolation=selected.get("interpolation","inverseDistance"))
                 for label,hardware,jets in (("clear-jets-off","clear",False),("clear","clear",True),
                                             ("pump","pump",True),("baffles","baffles",True))]
        if not qualified_runs(results):
            print("At least one long case ended early. The saved logs remain available.",flush=True)
            return 3
        print("The 180 s CFD cases ran. A held-out calibration and validation dataset is still required.",flush=True)
        return 4


def check_environment(mode):
    for base, relative in ((V01,"verify.py"),(V02,"verify.py"),(V02,"vessel.json")):
        if not (base/relative).is_file():
            raise RuntimeError("Extract both original release archives beside the continuation, preserving folder names.")
    if mode in ("all","reproduce","pilot") and (os.name!="posix" or os.getuid()==0):
        raise RuntimeError("Use the dedicated non-root Ubuntu WSL account so OpenFOAM can compile its local code.")
    if mode in ("all","reproduce","pilot") and not Path("/usr/lib/openfoam/openfoam2606/etc/bashrc").exists():
        raise RuntimeError("OpenFOAM v2606 is missing. Install it as described in LAUNCH-GUIDE.md.")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode",choices=("all","verify","reproduce","depth","pilot"),nargs="?",default="all")
    parser.add_argument("--output",type=Path)
    args=parser.parse_args()
    work=args.output or HERE/"runs"/datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    try:
        check_environment(args.mode)
        work.mkdir(parents=True,exist_ok=False)
        run=Pipeline(work.resolve())
        print(f"Output directory {run.out}",flush=True)
        if args.mode=="verify":
            run.software_checks()
            raw=V02/"artifacts"/"study-results-r2"
            if all((raw/name/"exit-status").is_file() for name in ("medium","fine")):
                qualification=cfd_gates(HERE/"runs")
                print("Recomputed numerical status from released solver cases.",flush=True)
            else:
                archive=HERE/"runs"/"evidence"/"fresh-full-3d-qualification.json"
                qualification=json.loads(archive.read_text(encoding="utf-8"))
                print("Loaded archived numerical status; raw solver cases are not in this checkout.",flush=True)
            snapshot=run.report("released-3d-qualification.json",qualification)
            print(f"Released numerical status {snapshot}",flush=True)
            return 0
        if args.mode=="depth":
            run.depth_work()
            return 0
        if args.mode=="pilot":
            run.software_checks()
            case=run.solve_fixed("launcher-pilot",{})
            row=summarize(case)
            run.report("launcher-cfd-pilot.json",row)
            if (row["exit_code"]!=0 or not row["solver_ended"] or
                    row["actual_solver_end_s"] is None or abs(row["actual_solver_end_s"]-4)>1e-7):
                raise RuntimeError("The launcher CFD pilot did not reach four seconds. Inspect its solver log.")
            print("The fresh fixed-hull OpenFOAM pilot completed four simulated seconds.",flush=True)
            return 0
        run.software_checks()
        run.depth_work()
        run.reproduce()
        return run.run_long_cases()
    except (OSError,RuntimeError,ValueError) as exc:
        print(str(exc),file=sys.stderr,flush=True)
        return 2


if __name__=="__main__":
    raise SystemExit(main())
