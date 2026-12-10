"""Engineering checks and explicit qualification gates for the CFD study."""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import re
import sys
import unittest

import numpy as np
from hydraulics import BAFFLES, Water

ROOT = Path(__file__).resolve().parent
V02=ROOT.parent/"AQUA-HIVE-V0.2"
sys.path.insert(0,str(V02))
from inspect_cfd import summarize, VECTOR, NUMBER


class HydraulicChecks(unittest.TestCase):
    def test_lake_at_rest_with_baffles(self):
        water=Water(.8,0,0,"baffles",0,False)
        water.advance(1.)
        np.testing.assert_array_equal(water.state[0],2.5)
        np.testing.assert_allclose(water.state[1:],0,atol=2e-14,rtol=0)
        self.assertGreater(water.walls_x.sum()+water.walls_y.sum(),5)

    def test_signed_pair_flux_and_global_budget(self):
        water=Water(.8,.25,15,"pump",.015,True)
        for group in ("bank","collector"):
            self.assertAlmostEqual(sum(rate for label,_,rate,_,_ in water.devices if label==group),0,places=13)
        water.advance(3)
        self.assertLess(abs(water.balance()["mass_residual_m3"]),5e-10)
        self.assertLess(abs(water.balance()["paired_source_residual_m3"]),1e-12)
        self.assertGreater(water.velocity(38,10)[0],0)

    def test_source_deposit_conserves_horizontal_force(self):
        water=Water(.6,0,0,"clear",0,False)
        water.add_force((16.132,5.113),(17.5,-120.5))
        np.testing.assert_allclose(water.force.sum(axis=(1,2)),[17.5,-120.5])

    def test_default_baffles_block_each_arm_without_touching_boundary(self):
        water=Water(.6,0,0,"baffles",0,False)
        self.assertTrue(len(BAFFLES)==2 and water.walls_x.any() and water.walls_y.any())
        self.assertFalse(water.walls_x[:,0].any() or water.walls_y[0,:].any())

    def test_archive_pilot_still_matches(self):
        one=V02/"artifacts"/"coupled-one-final"/"background"/"bridge"/"summary.json"
        result=json.loads(one.read_text(encoding="utf-8"))
        self.assertEqual(result["exchange_epochs"],2)
        self.assertEqual(result["missing_velocity_samples"],0)


def axial_gate(medium, fine):
    force_m=medium["pressure_plus_viscous_force_n"][0]
    force_f=fine["pressure_plus_viscous_force_n"][0]
    difference=abs(force_f-force_m)/max(abs(force_m),1e-12)
    errors=[row["water_balance"].get("water_volume_balance_percent") for row in (medium,fine)]
    return {"medium_axial_n":force_m,"fine_axial_n":force_f,
            "relative_axial_change_percent":100*difference,"axial_target_percent":10.,
            "water_balance_percent":errors,
            "pass":difference<=.10 and all(error is not None and error<.5 for error in errors)}


def moving_status(case):
    log=case/"background"/"log.overInterDyMFoam"
    data=log.read_text(encoding="utf-8") if log.exists() else ""
    times=re.findall(r"^Time = ("+NUMBER+r")",data,re.M)
    velocities=re.findall(r"Linear velocity:\s*"+VECTOR,data)
    reported=max((math.hypot(*map(float,v)) for v in velocities),default=None)
    exitfile=case/"exit-status"
    code=int(exitfile.read_text().strip()) if exitfile.exists() else None
    result=case/"background"/"bridge"/"summary.json"
    controller=json.loads(result.read_text()) if result.exists() else {}
    resources=case/"background"/"solver-resources.txt"
    usage=resources.read_text(encoding="utf-8") if resources.exists() else ""
    solver_exit=re.search(r"Exit status:\s*(\d+)",usage)
    extrema=sorted((case/"background"/"postProcessing"/"fieldExtrema").glob("*/fieldMinMax.dat"))
    samples=[]
    for file in extrema:
        for line in file.read_text(encoding="utf-8").splitlines():
            if line.startswith("#") or "mag(U)" not in line:
                continue
            row=line.split("\t")
            if len(row)>=6:
                samples.append((float(row[0]),float(row[-2])))
    ended=bool(re.search(r"^End$",data,re.M))
    match=re.search(r"^(Vessel .*exceeded the diagnostic motion envelope:.*|Controller did not acknowledge.*)$",data,re.M)
    actual=float(times[-1]) if times else None
    return {"name":case.parent.name,"exit_code":code,"actual_solver_end_s":actual,
            "peak_reported_speed_m_s":reported,"exchange_epochs":controller.get("exchange_epochs",0),
            "missing_velocity_samples":controller.get("missing_velocity_samples"),
            "solver_process_exit_code":int(solver_exit[1]) if solver_exit else None,
            "last_field_sample_s":samples[-1][0] if samples else None,
            "peak_field_speed_m_s":max((sample[1] for sample in samples),default=None),
            "diagnostic":match.group(1) if match else None,"solver_ended":ended,
            "pass":ended and code==0 and actual is not None and actual>=.119999 and
                    controller.get("exchange_epochs",0)>=2 and controller.get("missing_velocity_samples")==0
                    and reported is not None and reported<6}


def cfd_gates(root, fixed_results=None):
    def refinement(study, first="medium", second="fine"):
        pair=[root/study/variant/"result" for variant in (first,second)]
        codes=[case/"exit-status" for case in pair]
        if not all(code.is_file() and code.read_text().strip()=="0" for code in codes):
            return None
        rows=[summarize(case) for case in pair]
        if not all(row["solver_ended"] and row["actual_solver_end_s"] is not None
                   and abs(row["actual_solver_end_s"]-row["definition"]["duration_s"])<1e-7 for row in rows):
            return None
        return axial_gate(*rows)

    fixed=fixed_results or V02/"artifacts"/"study-results-r2"
    axes=axial_gate(summarize(fixed/"medium"),summarize(fixed/"fine"))
    candidates=sorted(p for p in root.glob("diagnostic-*/result") if (p/"exit-status").is_file())
    trials=[moving_status(case) for case in candidates]
    geometric_axes=refinement("geometric-fixed")
    refined_axes=refinement("fixed-hull-refined")
    extended_axes=refinement("fixed-extended")
    extended_time=refinement("fixed-extended","fine","fine-half-step")
    final_axes=refinement("fixed-extended","medium-half-step","fine-half-step")
    final_time=refinement("fixed-extended","fine-half-step","fine-quarter-step")
    moving_record=root/"moving-loads"/"moving-loads.json"
    moving_loads=json.loads(moving_record.read_text(encoding="utf-8")) if moving_record.is_file() else None
    return {"scope":"Original three-dimensional air/water hull CFD",
            "axial_refinement":axes,"geometric_axial_refinement":geometric_axes,"boundary_axial_refinement":refined_axes,
            "extended_axial_refinement":extended_axes,"extended_time_refinement":extended_time,
            "final_axial_refinement":final_axes,"final_time_refinement":final_time,
            "moving_hull_force_refinement":moving_loads,
            "moving_startups":trials,
            "stable_candidate":next((row["name"] for row in trials if row["pass"]),None),
            "qualified_for_180_s":bool(final_axes and final_axes["pass"] and final_time and final_time["pass"]
                                       and moving_loads and moving_loads["startup_pass"])
                                  and any(row["pass"] for row in trials)}


def qualified_runs(paths):
    cases=[json.loads((case/"case.json").read_text(encoding="utf-8")) for case in paths]
    return all(row["hulls"]==3 and row["duration_s"]>=180 for row in cases) and all(
        (status:=moving_status(case))["exit_code"]==0 and status["solver_ended"] and
        status["actual_solver_end_s"] is not None and abs(status["actual_solver_end_s"]-180)<1e-5
        for case in paths)



def load_last_gauges(run):
    with (run/"gauges.csv").open(newline="",encoding="utf-8") as source:
        latest={}
        for row in csv.DictReader(source):
            latest[row["gauge"]]=(float(row["u_m_s"]),float(row["v_m_s"]))
    return latest


def hydraulic_refinement(roots):
    values=[]
    for root in roots:
        data=json.loads((root/"summary.json").read_text())
        values.append((data,load_last_gauges(root)))
    comparisons=[]
    for (a,older),(b,newer) in zip(values,values[1:]):
        speed=np.asarray([newer[key] for key in older])
        differences=np.asarray([older[key] for key in older])-speed
        relative=100*float(np.linalg.norm(differences)/np.linalg.norm(speed))
        comparisons.append({"from_dx_m":a["grid"]["dx_m"],"to_dx_m":b["grid"]["dx_m"],
                            "gauges":list(older),"velocity_relative_l2_percent":relative})
    return {"scope":"Depth-averaged pump hydraulics, no vessels, final six fixed gauges",
            "horizon_s":values[-1][0]["duration_s"],"comparisons":comparisons,
            "water_residual_m3":[a["mass_residual_m3"] for a,_ in values]}


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--runs",type=Path)
    p.add_argument("--hydraulic-grids",nargs=3,type=Path)
    p.add_argument("--out",type=Path)
    args=p.parse_args()
    if not (args.runs or args.hydraulic_grids):
        unittest.main(argv=[sys.argv[0]],verbosity=2)
    else:
        data=cfd_gates(args.runs) if args.runs else hydraulic_refinement(args.hydraulic_grids)
        result=json.dumps(data,indent=2,allow_nan=False)+"\n"
        if args.out:
            args.out.parent.mkdir(parents=True,exist_ok=True)
            args.out.write_text(result,encoding="utf-8")
        print(result)
