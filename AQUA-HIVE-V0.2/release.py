"""Build a report and portable release from completed case evidence."""
from __future__ import annotations

import argparse
import json
import math
import re
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile
import csv
import os

from inspect_cfd import VECTOR, summarize

ROOT=Path(__file__).resolve().parent
ART=ROOT/"artifacts"

FIXED=(
    ("Coarse",ART/"cfd-pilot"),
    ("Medium",ART/"study-results-r2"/"medium"),
    ("Fine",ART/"study-results-r2"/"fine"),
    ("Coarse, half maximum time step",ART/"study-results"/"half-step"),
    ("No hull",ART/"study-results"/"water-only"),
)
HARDWARE=(
    ("Unobstructed basin",ART/"study-results-r2"/"three-clear"),
    ("Recirculation pump",ART/"study-results-r2"/"three-pump"),
    ("Guide baffles",ART/"study-results-r2"/"three-baffles"),
    ("Unobstructed startup",ART/"hardware-smoke"/"clear"),
    ("Pump startup",ART/"hardware-smoke"/"pump"),
    ("Baffle startup",ART/"hardware-smoke"/"baffles"),
)
MOVING=(
    ("One-vessel controller pilot", ART/"coupled-one-final"),
    ("Three-vessel controller pilot", ART/"coupled-three-r2"),
    ("Passive overset diagnostic", ART/"overset-one-r4"),
)


def status(case):
    if not (case/"exit-status").is_file():
        return "No finalized output"
    row=summarize(case)
    passed=row["exit_code"]==0 and row["solver_ended"]
    actual=row["actual_solver_end_s"]
    duration=row["definition"]["duration_s"]
    if passed and actual is not None and abs(actual-duration)<=max(1e-7,duration*1e-6):
        return "Completed modeled interval"
    if actual is not None:
        return f"Stopped at {actual:.6g} s of {duration:g} s"
    return f"Startup stopped, exit {row['exit_code']}"


def maximum_speed(case):
    logs=case/"background"/"log.overInterDyMFoam"
    if not logs.is_file():
        return None
    states=re.findall(r"Linear velocity:\s*"+VECTOR,logs.read_text(encoding="utf-8"))
    return max((math.hypot(*map(float,vector)) for vector in states),default=None)


def fixed_report():
    result=[]
    for label,root in FIXED:
        if not (root/"exit-status").exists():
            continue
        data=summarize(root)
        if data["exit_code"]!=0 or not data["pressure_plus_viscous_force_n"] and label!="No hull":
            continue
        force=data["pressure_plus_viscous_force_n"]
        force_x=f"{force[0]:.3f}" if force else "—"
        force_z=f"{force[2]:.1f}" if force else "—"
        volume=data["water_balance"].get("water_volume_balance_percent")
        vol=f"{volume:.3f}%" if volume is not None else "—"
        result.append(f"| {label} | {data['mesh_cells']:,} | {force_x} | {force_z} | {vol} |")
    return result


def report():
    hydro=json.loads((ART/"vessel"/"hydrostatics.json").read_text())
    lines=[
        "# AQUA-HIVE V0.2 pilot results","","## Mechanical reference","",
        f"The reconstructed RobotX catamaran is 3.91 m long and 2.44 m in beam. "
        f"Its modeled load is **{hydro['mass_kg']:g} kg**, displacing **{hydro['displaced_m3']:.5f} m³** "
        f"at **{1000*hydro['draft_at_midships_m']:.0f} mm** midships draft. The published nominal full-load draft "
        "is approximately 165 mm. Its native CAD, STEP, hull mesh, and mass-property file are included. "
        "The shape between published dimensions, machinery placements, and rigid suspension are assumptions.","",
        "## Air–water CFD and verification","",
        "The fixed-hull pilots used a 12 × 8 × 2.5 m tank, a 0.25 m/s following current, and a 4 s modeled interval. "
        "Each final force is the total traction output at 4 s. The sign convention follows the basin x and z axes.","",
        "| Case | Cells | Axial force (N) | Vertical force (N) | Water-volume error |",
        "| --- | ---: | ---: | ---: | ---: |",
    ]
    lines+=fixed_report()
    lines+=["",
        "The medium-to-fine vertical force changed by **6.7%**. The axial force changed by **24%**, "
        "above the 10% verification target. Some mesh-transition cells were also flagged in the strict geometry check. "
        "The water-balance checks apply to these short fixed cases. No benchmark comparison of Delft resistance, "
        "jet spreading, or debris drift has qualified these fields for fleet calibration. "
        "The finest axial force should therefore be treated as a pilot measurement.","",
        "## Coupling and fixed hardware","",
        "| CFD pilot | Status | Controller epochs | Peak reported hull speed |",
        "| --- | --- | ---: | ---: |"]
    for label,path in MOVING:
        journal=path/"background"/"bridge"/"ticks.jsonl"
        count=sum(1 for _ in journal.open(encoding="utf-8")) if journal.is_file() else None
        speed=maximum_speed(path)
        count_label=count if count is not None else "—"
        speed_label=f"{speed:.4g} m/s" if speed is not None else "—"
        lines.append(f"| {label} | {status(path)} | {count_label} | {speed_label} |")
    lines+=["",
        "The final one-vessel pilot ran for 0.105 simulated seconds and took about 2 minutes 35 seconds of "
        "local solver time. It returned two steering-jet commands and all requested particle velocity samples. "
        "This case verifies the software exchange at startup.", "",
        "Controller epochs exchange CFD water samples and vessel states with the observation filter and planner. "
        "The short one-vessel case has no operating collector. The three-hull startup produced unrealistic motion "
        "and a collapsing solver time step. These pilots do not establish 180-second closed-loop recovery. "
        "The ROS 2 observation-to-command round trip, Gazebo schema and five-step scene load, and ParaView reader "
        "were verified independently.","",
        "| Prescribed-hull hardware case | Status |",
        "| --- | --- |"]
    for label,path in HARDWARE:
        lines.append(f"| {label} | {status(path)} |")
    lines+=["",
        "The 0.05 s startup arms share the current, collector, and stationary hull placements. "
        "The bank pump met its configured 15 L/s intake and 7.5 L/s per return. "
        "See the matched velocity and pressure sampling and the measured port-flow CSVs in artifacts/evidence. "
        "These short intervals do not establish steady recirculation or recovery benefit.","",
        "## Uncalibrated 180-second controller comparison","",
        "These paired cross-current runs use the Python hydrodynamic surrogate. They are useful as controller "
        "and collection-accounting integration checks. They start from the same scattered S01 layout at a "
        "0.25 m/s cross-current reached over 15 s.","",
        "| Configuration | Captured | Escaped | Stranded | Floating | Modeled energy (Wh) | Contact impulse (N·s) |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for root in sorted((ART/"integration-study").iterdir()):
        if not (root/"summary.json").is_file():
            continue
        trial=json.loads((root/"summary.json").read_text(encoding="utf-8"))
        counts=" | ".join(str(trial["counts"][name]) for name in ("captured","escaped","stranded","floating"))
        lines.append(f"| {root.name.replace('-', ' ')} | {counts} | {trial['energy_wh']:.2f} | "
                     f"{trial['contact_ns']['contact']:.4f} |")
    lines+=["",
        "A separate prescribed-hull contact check produced a contact impulse only on the grazing routes. "
        "The no-hull and clear-route trajectories provide the two controls. The recorded impulse is a "
        "geometric contact-model result.","",
        "There were zero captures in these integration runs, so energy per capture is undefined. "
        "The flows and cross-current authority of the nozzle and bank hardware remain unverified.","",
        "## Acceptance gates still open","",
        "- Stable 180-second fluid–robot–debris recovery for one USV and each matched three-USV arm.",
        "- Published component benchmarking, a resolved nozzle and representative fragment comparison, and a validated moving-overset water balance.",
        "- CFD-based fitting and held-out three-USV validation before publishing any calibrated 1–12 USV comparison.",
        "- Live camera observations and pump feedback connected to the coupled CFD execution.",""]
    output=ROOT/"RESULTS.md"
    output.write_text("\n".join(lines),encoding="utf-8",newline="\n")
    print(output)


def evidence():
    folder=ART/"evidence"
    available=[(label,summarize(path)) for label,path in FIXED+HARDWARE+MOVING if (path/"exit-status").is_file()]
    (folder/"cfd-evidence.json").write_text(json.dumps([{"label":label,**row} for label,row in available],indent=2)+"\n",
                                        encoding="utf-8",newline="\n")
    with (folder/"device-flow.csv").open("w",encoding="utf-8",newline="") as stream:
        writer=csv.writer(stream)
        writer.writerow(("case","patch","time_s","target_signed_m3_s","mixture_signed_m3_s","water_signed_m3_s"))
        for label,row in available:
            for name,values in row["device_flows"].items():
                writer.writerow((label,name,values["time_s"],values["target_m3_s"],
                                 values["signed_mixture_m3_s"],values["signed_water_m3_s"]))
    baseline=dict(available)
    gauges=ART/"cfd-pilot"/"postProcessing"/"gauges"/"0"/"U"
    if gauges.is_file() and "Coarse" in baseline and "No hull" in baseline:
        locations=re.findall(r"^# Probe \d+ "+VECTOR,gauges.read_text(encoding="utf-8"),re.M)
        with (folder/"fixed-hull-gauge-comparison.csv").open("w",encoding="utf-8",newline="") as stream:
            writer=csv.writer(stream)
            writer.writerow(("x_m","y_m","z_m","with_hull_u_m_s","no_hull_u_m_s","difference_u_m_s"))
            for pos,body,control in zip(locations,baseline["Coarse"]["gauge_velocity_m_s"],
                                        baseline["No hull"]["gauge_velocity_m_s"]):
                if body is not None and control is not None:
                    writer.writerow((*pos,body[0],control[0],body[0]-control[0]))


def published_files(folder):
    excluded={"dynamicCode","__pycache__","lnInclude"}
    for parent,dirs,names in os.walk(folder):
        dirs[:]=[name for name in dirs if name not in excluded]
        for name in names:
            path=Path(parent)/name
            if path.suffix not in (".pyc",".so") and path.is_file():
                yield path


def archive(path):
    folders=[ART/"vessel",ART/"cfd-pilot",ART/"gazebo",ART/"evidence",ART/"integration-study"]
    folders.extend(candidate for _,candidate in FIXED+HARDWARE+MOVING if (candidate/"exit-status").is_file())
    folders.extend(ART/name for name in ("cfd-pilot-input","coupled-input-final","coupled-three-input-r2",
                                        "study-input-r2","hardware-smoke-input"))
    files=set(file for file in ROOT.iterdir() if file.is_file())
    files.update(published_files(ROOT/"foam"))
    for folder in folders:
        files.update(published_files(folder))
    legacy=ROOT.parent/"AQUA-HIVE-V0.1"
    files.update([legacy/"model.py", legacy/"features.py", legacy/"config"/"defaults.json"])
    files.update((legacy/"scenarios").glob("*.json"))
    excluded={"dynamicCode","__pycache__","lnInclude"}
    with ZipFile(path,"w",compression=ZIP_DEFLATED,compresslevel=6) as bundle:
        for file in sorted(files):
            if (file.suffix in (".pyc",".so") or any(component in excluded for component in file.parts)):
                continue
            bundle.write(file, file.relative_to(ROOT.parent).as_posix())
    with ZipFile(path) as bundle:
        assert bundle.testzip() is None
        print(f"{path} ({len(bundle.namelist())} entries, {path.stat().st_size:,} bytes)")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--zip",type=Path)
    options=p.parse_args()
    report()
    evidence()
    if options.zip:
        archive(options.zip)
