"""Extract quantitative evidence from completed OpenFOAM runs."""
from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import re
from pathlib import Path

NUMBER = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?"
VECTOR = r"\(\s*(" + NUMBER + r")\s+(" + NUMBER + r")\s+(" + NUMBER + r")\s*\)"


def series(file):
    for line in file.read_text(encoding="utf-8").splitlines():
        if line.strip() and not line.startswith("#"):
            yield list(map(float, re.findall(NUMBER, line)))


def log_or_none(root, filename):
    exact = root / filename
    if exact.is_file():
        return exact.read_text(encoding="utf-8")
    return ""


def quantity(root, group, filename):
    candidates = sorted((root / "postProcessing" / group).glob("*/"+filename),
                        key=lambda p: float(p.parent.name))
    return list(series(candidates[-1])) if candidates else []


def volume_balance(root, manifest):
    # rhoPhi and phi together recover the water flux used by the VOF transport.
    volume = quantity(root,"waterVolume","volFieldValue.dat")
    if not volume:
        return {}
    series_by_patch = []
    patches = [manifest["inlet"], manifest["outlet"]] + (["atmosphere"] if quantity(root,"flux_atmosphere","surfaceFieldValue.dat") else []) + list(manifest["boundary_pump_flows_m3_s"])
    for patch in patches:
        if patch is None:
            continue
        flux = quantity(root,"flux_"+patch,"surfaceFieldValue.dat")
        if not flux or any(len(values) != 3 for values in flux):
            return {"volume_first_m3": volume[0][1], "volume_last_m3": volume[-1][1],
                    "balance_status": f"water flux unavailable for {patch}"}
        rho_a=manifest["air_density_kg_m3"]
        rho_w=manifest["water_density_kg_m3"]
        series_by_patch.append({t:(rho_phi-rho_a*phi)/(rho_w-rho_a) for t,phi,rho_phi in flux})
    if not series_by_patch:
        return {"volume_first_m3":volume[0][1],"volume_last_m3":volume[-1][1],
                "balance_status":"volume change only, atmospheric water flux omitted"}
    net=throughput=0.
    times=sorted(set.intersection(*(set(row) for row in series_by_patch)))
    if len(times)<2:
        return {"balance_status":"insufficient coincident flux records"}
    volume_times=[row[0] for row in volume]
    first=bisect.bisect_left(volume_times,times[0])
    last=bisect.bisect_right(volume_times,times[-1])-1
    for t0,t1 in zip(times,times[1:]):
        for values in series_by_patch:
            q=(values[t0]+values[t1])/2
            net+=q*(t1-t0)
            throughput+=max(0,-q)*(t1-t0)
    change=volume[last][1]-volume[first][1]
    return {"time_from_s":times[0],"time_to_s":times[-1],"volume_change_m3":change,
            "net_outflow_m3":net,"inflow_volume_m3":throughput,
            "water_volume_balance_percent":100*abs(change+net)/throughput if throughput>0 else None}


def measured_devices(root, definition):
    output={}
    rho_a=definition["air_density_kg_m3"]
    rho_w=definition["water_density_kg_m3"]
    for label,(target,returns_water) in definition["boundary_pump_flows_m3_s"].items():
        flux=quantity(root,"flux_"+label,"surfaceFieldValue.dat")
        if not flux or len(flux[-1])!=3:
            continue
        t,volume,mass=flux[-1]
        water=(mass-rho_a*volume)/(rho_w-rho_a)
        output[label]={"time_s":t,"target_m3_s":-target if returns_water else target,
                       "signed_mixture_m3_s":volume,"signed_water_m3_s":water}
    return output


def summarize(case):
    definition=json.loads((case/"case.json").read_text(encoding="utf-8"))
    run=case/"background" if (case/"background").is_dir() else case
    moving=run != case
    log=log_or_none(run,"log.overInterDyMFoam" if moving else "log.interFoam")
    duration=re.findall(r"^Time = ("+NUMBER+r")",log,re.M)
    status=(case/"exit-status").read_text(encoding="ascii").strip() if (case/"exit-status").exists() else None
    forces=quantity(run,"hull0Forces","force.dat") or quantity(run,"hull0Forces","forces.dat")
    pressure_and_viscous_n=(
        [round(value,8) for value in forces[-1][1:4]]
        if forces and len(forces[-1])>=7 else None)
    last_force_s=forces[-1][0] if forces else None
    resources=log_or_none(run,"solver-resources.txt")
    wall=re.search(r"wall clock\) time .*: ([0-9:.]+)",resources)
    memory=re.search(r"Maximum resident set size \(kbytes\):\s*(\d+)",resources)
    mesh=log_or_none(run,"log.checkMesh")
    cells=re.search(r"^\s*cells:\s*(\d+)",mesh,re.M)
    strict=log_or_none(run,"log.checkMesh.strict")
    concave=re.search(r"Concave cells .*number of cells:\s*(\d+)",strict)
    sample=quantity(run,"gauges","U")
    gauge_count=(len(sample[-1])-1)//3 if sample else 0
    measured=[]
    if sample:
        for i in range(gauge_count):
            velocity=sample[-1][1+i*3:4+i*3]
            measured.append(velocity if all(math.isfinite(x) and abs(x)<100 for x in velocity) else None)
    poses=re.findall(r"Centre of mass:\s*"+VECTOR,log)
    limits=re.findall(r"Courant Number mean:.*?max:\s*("+NUMBER+")",log)
    return {
        "case":case.name,"actual_solver_end_s":float(duration[-1]) if duration else None,
        "exit_code":int(status) if status is not None else None,
        "solver_ended":bool(re.search(r"^End$",log,re.M)),
        "pressure_plus_viscous_force_n":pressure_and_viscous_n,"force_time_s":last_force_s,
        "wall_clock":wall.group(1) if wall else None,"peak_memory_kib":int(memory.group(1)) if memory else None,
        "mesh_cells":int(cells.group(1)) if cells else None,
        "strict_concave_cells":int(concave.group(1)) if concave else None,
        "max_recorded_courant":max(map(float,limits)) if limits else None,
        "gauge_velocity_m_s":measured,"gauge_time_s":sample[-1][0] if sample else None,
        "device_flows":measured_devices(run,definition),
        "water_balance":volume_balance(run,definition) if not moving else
                        {"balance_status":"combined overlapping mesh volume double-counts, requires masked water balance"},
        "first_hull_reported_cg_m":list(map(float,poses[0])) if poses else None,
        "last_reported_cg_m":list(map(float,poses[-1])) if poses else None,
        "definition":definition}


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("cases",nargs="+",type=Path)
    p.add_argument("--out",type=Path)
    args=p.parse_args()
    result=[summarize(path) for path in args.cases]
    if args.out:
        args.out.mkdir(parents=True,exist_ok=True)
        (args.out/"cfd-evidence.json").write_text(json.dumps(result,indent=2)+"\n",encoding="utf-8")
        lines=[(row["case"],row["mesh_cells"],row["actual_solver_end_s"],row["wall_clock"],
                row["peak_memory_kib"],row["strict_concave_cells"],
                row["water_balance"].get("water_volume_balance_percent"),
                *((row["pressure_plus_viscous_force_n"] or [None]*3))) for row in result]
        with (args.out/"cfd-metrics.csv").open("w",encoding="utf-8",newline="") as stream:
            writer=csv.writer(stream)
            writer.writerow(("case","cells","end_s","wall_clock","peak_kib","strict_concave_cells",
                             "water_balance_pct","force_x_n","force_y_n","force_z_n"))
            writer.writerows(lines)
    else:
        print(json.dumps(result,indent=2))
