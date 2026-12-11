"""Record observed run status and keep qualified claims separate from diagnostics."""
from __future__ import annotations

import json
import math
from pathlib import Path

from checks import cfd_gates, load_last_gauges, summarize

HERE=Path(__file__).resolve().parent
RUNS=HERE/"runs"


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def comparable_effects():
    comparisons=[]
    for name in ("coarse","medium","fine"):
        pump=load_last_gauges(RUNS/"hydraulic-grid"/name)
        clear=load_last_gauges(RUNS/"grid-clear"/name)
        comparisons.append([a-b for gauge in pump for a,b in zip(pump[gauge],clear[gauge])])
    ratios=[100*math.hypot(*(x-y for x,y in zip(first,second)))/math.hypot(*second)
            for first,second in zip(comparisons,comparisons[1:])]
    return {"scope":"Depth-averaged pump effect after subtracting the matched pump-off gauge velocities",
            "relative_l2_changes_percent":ratios}


def hardware_flows():
    retry=RUNS/"diagnostic-hardware-baffles-retry"/"result"/"exit-status"
    baffle="hardware-baffles-retry" if retry.is_file() and retry.read_text().strip()=="0" else "hardware-baffles"
    for label in ("hardware-pump",baffle):
        case=RUNS/("diagnostic-"+label)/"result"
        if not (case/"exit-status").is_file():
            continue
        row=summarize(case)
        flows=row["device_flows"]
        pairs={"collector":("collectorMouth","collectorReturn")}
        if label=="hardware-pump":
            pairs["bank"]=("bankSuction","bankJet0","bankJet1")
        groups={}
        for key,patches in pairs.items():
            if not all(patch in flows for patch in patches):
                continue
            flow=[flows[patch]["signed_water_m3_s"] for patch in patches]
            if flow[0]>0:
                groups[key]={"suction_l_s":1000*flow[0],"returns_l_s":-1000*sum(flow[1:]),
                             "mismatch_percent":100*abs(sum(flow))/flow[0]}
        yield {"case":label,"actual_solver_end_s":row["actual_solver_end_s"],"solver_ended":row["solver_ended"],
               "runner_code":row["exit_code"],"paired_measurements":groups}


def write_reports():
    evidence=RUNS/"evidence"
    evidence.mkdir(parents=True,exist_ok=True)
    gates=cfd_gates(RUNS)
    (evidence/"3d-qualification.json").write_text(json.dumps(gates,indent=2,allow_nan=False)+"\n",
                                              encoding="utf-8")
    increment=comparable_effects()
    (evidence/"depth-pump-increment.json").write_text(json.dumps(increment,indent=2)+"\n",encoding="utf-8")
    device_checks=list(hardware_flows())
    (evidence/"3d-hardware-startup-flows.json").write_text(json.dumps(device_checks,indent=2)+"\n",encoding="utf-8")
    lines=["# AQUA-HIVE continuation results","","## Original 3D OpenFOAM",
           "",
           "The three-vessel air–water VOF basin remained the qualification target. The original inverse-distance "
           "startup stalled even when all hulls were fixed. Both inverse-distance methods produced their first "
           "large velocity excursions at the lateral overset fringe near the air–water interface. Geometric initial "
           "water fractions alone left that failure in place. The volume-weighted fixed overset case completed "
           "0.012 s, removing the immediate collapse in that control case.","",
           "| Initialization and refinement check | First axial force (N) | Second axial force (N) | Relative change | Meets the 10% gate |",
           "| --- | ---: | ---: | ---: | --- |"]
    for key, label in (("axial_refinement","Original geometric grids and center-selected volumes"),
                       ("geometric_axial_refinement","Geometric water fractions"),
                       ("boundary_axial_refinement","Geometric water fractions and tighter hull refinement"),
                       ("extended_axial_refinement","Eight-second mesh comparison, maximum step 0.020 s"),
                       ("extended_time_refinement","Eight-second fine-grid time-step comparison, 0.020 to 0.010 s"),
                       ("final_axial_refinement","Eight-second mesh comparison, maximum step 0.010 s"),
                       ("final_time_refinement","Eight-second fine-grid time-step comparison, 0.010 to 0.005 s")):
        d=gates.get(key)
        if d:
            lines.append(f"| {label} | {d['medium_axial_n']:.4f} | {d['fine_axial_n']:.4f} | "
                         f"{d['relative_axial_change_percent']:.1f}% | {'Yes' if d['pass'] else 'No'} |")
    lines+=["","| Startup diagnostic | Latest logged step (s) | Last field sample (s) | Controller exchanges | Normal solver End | Runner code |",
            "| --- | ---: | ---: | ---: | --- | ---: |"]
    display=("diagnostic-fixed-overset","diagnostic-cutcell","diagnostic-inverse-cut-moving",
             "diagnostic-tracking-configured","diagnostic-volume-cut-fixed","diagnostic-volume-cut-moving",
             "diagnostic-volume-extended","diagnostic-volume-startup-retry",
             "diagnostic-hardware-pump","diagnostic-hardware-baffles","diagnostic-hardware-baffles-retry")
    for row in gates["moving_startups"]:
        if row["name"] in display:
            secs=row["actual_solver_end_s"]
            field=row["last_field_sample_s"]
            step_time=f"{secs:.6g}" if secs is not None else "—"
            field_time=f"{field:.6g}" if field is not None else "—"
            code=row["exit_code"] if row["exit_code"] is not None else "—"
            lines.append(f"| {row['name'].removeprefix('diagnostic-')} | {step_time} | {field_time} | {row['exchange_epochs']} | "
                         f"{'Yes' if row['solver_ended'] else 'No'} | {code} |")
    lines+=["","The initial extended run wrote the 0.12 s field and the solver process returned zero. "
             "The case runner was modified while that process was active, its final command failed, and its "
             "saved solver log was overwritten. The retry used the same input and an unchanged runner. "
             "The first baffle solver also wrote its last field, and its outer time limit interrupted publication. "
             "The released runner applies its time limit to the solver so copying can finish."]
    stable=next((row for row in gates["moving_startups"] if row["pass"]),None)
    if stable:
        lines += ["", f"The clean volume-weighted startup finished with {stable['exchange_epochs']} controller "
                   f"exchanges and {stable['missing_velocity_samples']} missing velocity samples. The largest recorded "
                   f"fluid speed was {stable['peak_field_speed_m_s']:.2f} m/s across both phases. The run ended during "
                   "the 15 s inlet ramp, before the 0.25 m/s cross-current was established. It verifies startup and "
                   "controller exchange on the original moving mesh. The solver used about nine wall-clock "
                   "minutes for this startup on the local WSL machine. A straight extrapolation at that rate "
                   "is roughly 9.4 days for one 180 s case, before mesh refinement or changes in time step."]
    moving=gates.get("moving_hull_force_refinement")
    if moving:
        lines += ["","The matched three-USV moving-hull force checks used fixed time steps and measured the "
                      "terminal force along each vessel's own heading at 0.012 s.","",
                  "| Vessel | Medium-to-fine axial change | Fine time-step halving change |",
                  "| ---: | ---: | ---: |"]
        for i,(mesh,time) in enumerate(zip(moving["medium_to_fine_percent"],
                                           moving["fine_time_step_halving_percent"])):
            lines.append(f"| {i} | {mesh:.1f}% | {time:.1f}% |")
    if device_checks:
        lines += ["", "The short hardware trials check startup and boundary flux only. The table uses the last "
                       "water-flux measurement from each solver log.","",
                  "| Trial | Flow hardware | Suction (L/s) | Sum of returns (L/s) | Mismatch |",
                  "| --- | --- | ---: | ---: | ---: |"]
        for result in device_checks:
            for key,group in result["paired_measurements"].items():
                lines.append(f"| {result['case']} | {key} | {group['suction_l_s']:.3f} | "
                             f"{group['returns_l_s']:.3f} | {group['mismatch_percent']:.3g}% |")
    lines+=["","The original 3D gate requires both a completed moving startup with repeated controller exchanges "
            "and passing fixed and moving 3D spatial and time-step axial-force refinement checks. The full 180 s 3D pump and baffle runs "
            "have not been executed. An overlapping-cell water balance is also outstanding for the moving mesh. "
            "The requested fleet calibration and held-out validation have not been performed.","",
            "## Independent depth-averaged runs","",
            "The 180 s depth-averaged tests are supporting hydraulic and controller coverage. The cases exercise "
            "the hardware configurations and 1, 3, 5, 8, and 12 USVs. These results cannot establish the 3D "
            "stability or supply a held-out CFD reference. Under the modeled S01 cross-current, none of the "
            "three hardware arms captured a fragment. The clear and pump arms each lost 36 to the outlet. "
            "The baffle arm lost 32 and still had four afloat after 180 s.",""]
    depth=read_json(RUNS/"depth-refinement.json")
    u=depth["comparisons"][-1]["velocity_relative_l2_percent"]
    v=increment["relative_l2_changes_percent"][-1]
    lines += [f"On the last two depth grids, the final six-gauge velocity norm changed by {u:.2f}%. "
              f"After subtracting the matched pump-off velocities the pump increment changed by {v:.2f}%. "
              "This separates bulk flow reproducibility from the sensitivity of the small localized pump effect.","",
              "## Launcher validation","",
              "The Windows batch file ran the verification suites from a separately extracted directory with spaces "
              "in its name. The versioned bundle contains all three sets of checked source, the original CAD, the "
              "reproduction guide, and the evidence used by the numerical gates. See the launch guide for manual runs.",""]
    pilot=evidence/"fresh-launch-pilot.json"
    if pilot.is_file():
        data=read_json(pilot)
        lines.insert(-1,
            f"An independent fresh extraction also ran the launcher in pilot mode and rebuilt a completed "
            f"{data['actual_solver_end_s']:g} s fixed-hull OpenFOAM case.")
    fresh_log=evidence/"fresh-moving-solver.log"
    fresh_status=evidence/"fresh-moving-exit-status.txt"
    if fresh_log.is_file() and fresh_status.is_file() and fresh_status.read_text().strip()=="0":
        lines.insert(-1,
            "The manual commands in a fresh extraction rebuilt the actuator library and completed the "
            "0.006 s three-vessel smoke case with one controller exchange.")
    (HERE/"RESULTS.md").write_text("\n".join(lines)+"\n",encoding="utf-8")
    print(HERE/"RESULTS.md")


if __name__=="__main__":
    write_reports()
