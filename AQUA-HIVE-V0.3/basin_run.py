"""Run measured-step, depth-averaged basin experiments with the V0.2 controller."""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import random
import sys
import time
import numpy as np

HOME = Path(__file__).resolve().parent
V02 = HOME.parent / "AQUA-HIVE-V0.2"
sys.path.insert(0,str(V02))
from basin import Basin, Boat, Debris, FRAME, SHAPES, advance_boat, angle, move_debris, rotate, sub
from control import Controller, LEGACY
from geometry import properties
from hydraulics import DENSITY, Water


class DepthBasin(Basin):
    def __init__(self, water):
        super().__init__(water.speed, "cross", water.ramp, water.hardware, water.pump_flow, False)
        self.water = water
        self.collector_q = water.collector_flow
        self.vessel_position = (0., 0.)

    def background(self, t):
        return self.water.velocity(*self.vessel_position)

    def components(self, point, t, boats):
        return {"ambient":self.water.velocity(*point[:2]),
                **{label:(0.,0.) for label in ("hull_wake","prop_wash","steering_jet","fixed_pump","collector")}}


def apply_actuator_reaction(water, vessel, position, yaw, previous, effective_mass, duration):
    # Separate local actuator sources from the net horizontal load so
    # opposing actuator and body forces do not cancel at the same point.
    total=[(u-v)*effective_mass/duration for u,v in zip(previous,vessel.v)]
    for name, frame in (("port_n","port_thruster"),("starboard_n","starboard_thruster")):
        location=rotate(FRAME[frame][:2],yaw)
        force=rotate((-vessel.command[name],0.),yaw)
        water.add_force((position[0]+location[0],position[1]+location[1]),force)
        for i in range(2):
            total[i]-=force[i]
    jet_q=vessel.command["jet_flow_m3_s"]
    jet_yaw=vessel.command["jet_angle_rad"]
    jet_impulse=DENSITY*jet_q**2/(math.pi*.05**2/4)
    nozzle=rotate(FRAME["jet_nozzle"][:2],yaw)
    force=rotate((jet_impulse,0.),yaw+jet_yaw)
    water.add_force((position[0]+nozzle[0],position[1]+nozzle[1]),force)
    for i in range(2):
        total[i]-=force[i]
    water.add_force(position,total)


def load_debris(scenario_id,seed):
    scenario=json.loads((LEGACY/"scenarios"/f"{scenario_id}.json").read_text(encoding="utf-8"))
    randomizer=random.Random(seed)
    spread=scenario["replica_jitter_m"] if seed!=scenario["seed"] else 0.
    particles=[]
    for i,item in enumerate(scenario["initial_debris"]):
        kind={"LDPE":"film","PET":"bottle"}.get(item["material"],"fragment")
        x,y=[coord+randomizer.uniform(-spread,spread) for coord in item["xy_m"]]
        z=(.5-SHAPES[kind][3])*SHAPES[kind][2]
        particles.append(Debris(i,kind,(x,y),(x,y,z)))
    return particles


def observe(particles, boats, randomizer, t):
    rows=[]
    for item in particles:
        miss=randomizer.random()
        errors=[randomizer.gauss(0,.18) for _ in range(2)]
        if item.status in ("captured","escaped") or miss<.12:
            continue
        for boat in boats:
            dx,dy=sub(item.p[:2],boat.xy)
            if math.hypot(dx,dy)<18 and abs(angle(math.atan2(dy,dx)-boat.yaw))<1.1:
                rows.append({"id":item.id,"time_s":t,"sigma_m":.18,
                             "position_m":[item.p[0]+errors[0],item.p[1]+errors[1],0.]})
                break
    return rows


def csv_write(file,header,rows):
    with file.open("w",newline="",encoding="utf-8") as stream:
        writer=csv.writer(stream)
        writer.writerow(header)
        writer.writerows(rows)


def run_case(output, *, duration=180., spacing=.6, fleet=3, hardware="clear", seed=41001,
             scenario="S01", jets=True, collector=True, speed=.25, ramp=15., pump=.015):
    if not(0<spacing<=2 and 0<duration and 0<=fleet<=12 and 0<=speed<=.4 and 0<=pump<=.020 and ramp>=0):
        raise ValueError("Input lies outside the depth-averaged basin's modeled range.")
    output.mkdir(parents=True,exist_ok=True)
    started=time.monotonic()
    water=Water(spacing,speed,ramp,hardware,pump,collector)
    basin=DepthBasin(water)
    hydro=properties()
    config=json.loads((LEGACY/"config"/"defaults.json").read_text(encoding="utf-8"))
    boats=[Boat(i,tuple(xy)) for i,xy in enumerate(config["vessels"]["start_positions_m"][:fleet])]
    particles=load_debris(scenario,seed)
    controller=Controller(seed,jets,basin.baffles)
    rand=random.Random(seed+83791)
    captures=[]
    trajectory,gauges,commands=[],[],[]
    navigation_errors=[]
    count_soft_clearance=0
    steps=math.ceil(duration*10-1e-8)
    sample_points={"upstream":(26,4),"center":(26,17),"collector":(45.4,17),
                   "south_jet":(39,10.8),"north_jet":(39,23.2),"downstream":(26,31)}
    for tick in range(steps+1):
        t=min(tick*.1,duration)
        if tick%10==0 or tick==steps:
            for item in particles:
                trajectory.append((t,"debris",item.id,*item.p,*item.v,item.status))
            for boat in boats:
                trajectory.append((t,"USV",boat.id,*boat.xy,0.,*boat.v,0.,boat.command.get("role")))
            for name,xy in sample_points.items():
                gauges.append((t,name,*xy,*water.velocity(*xy),water.stage(*xy)))
        if tick==steps:
            break
        data=controller.tick({"time_s":t,"vessels":[boat.state() for boat in boats],
                              "observations":observe(particles,boats,rand,t) if tick%10==0 else [],
                              "captures":captures,"current_estimate_m_s":[*water.velocity(26,17),0.]})
        captures=[]
        water.force.fill(0.)
        tnext=min((tick+1)*.1,duration)
        dt=tnext-t
        for index,(boat,command) in enumerate(zip(boats,data)):
            boat.command=command
            commands.append({"time_s":t,**command})
            if command["role"] in ("herd","isolate") and command["target_m"]:
                navigation_errors.append(math.hypot(*sub(boat.xy,command["target_m"])))
            for other in boats[index+1:]:
                if math.hypot(*sub(boat.xy,other.xy))<2.44:
                    count_soft_clearance+=1
            before,position,yaw=boat.v,boat.xy,boat.yaw
            basin.vessel_position=position
            advance_boat(boat,basin,hydro,t,dt)
            apply_actuator_reaction(water,boat,position,yaw,before,hydro["mass_kg"]+65,dt)
        water.advance(tnext)
        for item in particles:
            original=item.status
            for substep in range(5):
                move_debris(item,basin,boats,hydro,t+substep*dt/5,dt/5)
            if original!="captured" and item.status=="captured":
                captures.append(item.id)
    counts={state:sum(item.status==state for item in particles)
            for state in ("captured","escaped","stranded","floating")}
    result={
        "fidelity":"depth-averaged finite-volume CFD and reduced-order USV motion",
        "duration_s":water.time,"seed":seed,"scenario":scenario,"fleet":fleet,
        "hardware":hardware,"steering_jets":jets,"ambient_cross_current_m_s":speed,
        "ramp_s":ramp,"bank_flow_m3_s":water.pump_flow,"collector_flow_m3_s":water.collector_flow,
        "grid":{"nx":water.nx,"ny":water.ny,"dx_m":water.dx,"dy_m":water.dy},
        "counts":counts,"capture_times_s":sorted(item.captured_s for item in particles if item.captured_s is not None),
        "target_tracking_rmse_m":math.sqrt(sum(e*e for e in navigation_errors)/len(navigation_errors)) if navigation_errors else None,
        "near_vessel_pair_steps":count_soft_clearance,
        "energy_wh":(water.pump_energy_j+sum(boat.energy_j for boat in boats))/3600,
        "contact_impulse_ns":sum(item.impulse["contact"] for item in particles),
        "wall_seconds":time.monotonic()-started,**water.balance(),
    }
    csv_write(output/"gauges.csv",("time_s","gauge","x_m","y_m","u_m_s","v_m_s","eta_m"),gauges)
    csv_write(output/"trajectories.csv",("time_s","kind","id","x_m","y_m","z_m","vx_m_s","vy_m_s","vz_m_s","status"),trajectory)
    (output/"commands.jsonl").write_text("".join(json.dumps(x)+"\n" for x in commands),encoding="utf-8")
    np.savez_compressed(output/"end-field.npz",x_m=water.x,y_m=water.y,h_m=water.state[0],
                        u_m_s=water.state[1]/water.state[0],v_m_s=water.state[2]/water.state[0],
                        baffles_x=water.walls_x,baffles_y=water.walls_y)
    (output/"summary.json").write_text(json.dumps(result,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    return result


def matrix(output, duration, spacing, selection):
    if selection=="hardware":
        variants=(("clear",3,"clear"),("pump",3,"pump"),("baffles",3,"baffles"))
    else:
        variants=tuple((f"fleet-{n:02}",n,"clear") for n in (1,3,5,8,12))
    result=[]
    for name,fleet,device in variants:
        row=run_case(output/name,duration=duration,spacing=spacing,fleet=fleet,hardware=device)
        result.append(row)
        print(f"{name}: {row['duration_s']:g} s, {row['counts']}, water residual {row['mass_residual_m3']:.3g} m^3",flush=True)
    csv_write(output/"comparison.csv",("fleet","hardware","duration_s","captured","escaped","stranded","floating","energy_wh","mass_residual_m3"),
              ((row["fleet"],row["hardware"],row["duration_s"],*row["counts"].values(),row["energy_wh"],
                row["mass_residual_m3"]) for row in result))


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    parser.add_argument("--duration",type=float,default=180.)
    parser.add_argument("--spacing",type=float,default=.6)
    parser.add_argument("--fleet",type=int,default=3)
    parser.add_argument("--hardware",choices=("clear","pump","baffles"),default="clear")
    parser.add_argument("--matrix",choices=("hardware","fleet"))
    parser.add_argument("--seed",type=int,default=41001)
    parser.add_argument("--scenario",choices=tuple(f"S{i:02d}" for i in range(1,7)),default="S01")
    parser.add_argument("--jets-off",dest="jets",action="store_false")
    parser.add_argument("--collector-off",dest="collector",action="store_false")
    parser.add_argument("--speed",type=float,default=.25)
    parser.add_argument("--ramp",type=float,default=15.)
    parser.add_argument("--pump",type=float,default=.015)
    options=vars(parser.parse_args())
    output,target=options.pop("output"),options.pop("matrix")
    if target:
        matrix(output,options["duration"],options["spacing"],target)
    else:
        print(json.dumps(run_case(output,**options),indent=2))
