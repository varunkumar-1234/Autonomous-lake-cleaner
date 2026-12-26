"""Lockstep particle and swarm controller companion for OpenFOAM's serial solver."""
from __future__ import annotations

import argparse
import csv
import json
import math
import random
import time
from pathlib import Path

from basin import (BAFFLES, SHAPES, Basin, Boat, Debris, add, angle, move_debris, sub)
from control import Controller, LEGACY


EXCHANGE = .1


class SampledBasin(Basin):
    def __init__(self, definition):
        super().__init__(definition["target_current_m_s"], definition["heading"],
                         definition["ramp_s"], definition["hardware"], 0., False)
        self.collector_q = .026 if definition["collector"] else 0.
        self.velocity = (0.,0.,0.)
        self.size = tuple(definition["dimensions_m"][:2])

    def components(self, point, t, boats):
        return {"ambient": self.velocity[:2], "hull_wake": (0.,0.),
                "prop_wash": (0.,0.), "steering_jet": (0.,0.),
                "fixed_pump": (0.,0.), "collector": (0.,0.)}


def atomic(file, data):
    stage = file.with_name(file.name+".stage")
    stage.write_text(data,encoding="ascii",newline="\n")
    stage.replace(file)


def entries(parent, definition):
    case_root=LEGACY/"scenarios"/"S01.json"
    scenario=json.loads(case_root.read_text(encoding="utf-8"))
    if definition["dimensions_m"][0] < 20:
        initial=[(x,y) for x in (8.8,9.1,9.4,9.7) for y in (3.55,4.05,4.55)]
    else:
        initial=[tuple(item["xy_m"]) for item in scenario["initial_debris"]]
    items=[]
    kinds=tuple(SHAPES)
    for index, position in enumerate(initial):
        kind=kinds[index % len(kinds)]
        z=(.5-SHAPES[kind][3])*SHAPES[kind][2]
        items.append(Debris(index,kind,position,(*position,z)))
    hydro=definition["hydrostatics"]
    raised=-hydro["waterline_at_midships_m"]
    for i,(x,y) in enumerate(definition["placements_m"]):
        atomic(parent/f"state{i}",f"0 {x:g} {y:g} {raised:g} 0 0 0 0 0\n")
        atomic(parent/f"command{i}","0 0 0 0\n")
    return items,scenario["seed"]


def set_probes(folder, definition, items):
    x, y, _ = definition["dimensions_m"]
    probes=[(-1,.20*x,.47*y,-.22),(-2,.80*x,.50*y,-.14),
            *((p.id,p.p[0],p.p[1],min(-.06,p.p[2])) for p in items
              if p.status not in ("captured","escaped"))]
    atomic(folder/"points","".join(" ".join(f"{v:.10g}" for v in row)+"\n" for row in probes))


def read_boats(folder, fleet):
    states=[]
    for i in range(fleet):
        stamp,x,y,z,vx,vy,vz,yaw,rate=map(float,(folder/f"state{i}").read_text().split())
        states.append({"time_s":stamp,"id":i,"position_m":[x,y,z],
                       "velocity_m_s":[vx,vy,vz],"yaw_rad":yaw,"yaw_rate_rad_s":rate})
    return states


def observations(items, states, randomizer, stamp):
    result=[]
    for item in items:
        sample=randomizer.random()
        noise=(randomizer.gauss(0,.18),randomizer.gauss(0,.18))
        if item.status in ("captured","escaped") or sample<.12:
            continue
        for vessel in states:
            delta=sub(item.p[:2],vessel["position_m"][:2])
            if math.hypot(*delta)<18 and abs(angle(math.atan2(delta[1],delta[0])-vessel["yaw_rad"]))<1.1:
                result.append({"id":item.id,"position_m":[*add(item.p[:2],noise),0.],
                               "time_s":stamp,"sigma_m":.18})
                break
    return result


def run(case, manifest, timeout=900):
    definition=json.loads(manifest.read_text(encoding="utf-8"))
    folder=case/"bridge"
    folder.mkdir(exist_ok=False)
    items, seed=entries(folder,definition)
    set_probes(folder,definition,items)
    basin=SampledBasin(definition)
    hydro=definition["hydrostatics"]
    planner=Controller(seed,definition["steering_jets"],BAFFLES if definition["hardware"]=="baffles" else ())
    if basin.size[0]<20:
        planner.planner.dimensions=basin.size
        planner.planner.collector=(10.5,4)
        planner.planner.model["collector"]["handover_radius_m"]=.60
        planner.planner.model["vessels"]["start_positions_m"]=definition["placements_m"]
        planner.planner.model["controller"]["search_waypoints_m"]=[(7,4),(5,4)]
    fleet=definition["hulls"]
    randomizer=random.Random(seed+83791)
    previous_epoch=-1
    last_clock=0.0
    last_velocity={}
    misses=0
    active_jets=0
    captured_ids=set()
    journal=folder/"ticks.jsonl"
    deadline=time.monotonic()+timeout
    with journal.open("w",encoding="utf-8",newline="\n") as stream:
        while time.monotonic()<deadline:
            request=folder/"request"
            if not request.is_file():
                if (folder/"finished").is_file():
                    break
                time.sleep(.004)
                continue
            header,*body=request.read_text(encoding="ascii").splitlines()
            epoch,solver_stamp=header.split()
            epoch=int(epoch)
            solver_stamp=float(solver_stamp)
            if epoch==previous_epoch:
                if (folder/"finished").is_file():
                    break
                time.sleep(.004)
                continue
            stamp=epoch*EXCHANGE
            states=read_boats(folder,fleet)
            vehicles=[Boat(s["id"],tuple(s["position_m"][:2]),s["yaw_rad"],
                           tuple(s["velocity_m_s"][:2]),s["yaw_rate_rad_s"]) for s in states]
            new_captures=[]
            if previous_epoch>=0:
                for item in items:
                    estimate=last_velocity.get(item.id)
                    if estimate is None and item.status not in ("escaped","captured"):
                        misses+=1
                    basin.velocity=estimate or (0.,0.,0.)
                    previous=item.status
                    dt=(solver_stamp-last_clock)/5
                    for substep in range(5):
                        phase=last_clock+substep*dt
                        move_debris(item,basin,vehicles,hydro,phase,dt)
                        if item.status=="floating":
                            item.v=(item.v[0],item.v[1],item.v[2]+dt*basin.velocity[2])
                    w,h=basin.size
                    if item.status=="floating" and not(0<=item.p[0]<=w and 0<=item.p[1]<=h):
                        item.status="escaped"
                    if previous!="captured" and item.status=="captured":
                        new_captures.append(item.id)
                        captured_ids.add(item.id)
            last_velocity={}
            for row in body:
                identifier,valid,*velocity=row.split()
                if valid=="1":
                    last_velocity[int(identifier)]=tuple(map(float,velocity))
            current=last_velocity.get(-1,(0.,0.,0.))
            obs=observations(items,states,randomizer,stamp) if epoch%10==0 else []
            commands=planner.tick({"time_s":stamp,"vessels":states,"observations":obs,
                                  "captures":new_captures,"current_estimate_m_s":current})
            for command in commands:
                active_jets+=int(command["jet_flow_m3_s"]>0)
                values=[command[key] for key in ("port_n","starboard_n","jet_flow_m3_s","jet_angle_rad")]
                atomic(folder/f"command{command['id']}"," ".join(f"{value:.12g}" for value in values)+"\n")
            set_probes(folder,definition,items)
            stream.write(json.dumps({"time_s":stamp,"solver_time_s":solver_stamp,"states":states,
                      "observations":obs,"current_m_s":current,"collector_current_m_s":last_velocity.get(-2),
                      "commands":commands,
                      "particles":[[item.id,*item.p,*item.v,item.status] for item in items]},allow_nan=False)+"\n")
            stream.flush()
            previous_epoch=epoch
            last_clock=solver_stamp
            deadline=time.monotonic()+timeout
            atomic(folder/"ready",f"{epoch}\n")
        else:
            raise TimeoutError("OpenFOAM did not publish another exchange request before the timeout.")
    with (folder/"trajectories.csv").open("w",encoding="utf-8",newline="") as output:
        writer=csv.writer(output)
        writer.writerow(("time_s","particle_id","x_m","y_m","z_m","vx_m_s","vy_m_s","vz_m_s","status"))
        for line in journal.read_text(encoding="utf-8").splitlines():
            row=json.loads(line)
            writer.writerows((row["time_s"],*body) for body in row["particles"])
    report={"exchange_epochs":previous_epoch+1,"last_exchange_solver_s":last_clock,
            "steering_jet_on_commands":active_jets,"missing_velocity_samples":misses,
            "captured":len(captured_ids),"particles":len(items),
            "contact_impulse_ns":sum(p.impulse["contact"] for p in items)}
    (folder/"summary.json").write_text(json.dumps(report,indent=2)+"\n",encoding="utf-8")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("case",type=Path)
    p.add_argument("manifest",type=Path)
    args=p.parse_args()
    run(args.case,args.manifest)
