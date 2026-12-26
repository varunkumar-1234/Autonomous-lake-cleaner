"""Closed-loop integration test with 3D debris and uncalibrated current surrogates."""
from __future__ import annotations

import argparse
import csv
import json
import math
import random
from dataclasses import dataclass, field
from pathlib import Path

from control import Controller, LEGACY, angle
from geometry import SPEC, properties
from thrusters import bollard_power

RHO = 998.2
GRAVITY = 9.80665
DEPTH = 2.5
WIDTH, HEIGHT = 52., 34.
SHAPES = {
    "fragment": (.10, .07, .025, .84, 1.05),
    "film": (.18, .12, .009, .62, 1.18),
    "bottle": (.22, .06, .06, .33, .95),
}
HEADINGS = {"following": (1., 0.), "opposing": (-1., 0.),
            "cross": (0., 1.), "cross-negative": (0., -1.)}
BAFFLES = (((36., 8.), (40., 12.)), ((36., 26.), (40., 22.)))
FRAME = SPEC["frames_m"]
SECTIONS = SPEC["demihull_sections_m"]


def dot(a, b):
    return sum(x*y for x, y in zip(a,b))


def add(a, b):
    return tuple(x+y for x,y in zip(a,b))


def sub(a, b):
    return tuple(x-y for x,y in zip(a,b))


def times(a, k):
    return tuple(x*k for x in a)


def rotate(v, theta):
    c, s = math.cos(theta), math.sin(theta)
    return c*v[0]-s*v[1], s*v[0]+c*v[1]


def unit(v):
    n = math.hypot(*v)
    return times(v, 1/n) if n else tuple(0.0 for _ in v)


def bound(v, low, high):
    return min(high, max(low, v))


@dataclass
class Boat:
    id: int
    xy: tuple[float, float]
    yaw: float = 0.
    v: tuple[float, float] = (0., 0.)
    yaw_rate: float = 0.
    command: dict = field(default_factory=dict)
    energy_j: float = 0.
    contact_ns: float = 0.

    def state(self):
        return {"id": self.id, "position_m": [*self.xy, 0.],
                "velocity_m_s": [*self.v, 0.], "yaw_rad": self.yaw, "yaw_rate_rad_s": self.yaw_rate}


@dataclass
class Debris:
    id: int
    shape: str
    origin: tuple[float, float]
    p: tuple[float, float, float]
    v: tuple[float, float, float] = (0., 0., 0.)
    status: str = "floating"
    captured_s: float | None = None
    last_baffle_hit_s: float = -100.
    stuck_s: float = 0.
    impulse: dict = field(default_factory=lambda: {"ambient": 0., "hull_wake": 0.,
                                                  "prop_wash": 0., "steering_jet": 0.,
                                                  "fixed_pump": 0., "collector": 0., "contact": 0.})

    @property
    def radius(self):
        return min(SHAPES[self.shape][:2])/2


class Basin:
    def __init__(self, speed, heading, ramp, hardware, pump, feedback):
        self.direction = HEADINGS[heading]
        self.speed = speed
        self.ramp = ramp
        self.hardware = hardware
        self.pump_limit = pump
        self.pump = 0. if feedback else pump
        self.feedback = feedback
        self.collector_q = .026
        self.baffles = BAFFLES if hardware == "baffles" else ()

    def background(self, t):
        gain = min(1., t/self.ramp) if self.ramp else 1.
        return times(self.direction, self.speed*gain)

    @staticmethod
    def jet(p, origin, direction, q, diameter, spread):
        relative = sub(p, origin)
        downstream = dot(relative[:2], direction)
        if q == 0. or downstream < 0 or downstream > 10:
            return (0., 0.)
        cross = math.sqrt(max(0, dot(relative,relative)-downstream**2))
        width = diameter/2 + spread*downstream
        velocity = 4*q/(math.pi*diameter**2)*diameter/(diameter+.39*downstream)
        return times(direction, velocity*math.exp(-.5*(cross/max(.01,width))**2))

    def components(self, point, t, boats):
        x, y, z = point
        ambient = self.background(t)
        if z < -.3:
            ambient = times(ambient, max(.30, ((z+DEPTH)/DEPTH)**.2))
        velocity = {"ambient": ambient, "hull_wake": (0.,0.), "prop_wash": (0.,0.),
                    "steering_jet": (0.,0.), "fixed_pump": (0.,0.), "collector": (0.,0.)}
        for a,b in self.baffles:
            axis = unit(sub(b,a))
            if dot(ambient,axis) < 0:
                axis = times(axis,-1)
            tangent = dot(ambient, axis)
            distance = math.hypot(*sub((x,y), times(add(a,b),.5)))
            influence = .65*math.exp(-(distance/2.6)**2)
            velocity["ambient"] = add(velocity["ambient"], times(sub(times(axis,tangent),ambient),influence))
        if self.hardware == "pump":
            for ypos in (10.,24.):
                direction = unit((8.,17.-ypos))
                field = self.jet(point, (38.,ypos,-.34), direction, self.pump/2, .08, .15)
                velocity["fixed_pump"] = add(velocity["fixed_pump"], field)
        toward = sub((46.,17.,-.22), point)
        distance = math.hypot(*toward)
        if x < 46 and distance < 4:
            strength = min(.48, self.collector_q/(.04 + math.pi*distance**2))*max(0.,1-distance/4)
            velocity["collector"] = times(unit(toward)[:2], strength)
        for boat in boats:
            local = rotate(sub((x,y),boat.xy),-boat.yaw)
            if math.hypot(*local) > 13:
                continue
            axis = rotate((1.,0.),boat.yaw)
            for offset in (-SPEC["hull_spacing_m"]/2,SPEC["hull_spacing_m"]/2):
                if abs(local[0]) < 4.5:
                    vrel = sub(boat.v, ambient)
                    factor = .18*math.exp(-((local[0]-.6)/2.4)**2-((local[1]-offset)/.55)**2)
                    velocity["hull_wake"] = add(velocity["hull_wake"], times(vrel,factor))
            for key, frame in (("port_n","port_thruster"),("starboard_n","starboard_thruster")):
                thrust = boat.command.get(key,0)
                xy = add(boat.xy,rotate(FRAME[frame][:2],boat.yaw))
                width = .114
                proxy_flow = math.sqrt(abs(thrust)*math.pi*width**2/(4*RHO))
                v = self.jet(point, (*xy, FRAME[frame][2]), times(axis,-1 if thrust>0 else 1),
                             proxy_flow, width, .15)
                velocity["prop_wash"] = add(velocity["prop_wash"],v)
            origin = add(boat.xy,rotate(FRAME["jet_nozzle"][:2],boat.yaw))
            jet_axis = rotate(axis,boat.command.get("jet_angle_rad",0))
            vel = self.jet(point,(*origin,FRAME["jet_nozzle"][2]),jet_axis,
                           boat.command.get("jet_flow_m3_s",0),.05,.18)
            velocity["steering_jet"] = add(velocity["steering_jet"], vel)
        return velocity

    def advance_pump(self, t, dt):
        if self.hardware == "pump" and self.feedback:
            field = self.components((40., 11.7, -.34), t, ())
            longitudinal = sum(v[0] for v in field.values())
            self.pump = bound(self.pump + .032*(.16-longitudinal)*dt,0.,self.pump_limit)


def advance_boat(boat, basin, hydro, t, dt):
    command = boat.command
    rel_world = sub(boat.v, basin.background(t))
    surge, sway = rotate(rel_world,-boat.yaw)
    q = command["jet_flow_m3_s"]
    axis = rotate((1.,0.),command["jet_angle_rad"])
    area = math.pi*.05**2/4
    reaction = RHO*q*q/area
    local_force = (command["port_n"]+command["starboard_n"]-38*surge*abs(surge)-reaction*axis[0],
                   -105*sway*abs(sway)-reaction*axis[1])
    torque = (command["starboard_n"]-command["port_n"])*SPEC["hull_spacing_m"]/2
    torque -= FRAME["jet_nozzle"][0]*reaction*axis[1] + 36*boat.yaw_rate
    boat.yaw_rate += torque/(hydro["inertia_at_cg_kg_m2"][2][2]+80)*dt
    boat.yaw = angle(boat.yaw + boat.yaw_rate*dt)
    boat.v = add(boat.v,times(rotate(local_force,boat.yaw),dt/(hydro["mass_kg"]+65)))
    next_xy = add(boat.xy,times(boat.v,dt))
    absolute = abs(math.cos(boat.yaw)), abs(math.sin(boat.yaw))
    x_edge = 1.955*absolute[0]+1.22*absolute[1]
    y_edge = 1.955*absolute[1]+1.22*absolute[0]
    boat.xy = (bound(next_xy[0],x_edge,WIDTH-x_edge), bound(next_xy[1],y_edge,HEIGHT-y_edge))
    for i in range(2):
        if next_xy[i] != boat.xy[i]:
            boat.v = tuple(0. if j==i else v for j,v in enumerate(boat.v))
    motor_power_w = sum(bollard_power(command[key]) for key in ("port_n","starboard_n"))
    boat.energy_j += (motor_power_w + 24 + RHO*GRAVITY*q*1.8/.62)*dt


def hull_contact(debris, boat, hydro):
    relative = rotate(sub(debris.p[:2],boat.xy),-boat.yaw)
    x, y = relative
    if x < SECTIONS[0][0]-debris.radius or x > SECTIONS[-1][0]+debris.radius:
        return
    radius = debris.radius
    offset = math.copysign(SPEC["hull_spacing_m"]/2,y)
    if abs(y-offset) > .213+radius:
        return
    x = bound(x,SECTIONS[0][0],SECTIONS[-1][0])
    for left,right in zip(SECTIONS,SECTIONS[1:]):
        if left[0]<=x<=right[0]:
            fraction=(x-left[0])/(right[0]-left[0])
            b,keel,top=(a+fraction*(v-a) for a,v in zip(left[1:],right[1:]))
            break
    trim_z = debris.p[2]+hydro["waterline_at_midships_m"]+hydro["trim_wl_slope"]*x
    height = (top-keel)/2
    level = (trim_z-(top+keel)/2)/(height+.008)
    if abs(level) >= 1:
        return
    side = min(b, b*math.sqrt(1-level**2)+.005)+radius
    lateral = y-offset
    if abs(lateral) >= side:
        return
    endgap = min(relative[0] - SECTIONS[0][0] + radius, SECTIONS[-1][0] + radius - relative[0])
    if endgap < side-abs(lateral):
        local_normal=(math.copysign(1.,relative[0]),0.)
        depth=endgap
    else:
        # For a tapered section the side normal has a longitudinal component.
        # Pure lateral normals miss the forward impulse on a fragment at the bow.
        width_slope=(right[1]-left[1])/(right[0]-left[0])*math.sqrt(1-level**2)
        local_normal=unit((-width_slope,math.copysign(1.,lateral)))
        depth=(side-abs(lateral))/math.hypot(width_slope,1.)
        if depth<=0:
            return
    normal = rotate(local_normal,boat.yaw)
    hull_velocity=add(boat.v,rotate((-y*boat.yaw_rate,x*boat.yaw_rate),boat.yaw))
    return normal,depth,hull_velocity


def resolve(debris, normal, depth, surface_velocity, mass):
    delta = sub(debris.v[:2],surface_velocity)
    approaching = dot(normal,delta)
    impulse = (0.,0.)
    if approaching < 0:
        tangent = sub(delta,times(normal,approaching))
        jt = min(math.hypot(*tangent),.35*(-approaching)*1.16)
        change = sub(times(normal,-1.16*approaching),times(unit(tangent),jt))
        debris.v = (*add(debris.v[:2],change),debris.v[2])
        impulse = times(change,mass)
    debris.p = (*add(debris.p[:2],times(normal,depth+1e-4)),debris.p[2])
    debris.impulse["contact"] += math.hypot(*impulse)
    return impulse


def move_debris(item, basin, boats, hydro, t, dt):
    if item.status in ("captured","escaped"):
        return
    length,width,thickness,fraction,cd = SHAPES[item.shape]
    volume = length*width*thickness
    mass = RHO*volume*fraction
    effective = mass + RHO*volume*.5
    prev = item.p
    velocities = basin.components(prev,t,boats)
    u = tuple(sum(vector[i] for vector in velocities.values()) for i in (0,1))
    relative = sub(u,item.v[:2])
    depth_fraction = bound(.5-prev[2]/thickness,0,1)
    drag_area = depth_fraction*thickness*(width+length)/2
    k = .5*RHO*cd*drag_area/effective*math.hypot(*relative)*dt
    horizontal = add(item.v[:2],times(relative,k/(1+k)))
    for name, v in velocities.items():
        component = sub(v,item.v[:2]) if name=="ambient" else v
        item.impulse[name] += math.hypot(*times(component,effective*k/(1+k)))
    weight = (RHO*volume*depth_fraction-mass)*GRAVITY/effective
    vertical = (item.v[2]+dt*weight)/(1+7*dt)
    item.v = (*horizontal,vertical)
    item.p = add(prev,times(item.v,dt))
    # Capture is a directional mouth crossing, with a simple ideal retaining screen.
    if prev[0]<46<=item.p[0] and basin.collector_q>0:
        blend = (46-prev[0])/(item.p[0]-prev[0])
        crossing = add(prev,times(sub(item.p,prev),blend))
        if abs(crossing[1]-17)<=.75-item.radius and -.18<=crossing[2]<=.1:
            item.status,item.captured_s = "captured",t+dt*blend
            item.p,item.v = crossing,(0.,0.,0.)
            return
    for boat in boats:
        contact = hull_contact(item,boat,hydro)
        if contact:
            impulse = resolve(item,*contact,mass)
            boat.contact_ns += math.hypot(*impulse)
            boat.v = sub(boat.v,times(impulse,1/(hydro["mass_kg"]+65)))
    for a,b in basin.baffles:
        ab = sub(b,a)
        closest = add(a,times(ab,bound(dot(sub(item.p[:2],a),ab)/dot(ab,ab),0,1)))
        away = sub(item.p[:2],closest)
        distance = math.hypot(*away)
        edge = item.radius + .05
        if distance < edge and -.7 <= item.p[2] <= .15:
            normal = unit(away) if distance else unit((-ab[1],ab[0]))
            resolve(item,normal,edge-distance,(0.,0.),mass)
            item.last_baffle_hit_s=t
    if t-item.last_baffle_hit_s < .7 and math.hypot(*item.v[:2]) < .06:
        item.stuck_s+=dt
    else:
        item.stuck_s=0.
    item.status="stranded" if item.stuck_s>=2 else "floating"
    xyz = list(item.p)
    for i, limit in enumerate((WIDTH, HEIGHT)):
        if xyz[i]<0 or xyz[i]>limit:
            sign = -1 if xyz[i]<0 else 1
            if sign*basin.direction[i]>0 and basin.speed>0:
                item.status="escaped"
                return
            xyz[i]=bound(xyz[i],0.,limit)
            item.v=tuple(-.1*v if j==i else v for j,v in enumerate(item.v))
    item.p=tuple(xyz)


def simulate(settings):
    seed = settings["seed"]
    config = json.loads((LEGACY/"config"/"defaults.json").read_text(encoding="utf-8"))
    scenario = json.loads((LEGACY/"scenarios"/(settings["scenario"]+".json")).read_text(encoding="utf-8"))
    hydro = properties()
    basin = Basin(*(settings[key] for key in ("speed","heading","ramp","hardware","pump","feedback")))
    boats = [Boat(i,tuple(station)) for i,station in enumerate(config["vessels"]["start_positions_m"][:settings["fleet"]])]
    debris = []
    layout_random=random.Random(seed)
    for i, particle in enumerate(scenario["initial_debris"]):
        if len(debris) == settings["particles"]:
            break
        shape = ("film" if particle["material"]=="LDPE" else
                 "bottle" if particle["material"]=="PET" else "fragment")
        start = tuple(particle["xy_m"])
        dx,dy = (0.,0.) if seed==scenario["seed"] else tuple(layout_random.uniform(-.55,.55) for _ in range(2))
        start = add(start,(dx,dy))
        z = (.5-SHAPES[shape][3])*SHAPES[shape][2]
        debris.append(Debris(i,shape,start,(*start,z)))
    controller = Controller(seed,settings["jets"],basin.baffles)
    random_sensor = random.Random(seed+83791)
    dt=.02
    iterations=round(settings["duration"]/dt)
    captures, field, trajectories, controls = [],[],[],[]
    pump_energy=0.
    station_errors=[]
    for tick in range(iterations+1):
        t = round(tick*dt,8)
        if tick % 5 == 0:
            observations = []
            if tick % 50 == 0:
                for item in debris:
                    miss = random_sensor.random()
                    noise = (random_sensor.gauss(0,.18),random_sensor.gauss(0,.18))
                    observed = any(math.hypot(*sub(item.p[:2],b.xy))<18 and
                                   abs(angle(math.atan2(item.p[1]-b.xy[1],item.p[0]-b.xy[0])-b.yaw))<1.10
                                   for b in boats)
                    if item.status in ("floating","stranded") and observed and miss>.12:
                        observations.append({"id":item.id,"position_m":[*add(item.p[:2],noise),0.],
                                             "time_s":t,"sigma_m":.18})
            gauge = basin.components((40.,11.7,-.34),t,())
            gauge = tuple(sum(v[i] for v in gauge.values()) for i in (0,1))
            commands = controller.tick({"time_s": t, "vessels": [b.state() for b in boats],
                                        "observations": observations, "captures": captures,
                                        "current_estimate_m_s": [*gauge,0.]})
            for boat,command in zip(boats,commands):
                boat.command=command
                if command["role"] in ("herd","isolate") and command["target_m"]:
                    station_errors.append(math.hypot(*sub(boat.xy,command["target_m"])))
                controls.append({"time_s":t,**command})
            if tick % 50 == 0 or tick==iterations:
                field.append((t,*basin.background(t),*gauge,basin.pump,
                              basin.collector_q))
                for item in debris:
                    trajectories.append((t,"debris",item.id,*item.p,*item.v,item.status))
                for boat in boats:
                    trajectories.append((t,"usv",boat.id,*boat.xy,0.,*boat.v,0.,boat.command.get("role")))
            captures=[]
        if tick == iterations:
            break
        basin.advance_pump(t,dt)
        pump_energy += RHO*GRAVITY*(basin.pump*1.3+basin.collector_q*1.5)/.63*dt
        for boat in boats:
            advance_boat(boat,basin,hydro,t,dt)
        for item in debris:
            old=item.status
            move_debris(item,basin,boats,hydro,t,dt)
            if old!="captured" and item.status=="captured":
                captures.append(item.id)
    energy = (pump_energy+sum(boat.energy_j for boat in boats))/3600
    timings = sorted(d.captured_s for d in debris if d.status=="captured")
    return {"model":"engineering integration test with uncalibrated flow surrogates",
            "settings":settings, "counts":{state:sum(x.status==state for x in debris)
            for state in ("captured","escaped","stranded","floating")},
            "capture_times_s":timings, "energy_wh":energy,
            "wh_per_capture":energy/len(timings) if timings else None,
            "contact_ns":{kind:sum(d.impulse[kind] for d in debris) for kind in debris[0].impulse},
            "station_keeping_rmse_m":math.sqrt(sum(v*v for v in station_errors)/len(station_errors))
            if station_errors else None}, field, trajectories, controls


def run(settings, output):
    summary, field, trajectories, controls = simulate(settings)
    output.mkdir(parents=True, exist_ok=True)
    (output/"summary.json").write_text(json.dumps(summary,indent=2)+"\n",encoding="utf-8")
    for filename, header, rows in (
        ("gauges.csv", ("time_s","requested_u","requested_v","gauge_u","gauge_v","bank_m3_s","collector_m3_s"),field),
        ("trajectories.csv", ("time_s","kind","id","x","y","z","vx","vy","vz","status"),trajectories),
    ):
        with (output/filename).open("w",newline="",encoding="utf-8") as stream:
            writer=csv.writer(stream)
            writer.writerow(header)
            writer.writerows(rows)
    (output/"commands.jsonl").write_text("".join(json.dumps(x)+"\n" for x in controls),encoding="utf-8")
    return summary


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    parser.add_argument("--scenario",choices=tuple(f"S{i:02}" for i in range(1,7)),default="S01")
    parser.add_argument("--fleet",type=int,choices=range(0,13),default=3)
    parser.add_argument("--seed",type=int,default=41001)
    parser.add_argument("--speed",type=float,choices=(0.,.1,.25,.4),default=.25)
    parser.add_argument("--heading",choices=tuple(HEADINGS),default="cross")
    parser.add_argument("--ramp",type=float,default=15.)
    parser.add_argument("--hardware",choices=("clear","pump","baffles"),default="clear")
    parser.add_argument("--pump",type=float,default=.020,help="Pump limit or fixed flow, in m^3/s.")
    parser.add_argument("--feedback",action="store_true")
    parser.add_argument("--jets-off",dest="jets",action="store_false")
    parser.add_argument("--particles",type=int,choices=range(1,37),default=36)
    parser.add_argument("--duration",type=int,default=180)
    settings=vars(parser.parse_args())
    output=settings.pop("output")
    if settings["duration"] <= 0 or settings["ramp"] < 0 or not 0 <= settings["pump"] <= .020:
        parser.error("Use a positive duration, a non-negative ramp, and pump flow from 0 through .020 m^3/s.")
    if settings["hardware"]!="pump":
        settings["pump"]=0.
    print(json.dumps(run(settings,output),indent=2))
