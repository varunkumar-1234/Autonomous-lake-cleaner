"""Depth-averaged finite-volume basin hydraulics, with independent physical controls.

The integrated unknowns are depth h and discharges h*u, h*v. Momentum
injection by pumps and actuators is distributed conservatively over cells.
"""
from __future__ import annotations

import math
import numpy as np

GRAVITY = 9.80665
DENSITY = 998.2
DEPTH = 2.5
WIDTH, HEIGHT = 52., 34.
BAFFLES = (((36., 8.), (40., 12.)), ((36., 26.), (40., 22.)))


def unit(vector):
    return tuple(x / math.hypot(*vector) for x in vector)


def derive_wall_mask(x, y, dx, dy, barrier):
    """Block connections across baffles, snap endpoints only to the FV grid."""
    vertical = np.zeros((len(y), len(x)-1), dtype=bool)
    horizontal = np.zeros((len(y)-1, len(x)), dtype=bool)
    for (x0,y0),(x1,y1) in barrier:
        x_at_y = x0 + (x1-x0)*(y-y0)/(y1-y0)
        around_y = (y >= min(y0,y1)) & (y < max(y0,y1))
        vertical |= around_y[:,None] & (x_at_y[:,None] >= x[:-1]) & (x_at_y[:,None] < x[1:])
        y_at_x = y0 + (y1-y0)*(x-x0)/(x1-x0)
        around_x = (x >= min(x0,x1)) & (x < max(x0,x1))
        horizontal |= around_x & (y_at_x >= y[:-1,None]) & (y_at_x < y[1:,None])
    return vertical,horizontal


def flux(left, right, normal):
    """Rusanov flux for flat-bed, hydrostatic shallow-water equations."""
    hl, hr = left[0], right[0]
    ul, ur = left[normal]/hl, right[normal]/hr
    signal = np.maximum(abs(ul)+np.sqrt(GRAVITY*hl), abs(ur)+np.sqrt(GRAVITY*hr))
    result = .5*(left*ul + right*ur - signal*(right-left))
    result[normal] += .25*GRAVITY*(hl*hl+hr*hr)
    return result


def wall_flux(active, normal, facing):
    """Only normal momentum crosses a reflecting interface."""
    h = active[0]
    u = active[normal]/h
    return h*u*u + .5*GRAVITY*h*h + facing*(abs(u)+np.sqrt(GRAVITY*h))*active[normal]


class Water:
    def __init__(self, resolution, speed, ramp, hardware, pump_flow, collector, depth=DEPTH):
        self.nx, self.ny = round(WIDTH/resolution), round(HEIGHT/resolution)
        self.dx, self.dy = WIDTH/self.nx, HEIGHT/self.ny
        self.area = self.dx*self.dy
        self.x = (np.arange(self.nx)+.5)*self.dx
        self.y = (np.arange(self.ny)+.5)*self.dy
        self.h0 = depth
        self.speed = speed
        self.ramp = ramp
        self.hardware = hardware
        self.pump_flow = pump_flow if hardware == "pump" else 0.
        self.collector_flow = .026 if collector else 0.
        self.state = np.zeros((3,self.ny,self.nx),dtype=float)
        self.state[0].fill(depth)
        self.time = self.boundary_volume = self.inlet_throughput = 0.
        self.pump_error_m3 = 0.
        self.pump_energy_j = 0.
        self.minimum_depth = depth
        self.maximum_speed = 0.
        self.steps = 0
        self.baffles = BAFFLES if hardware=="baffles" else ()
        self.walls_x,self.walls_y = derive_wall_mask(self.x,self.y,self.dx,self.dy,self.baffles)
        self.force = np.zeros((2,self.ny,self.nx),dtype=float)
        self.devices = self.build_devices()
        self.initial_volume = self.volume()

    def build_devices(self):
        areas=[]
        add=lambda label,xy,flow,direction,exit_speed: areas.append(
            (label,self.footprint(*xy),flow,direction,exit_speed))
        if self.collector_flow:
            add("collector",(45.79,17),-self.collector_flow,(0,0),0.)
            add("collector",(48.05,18.20),self.collector_flow,(1,0),self.collector_flow/(.3*.26))
        if self.pump_flow:
            add("bank",(48.03,4),-self.pump_flow,(0,0),0.)
            for y in (10.,24.):
                add("bank",(38.,y),self.pump_flow/2,unit((8.,17-y)),self.pump_flow/(2*math.pi*.04**2))
        return areas

    def volume(self):
        return self.state[0].sum(dtype=float)*self.area

    def prescribed(self, when):
        return self.speed*min(1,when/self.ramp) if self.ramp else self.speed

    def footprint(self, x, y):
        a,b=x/self.dx-.5,y/self.dy-.5
        i,j=math.floor(a),math.floor(b)
        f,g=a-i,b-j
        return tuple((max(0,min(self.ny-1,j+dj)),max(0,min(self.nx-1,i+di)),weight)
                     for di,dj,weight in ((0,0,(1-f)*(1-g)),(1,0,f*(1-g)),
                                          (0,1,(1-f)*g),(1,1,f*g)))

    def velocity(self, x, y):
        return tuple(sum(self.state[component,j,i]*weight/self.state[0,j,i]
                         for j,i,weight in self.footprint(x,y)) for component in (1,2))

    def stage(self, x, y):
        return sum(self.state[0,j,i]*weight for j,i,weight in self.footprint(x,y))-self.h0

    def add_force(self, xy, force):
        for j,i,weight in self.footprint(*xy):
            self.force[0,j,i] += weight*force[0]
            self.force[1,j,i] += weight*force[1]

    def interior(self, normal):
        s=self.state
        if normal==1:
            return s[:,:,:-1],s[:,:,1:],self.walls_x
        return s[:,:-1],s[:,1:],self.walls_y

    def previous_walls(self, change, dt, normal, left, right, walls):
        flow=flux(left,right,normal)
        flow[:,walls]=0
        if normal==1:
            west,east=change[:,:,:-1],change[:,:,1:]
            edge_a,edge_b=self.state[:,:,0],self.state[:,:,-1]
            change[1,:,0]+=dt*wall_flux(edge_a,1,-1)
            change[1,:,-1]-=dt*wall_flux(edge_b,1,1)
        else:
            west,east=change[:,:-1],change[:,1:]
        west-=dt*flow
        east+=dt*flow
        west[normal,walls]-=dt*wall_flux(left,normal,1)[walls]
        east[normal,walls]+=dt*wall_flux(right,normal,-1)[walls]

    def apply_sources(self, dt):
        total=0.
        for _, centers, rate, axis, speed in self.devices:
            for j,i,weight in centers:
                dh=rate*weight*dt/self.area
                h=self.state[0,j,i]
                self.state[0,j,i]+=dh
                if rate<0:
                    self.state[1:,j,i]*=1+dh/h
                else:
                    self.state[1:,j,i]+=np.asarray(axis)*speed*dh
                total+=dh*self.area
        self.pump_error_m3+=total
        self.state[1:]+=dt*self.force/(DENSITY*self.area)
        # Semi-implicit Manning friction for the smooth model basin floor.
        h,hu,hv=self.state
        speed=np.hypot(hu,hv)/h
        factor=1+dt*GRAVITY*.015**2*speed/(h**(4/3))
        self.state[1:]/=factor
        self.pump_energy_j+=dt*DENSITY*GRAVITY*(1.5*self.collector_flow+1.3*self.pump_flow)/.63

    def advance(self, until):
        while self.time<until-1e-9:
            s=self.state
            h,hu,hv=s
            c=np.sqrt(GRAVITY*h)
            signal=(np.max(c+abs(hu)/h)/self.dx + np.max(c+abs(hv)/h)/self.dy)
            dt=min(until-self.time,.72/signal)
            change=np.zeros_like(s)
            for axis,width in ((1,self.dx),(2,self.dy)):
                self.previous_walls(change,dt/width,axis,*self.interior(axis))
            south, north=s[:,0],s[:,-1]
            ghost_in,ghost_out=south.copy(),north.copy()
            # Boundary face mass flux equals depth times the prescribed velocity.
            ghost_in[2]=2*south[0]*self.prescribed(self.time+dt/2)-south[2]
            # Fix the stage at the northern face and extrapolate water velocity.
            ghost_out[0]=np.maximum(2*self.h0-north[0],.1)
            ghost_out[1:]*=ghost_out[0]/north[0]
            influx,outflux=flux(ghost_in,south,2),flux(north,ghost_out,2)
            change[:,0]+=dt*influx/self.dy
            change[:,-1]-=dt*outflux/self.dy
            self.boundary_volume+=dt*(influx[0]-outflux[0]).sum()*self.dx
            self.inlet_throughput+=dt*np.maximum(influx[0],0).sum()*self.dx
            self.state+=change
            self.apply_sources(dt)
            self.time+=dt
            self.steps+=1
            self.minimum_depth=min(self.minimum_depth,float(np.min(self.state[0])))
            self.maximum_speed=max(self.maximum_speed,float(np.max(
                np.hypot(self.state[1],self.state[2])/self.state[0])))
            if self.minimum_depth <= .1 or not np.isfinite(self.state).all():
                raise ArithmeticError("Water depth left the wet, hydrostatic model's domain.")

    def balance(self):
        total=self.volume()-self.initial_volume-self.boundary_volume-self.pump_error_m3
        return {"mass_residual_m3": float(total),
                "paired_source_residual_m3":float(self.pump_error_m3),
                "integrated_inflow_m3":float(self.inlet_throughput),
                "mass_residual_percent":float(100*abs(total)/self.inlet_throughput) if self.inlet_throughput else None,
                "minimum_depth_m":self.minimum_depth,"max_speed_m_s":self.maximum_speed,
                "steps":self.steps}
