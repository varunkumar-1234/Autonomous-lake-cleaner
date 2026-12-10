"""Matched nearby-hull diagnostic using the uncalibrated contact and current model."""
import csv
from pathlib import Path

from basin import Basin, Boat, Debris, move_debris, SHAPES
from geometry import properties


def main():
    output=Path(__file__).resolve().parent/"artifacts"/"evidence"/"prescribed-contact-study.csv"
    hydro=properties()
    field=Basin(.10,"following",0.,"clear",0.,False)
    field.collector_q=0.
    dt=.02
    trials=(
        ("no hull",False,False,5.007),
        ("grazing route, jets off",True,False,5.007),
        ("grazing route, jets on",True,True,5.007),
        ("clear route, jets off",True,False,5.62),
    )
    with output.open("w",newline="",encoding="utf-8") as stream:
        writer=csv.writer(stream)
        writer.writerow(("case","time_s","x_m","y_m","z_m","vx_m_s","vy_m_s",
                         "cumulative_contact_impulse_ns","surrogate_wake_impulse_ns",
                         "surrogate_steering_jet_impulse_ns"))
        for case, with_hull, with_jet, y in trials:
            fragment=SHAPES["fragment"]
            position=7.08,y,(.5-fragment[3])*fragment[2]
            item=Debris(0,"fragment",position[:2],position)
            vessel=Boat(0,(5,4))
            vessel.command={"jet_flow_m3_s":.003 if with_jet else 0.,"jet_angle_rad":.65}
            for index in range(201):
                t=index*dt
                if index%5==0:
                    writer.writerow((case,t,*item.p,*item.v[:2],item.impulse["contact"],item.impulse["hull_wake"],
                                     item.impulse["steering_jet"]))
                if index<200:
                    vessel.xy=(5+.60*(t+dt),4.)
                    vessel.v=(.60,0.)
                    move_debris(item,field,[vessel] if with_hull else [],hydro,t,dt)
    print(output)


if __name__=="__main__":
    main()
