"""Export a Gazebo inspection world for the CFD-owned vessel geometry."""
from __future__ import annotations

import argparse
import xml.etree.ElementTree as ET
from pathlib import Path
from geometry import build


def world(output, fleet):
    output.mkdir(parents=True, exist_ok=True)
    hydro=build(output/"vessel")
    root=ET.Element("sdf",version="1.9")

    def add(parent,kind,value=None,**attrs):
        item=ET.SubElement(parent,kind,attrs)
        if value is not None:
            item.text=str(value)
        return item

    arena=add(root,"world",name="aqua_basin")
    for file,name in (("gz-sim-physics-system","Physics"),
                      ("gz-sim-user-commands-system","UserCommands"),
                      ("gz-sim-scene-broadcaster-system","SceneBroadcaster"),
                      ("gz-sim-sensors-system","Sensors")):
        plugin=add(arena,"plugin",filename=file,name="gz::sim::systems::"+name)
        if name=="Sensors":
            add(plugin,"render_engine","ogre2")
    light=add(arena,"light",name="sun",type="directional")
    add(light,"direction","-0.4 0.3 -0.8")
    add(light,"diffuse","0.85 0.85 0.85 1")
    add(light,"specular","0.15 0.15 0.15 1")
    for label,pose,size,color in (
        ("basin_floor","26 17 -2.61 0 0 0","52 34 0.2","0.26 0.29 0.30 1"),
        ("water_surface","26 17 -0.027 0 0 0","52 34 0.033","0.05 0.26 0.36 1"),
        ("collector","46.8 17 -0.2 0 0 0","1.6 1.5 0.6","0.15 0.6 0.4 1"),
    ):
        model=add(arena,"model",name=label)
        add(model,"static","true")
        add(model,"pose",pose)
        view=add(add(model,"link",name="body"),"visual",name="surface")
        add(add(add(view,"geometry"),"box"),"size",size)
        material=add(view,"material")
        add(material,"ambient",color)
        add(material,"diffuse",color)
        if label=="water_surface":
            add(view,"transparency","0.32")
    for i,(x,y) in enumerate(((14,17),(17,10),(17,24))[:fleet]):
        item=ET.parse(output/"vessel"/"model.sdf").find("model")
        item.set("name",f"aqua{i}")
        for resource in item.findall(".//mesh/uri"):
            resource.text="vessel/"+resource.text
        arena.append(item)
        add(item,"static","true")
        add(item,"pose",f"{x} {y} {-hydro['waterline_at_midships_m']} 0 0 0")
    ET.indent(root,"  ")
    file=output/"aqua_basin.sdf"
    ET.ElementTree(root).write(file,encoding="utf-8",xml_declaration=True)
    return file


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("output",type=Path)
    p.add_argument("--fleet",type=int,choices=(1,3),default=3)
    args=p.parse_args()
    print(world(args.output,args.fleet))
