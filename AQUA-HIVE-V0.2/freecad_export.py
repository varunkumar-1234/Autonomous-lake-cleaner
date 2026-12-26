"""Build the assembly in FreeCAD. Run with FreeCAD's Python modules on sys.path."""
from pathlib import Path

import FreeCAD as App
import Part

from geometry import SPEC, rings


def v(point):
    return App.Vector(*(coordinate*1000 for coordinate in point))


def make(output):
    doc = App.newDocument("AquaHiveWamV")
    label = doc.addObject("App::FeaturePython", "Reference")
    for name, value in (("HullLength", SPEC["overall_hull_length_m"]), ("Beam", SPEC["beam_m"]),
                        ("DemihullSpacing", SPEC["hull_spacing_m"])):
        label.addProperty("App::PropertyLength", name, "RobotX reference")
        setattr(label, name, value*1000)
    label.addProperty("App::PropertyString", "Source")
    label.Source = SPEC["reference"]
    lofts = []
    for side, sign in (("Port", 1), ("Starboard", -1)):
        sections = []
        for index, ring in enumerate(rings()):
            points = [v((x, y+sign*SPEC["hull_spacing_m"]/2, z)) for x,y,z in ring]
            feature = doc.addObject("Part::Feature", f"{side}Section{index:02}")
            feature.Shape = Part.makePolygon(points+points[:1])
            sections.append(feature)
        hull = doc.addObject("Part::Loft", side+"Demihull")
        hull.Sections = sections
        hull.Solid = True
        hull.Ruled = True
        lofts.append(hull)
    deck = doc.addObject("Part::Box", "PayloadDeck")
    deck.Length, deck.Width, deck.Height = 1400, 1850, 100
    deck.Placement.Base = v((-.70, -.925, .47))
    mast = doc.addObject("Part::Cylinder", "CameraMast")
    mast.Radius, mast.Height = 32, 880
    mast.Placement.Base = v((.10, 0, .57))
    fittings = []
    for name, frame, radius, length in (
            ("PortDrive", "port_thruster", .08, .17),
            ("StarboardDrive", "starboard_thruster", .08, .17),
            ("JetNozzle", "jet_nozzle", .025, .11),
            ("JetIntake", "jet_intake", .045, .08),
    ):
        part = doc.addObject("Part::Cylinder", name)
        part.Radius, part.Height = radius*1000, length*1000
        part.Placement = App.Placement(v(SPEC["frames_m"][frame]),
                                       App.Rotation(App.Vector(0, 0, 1), App.Vector(1, 0, 0)))
        fittings.append(part)
    doc.recompute()
    for hull in lofts:
        if not hull.Shape.isValid() or len(hull.Shape.Solids) != 1:
            raise ValueError(f"{hull.Name} is not a valid solid loft.")
        for section in hull.Sections:
            if section.ViewObject is not None:
                section.ViewObject.Visibility = False
    output.mkdir(parents=True, exist_ok=True)
    doc.saveAs(str(output / "WAM-V-AQUA.FCStd"))
    Part.export(lofts+[deck, mast]+fittings, str(output / "WAM-V-AQUA.step"))
    print("Exported valid RobotX reference assembly:", output)


if __name__ == "__main__":
    make(Path(__file__).resolve().parent / "artifacts" / "vessel")
