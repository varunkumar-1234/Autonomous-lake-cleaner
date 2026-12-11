"""RobotX reference geometry, exterior mesh, and loading calculation in SI units."""
from __future__ import annotations

import json
import math
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SPEC = json.loads((ROOT / "vessel.json").read_text(encoding="utf-8"))
N = 48
RHO = 998.2
TAU = math.tau


def rings():
    # Longitudinal stations use a common correspondence for the loft and CFD mesh.
    for x, b, keel, top in SPEC["demihull_sections_m"]:
        yield [(x, b * math.cos(TAU * i / N),
                (top + keel) / 2 + (top - keel) / 2 * math.sin(TAU * i / N))
               for i in range(N)]


def clipped_section(ring, level):
    result = []
    previous = ring[-1]
    for point in ring:
        if (previous[2] <= level) != (point[2] <= level):
            fraction = (level - previous[2]) / (point[2] - previous[2])
            result.append((previous[1] + fraction * (point[1] - previous[1]), level))
        if point[2] <= level:
            result.append(point[1:])
        previous = point
    return result


def section_area_and_moment(section):
    cross = area = moment = 0.0
    if section:
        for (y0, z0), (y1, z1) in zip(section, section[1:] + section[:1]):
            cross = y0 * z1 - y1 * z0
            area += cross / 2
            moment += (z0 + z1) * cross / 6
    return area, moment


def submerged(level, trim=0):
    profiles = list(rings())
    # Simpson integration through the linearly interpolated station sections.
    volume = mx = mz = 0.0
    previous = profiles[0]
    for current in profiles[1:]:
        middle = [tuple((a + b) / 2 for a, b in zip(left, right))
                  for left, right in zip(previous, current)]
        factor = 2 * (current[0][0] - previous[0][0]) / 6
        for ring, weight in zip((previous, middle, current), (1, 4, 1)):
            x = ring[0][0]
            area, moment = section_area_and_moment(clipped_section(ring, level + trim*x))
            volume += factor * weight * area
            mx += factor * weight * area * x
            mz += factor * weight * moment
        previous = current
    return volume, (mx / volume if volume else 0, 0, mz / volume if volume else 0)


def properties():
    components = SPEC["payload"]
    m = sum(item["kg"] for item in components)
    cg = tuple(sum(item["kg"] * item["xyz_m"][axis] for item in components) / m
               for axis in range(3))
    inertia = [[0.0] * 3 for _ in range(3)]
    for item in components:
        delta = [q - c for q, c in zip(item["xyz_m"], cg)]
        widths = item["equivalent_box_m"]
        for axis in range(3):
            for other in range(3):
                if axis == other:
                    inertia[axis][axis] += item["kg"] * sum(
                        delta[k]**2 + widths[k]**2 / 12 for k in range(3) if k != axis)
                else:
                    inertia[axis][other] -= item["kg"] * delta[axis] * delta[other]
    level, trim = 0.0, 0.0
    for _ in range(22):
        vol, cb = submerged(level, trim)
        errors = (vol - m / RHO, (cb[0] - cg[0]) * vol)
        if max(map(abs, errors)) < 1e-9:
            break
        derivatives = []
        for h, slope in ((level + 1e-4, trim), (level, trim + 1e-4)):
            v, b = submerged(h, slope)
            derivatives.append(((v-vol)/1e-4, ((b[0]-cg[0])*v - errors[1])/1e-4))
        (a, c), (b, d) = derivatives
        det = a*d-b*c
        if abs(det) < 1e-10:
            raise ValueError("Unable to find an equilibrium waterline.")
        level -= (d*errors[0]-b*errors[1])/det
        trim -= (-c*errors[0]+a*errors[1])/det
    else:
        raise ValueError("Hydrostatic equilibrium did not converge.")
    h = .002
    a_waterplane = (submerged(level + h, trim)[0] - submerged(level - h, trim)[0]) / (2*h)
    bm_roll = a_waterplane * (SPEC["hull_spacing_m"]/2)**2 / vol
    return {
        "mass_kg": m, "cg_m": cg, "inertia_at_cg_kg_m2": inertia,
        "displaced_m3": vol, "cb_m": cb, "waterline_at_midships_m": level,
        "trim_wl_slope": trim, "draft_at_midships_m": level - min(s[2] for s in SPEC["demihull_sections_m"]),
        "waterplane_m2": a_waterplane, "roll_gm_lower_bound_m": bm_roll + cb[2] - cg[2],
        "force_balance_error_n": (RHO * vol - m) * 9.80665,
        "pitch_balance_error_nm": (cb[0] - cg[0]) * m * 9.80665,
    }


def transform(point, pose):
    x, y, z = point
    px, py, pz, yaw = pose
    return (px + x*math.cos(yaw) - y*math.sin(yaw),
            py + x*math.sin(yaw) + y*math.cos(yaw), z+pz)


def hull_faces(pose=(0, 0, 0, 0), pitch=0.):
    profile = list(rings())
    for offset in (-SPEC["hull_spacing_m"]/2, SPEC["hull_spacing_m"]/2):
        shifted = [[transform((x*math.cos(pitch)+z*math.sin(pitch), y+offset,
                               z*math.cos(pitch)-x*math.sin(pitch)), pose)
                    for x,y,z in ring] for ring in profile]
        for left, right in zip(shifted, shifted[1:]):
            for i in range(N):
                j = (i+1) % N
                yield left[i], left[j], right[j]
                yield left[i], right[j], right[i]
        for ring, reverse in ((shifted[0], True), (shifted[-1], False)):
            for i in range(1, N-1):
                yield (ring[0], ring[i+1], ring[i]) if reverse else (ring[0], ring[i], ring[i+1])


def stl(path, faces):
    faces = list(faces)
    with path.open("wb") as out:
        out.write(b"AQUA-HIVE watertight exterior in metres".ljust(80, b" "))
        out.write(struct.pack("<I", len(faces)))
        for a, b, c in faces:
            u, v = [q - p for p, q in zip(a, b)], [q - p for p, q in zip(a, c)]
            n = (u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], u[0]*v[1]-u[1]*v[0])
            size = math.sqrt(sum(x*x for x in n))
            if size <= 1e-14:
                raise ValueError("Degenerate triangle.")
            out.write(struct.pack("<12fH", *(x/size for x in n), *a, *b, *c, 0))


def sdf(path, hydro):
    def tag(parent, element, value=None, **attributes):
        entry = ET.SubElement(parent, element, attributes)
        if value is not None:
            entry.text = str(value)
        return entry

    root = ET.Element("sdf", version="1.9")
    model = tag(root, "model", name="aqua_hive_wamv")
    link = tag(model, "link", name="base_link")
    inertial = tag(link, "inertial")
    tag(inertial, "pose", " ".join(map(str, (*hydro["cg_m"], 0, 0, 0))))
    tag(inertial, "mass", hydro["mass_kg"])
    inertia = tag(inertial, "inertia")
    for i, j, key in ((0, 0, "ixx"), (0, 1, "ixy"), (0, 2, "ixz"),
                      (1, 1, "iyy"), (1, 2, "iyz"), (2, 2, "izz")):
        tag(inertia, key, hydro["inertia_at_cg_kg_m2"][i][j])
    for label in ("visual", "collision"):
        part = tag(link, label, name=label+"_hulls")
        tag(tag(tag(part, "geometry"), "mesh"), "uri", "hulls.stl")
    for name, position in SPEC["frames_m"].items():
        frame = tag(model, "frame", name=name, attached_to="base_link")
        tag(frame, "pose", " ".join(map(str, (*position, 0, 0, 0))))
    sensor = tag(link, "sensor", name="debris_camera", type="camera")
    tag(sensor, "pose", " ".join(map(str, (*SPEC["frames_m"]["camera_mount"], 0, .28, 0))))
    tag(sensor, "always_on", "true")
    tag(sensor, "update_rate", 10)
    camera = tag(sensor, "camera")
    tag(camera, "horizontal_fov", 1.4)
    img = tag(camera, "image")
    tag(img, "width", 1280)
    tag(img, "height", 720)
    clip = tag(camera, "clip")
    tag(clip, "near", .25)
    tag(clip, "far", 25)
    ET.indent(root, "  ")
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)


def build(output):
    output.mkdir(parents=True, exist_ok=True)
    hydro = properties()
    (output / "hydrostatics.json").write_text(json.dumps(hydro, indent=2)+"\n", encoding="utf-8")
    stl(output / "hulls.stl", hull_faces())
    sdf(output / "model.sdf", hydro)
    (output / "model.config").write_text(
        '<model><name>AQUA-HIVE WAM-V</name><version>0.2</version>'
        '<sdf version="1.9">model.sdf</sdf><description>RobotX dimension-based reconstruction</description></model>\n',
        encoding="utf-8")
    return hydro
