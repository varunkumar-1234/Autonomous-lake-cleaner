"""Generate OpenCFD air-water VOF cases and reproducible timed pilot inputs."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

from geometry import hull_faces, properties, stl

HERE = Path(__file__).resolve().parent
RHO_WATER = 998.2
RHO_AIR = 1.204
HEADINGS = {
    "following": ("west", "east", (1, 0, 0)),
    "opposing": ("east", "west", (-1, 0, 0)),
    "cross": ("south", "north", (0, 1, 0)),
    "cross-negative": ("north", "south", (0, -1, 0)),
}
OUTER = ("west", "east", "south", "north", "bottom", "atmosphere")
CORNERS = {
    "west": (0, 4, 7, 3), "east": (1, 2, 6, 5),
    "south": (0, 1, 5, 4), "north": (3, 7, 6, 2),
    "bottom": (0, 3, 2, 1), "atmosphere": (4, 5, 6, 7),
}


def vec(values):
    return "(" + " ".join(f"{x:.10g}" for x in values) + ")"


def create_file(root, name, source, kind="dictionary"):
    path = root / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        "FoamFile\n{\n    version 2.0;\n    format ascii;\n"
        f"    class {kind};\n    object {path.name};\n}}\n\n{source}\n",
        encoding="ascii", newline="\n")


def generate(root, *, mesh="coarse", full=False, speed=.25, heading="following",
             ramp=0., duration=4., dt=.01, hulls=1, hardware="clear",
             collector=False, fixed_flow_l_s=15., jet_flow_l_s=0.):
    levels = {"coarse": .45, "medium": .32, "fine": .23}
    step = levels[mesh]
    width, length = (52, 34) if full else (12, 8)
    depth, air = 2.5, .8
    inlet, outlet, direction = HEADINGS[heading]
    if speed == 0:
        inlet = outlet = None
    if hardware != "clear" and not full:
        raise ValueError("Fixed hardware is defined for the full 52 m basin.")
    if collector and not full:
        raise ValueError("Collector coordinates require the full basin.")
    if hulls not in (0, 1, 3):
        raise ValueError("The basin generator supports zero, one, or three reference vessels.")
    if jet_flow_l_s and not hulls:
        raise ValueError("An onboard jet requires a reference hull.")
    if min(speed, ramp, fixed_flow_l_s, jet_flow_l_s) < 0 or fixed_flow_l_s > 20 or jet_flow_l_s > 3:
        raise ValueError("Flow and ramp commands must be within the configured ranges.")
    if duration <= 0 or dt <= 0:
        raise ValueError("Duration and maximum time step must be positive.")

    surfaces = {}
    patch_flows = {}
    initial = [(14, 17), (17, 10), (17, 24)] if full else [(5.0, 4.0), (5.0, 1.7), (5.0, 6.3)]
    hydro = properties()
    triangulation = root / "constant" / "triSurface"
    triangulation.mkdir(parents=True, exist_ok=True)
    for i, (x, y) in enumerate(initial[:hulls]):
        name = f"hull{i}"
        stl(triangulation / f"{name}.stl",
            hull_faces((x, y, -hydro["waterline_at_midships_m"], 0.), 
                       pitch=math.atan(hydro["trim_wl_slope"])))
        surfaces[name] = ["wall", "(1 1)"]
        if jet_flow_l_s:
            duct(triangulation, surfaces, patch_flows, name+"jetReturn", (x+1.45, y, -.24),
                 (.25, .20, .18), 0, jet_flow_l_s/1000, True)
            duct(triangulation, surfaces, patch_flows, name+"jetIntake", (x+.12, y, -.40),
                 (.25, .24, .18), 0, jet_flow_l_s/1000, False)

    if collector:
        duct(triangulation, surfaces, patch_flows, "collectorMouth", (46, 17, -.22),
             (1.2, 1.5, .3), math.pi, .026, False)
        duct(triangulation, surfaces, patch_flows, "collectorReturn", (47.7, 18.2, -.72),
             (.38, .3, .26), 0, .026, True)
    if hardware == "pump":
        q = fixed_flow_l_s/1000
        duct(triangulation, surfaces, patch_flows, "bankSuction", (48.2, 4., -.56),
             (.50, .4, .30), math.pi, q, False)
        for i, y in enumerate((10., 24.)):
            yaw = math.atan2(17-y, 8)
            duct(triangulation, surfaces, patch_flows, f"bankJet{i}", (38., y, -.34),
                 (.34, .24, .20), yaw, q/2, True)
    elif hardware == "baffles":
        for i, (center, yaw) in enumerate((((38, 10, -.275), math.pi/4),
                                           ((38, 24, -.275), -math.pi/4))):
            name = f"baffle{i}"
            solid = box_faces(center, (math.sqrt(32), .10, .85), yaw)
            stl(triangulation / f"{name}.stl", (tri for face in solid for tri in face))
            surfaces[name] = ["wall", "(3 3)"]

    nx, ny = math.ceil(width/step), math.ceil(length/step)
    wet, dry = math.ceil(depth/step), math.ceil(air/step)
    full_cells = nx, ny, wet+dry
    points = [(x,y,z) for z in (-depth,0,air)
              for x,y in ((0,0),(width,0),(width,length),(0,length))]
    blocks = [
        f"hex (0 1 2 3 4 5 6 7) ({nx} {ny} {wet}) simpleGrading (1 1 1)",
        f"hex (4 5 6 7 8 9 10 11) ({nx} {ny} {dry}) simpleGrading (1 1 1)",
    ]
    boundaries = []
    for name, corners in CORNERS.items():
        boundary_type = "patch" if name in (inlet, outlet, "atmosphere") else "wall"
        upper = tuple(v+4 for v in corners)
        faces = [corners] if name=="bottom" else [upper] if name=="atmosphere" else [corners,upper]
        boundaries.append(f"{name} {{type {boundary_type}; faces ({' '.join(map(vec,faces))});}}")
    create_file(root, "system/blockMeshDict", f"""scale 1;
vertices ({" ".join(map(vec, points))});
blocks ({" ".join(blocks)});
edges ();
boundary ({" ".join(boundaries)});
mergePatchPairs ();
""")
    if surfaces:
        mesh_spec(root, surfaces, step*.64, full)
    area_wetted = width*length
    create_file(root, "system/setFieldsDict", f"""defaultFieldValues
(
    volScalarFieldValue alpha.water 0
    volVectorFieldValue U (0 0 0)
);
regions
(
    boxToCell
    {{
        box (0 0 {-depth}) ({width} {length} 0);
        fieldValues
        (
            volScalarFieldValue alpha.water 1
            volVectorFieldValue U {vec(tuple(i*speed*(ramp==0) for i in direction))}
        );
    }}
);
""")
    fluid_fields(root, surfaces, patch_flows, inlet, outlet, direction, speed, ramp)
    settings(root, duration, dt, list(surfaces), width, length, inlet, outlet, patch_flows)
    (root / "basin.foam").touch()
    manifest = {
        "scope": "prescribed stationary hull and fixed hardware CFD, OpenCFD interFoam",
        "dimensions_m": [width, length, depth], "mesh": mesh, "background_cells": full_cells,
        "target_current_m_s": speed, "heading": heading, "inlet": inlet, "outlet": outlet,
        "ramp_s": ramp, "duration_s": duration, "dt_max_s": dt, "hulls": hulls,
        "hardware": hardware, "collector": collector, "boundary_pump_flows_m3_s": patch_flows,
        "water_density_kg_m3": RHO_WATER, "air_density_kg_m3": RHO_AIR,
        "nominal_planform_area_m2": area_wetted, "solver": "OpenCFD v2606 interFoam",
    }
    (root / "case.json").write_text(json.dumps(manifest, indent=2)+"\n", encoding="utf-8")
    return manifest


def box_faces(center, size, yaw):
    x, y, z = center
    a, b, c = (d/2 for d in size)
    x_axis = (math.cos(yaw), math.sin(yaw))
    y_axis = (-x_axis[1], x_axis[0])
    corners = [(-a,-b,-c),(a,-b,-c),(a,b,-c),(-a,b,-c),(-a,-b,c),(a,-b,c),(a,b,c),(-a,b,c)]
    points = [(x+u*x_axis[0]+v*y_axis[0], y+u*x_axis[1]+v*y_axis[1], z+w) for u,v,w in corners]
    return [[(points[i], points[j], points[k]), (points[i], points[k], points[l])]
            for i,j,k,l in CORNERS.values()]


def duct(folder, surfaces, flows, name, front, size, yaw, flow, inward):
    # The +x face is the exposed end. The remaining five faces form an impermeable housing.
    half = size[0]/2
    center = (front[0]-half*math.cos(yaw), front[1]-half*math.sin(yaw), front[2])
    patches = box_faces(center, size, yaw)
    with (folder/f"{name}.stl").open("w", encoding="ascii", newline="\n") as stream:
        for group, indices in ((f"{name}Wall", (0, 2, 3, 4, 5)), (name, (1,))):
            stream.write(f"solid {group}\n")
            for index in indices:
                for triangle in patches[index]:
                    stream.write(" facet normal 0 0 0\n  outer loop\n")
                    for point in triangle:
                        stream.write("   vertex " + " ".join(f"{x:.9g}" for x in point) + "\n")
                    stream.write("  endloop\n endfacet\n")
            stream.write(f"endsolid {group}\n")
    surfaces[name] = ["duct", "(3 3)"]
    flows[name] = [flow, inward]


def mesh_spec(root, surfaces, extent, full, location=None):
    geometry, refinements = [], []
    for name, (kind, level) in surfaces.items():
        regions = ""
        local_regions = ""
        if kind == "duct":
            regions = f"regions {{ {name} {{name {name};}} {name}Wall {{name {name}Wall;}} }}"
            local_regions = (f"regions {{ {name} {{level {level}; patchInfo {{type patch;}}}} "
                             f"{name}Wall {{level {level}; patchInfo {{type wall;}}}} }}")
        geometry.append(f'"{name}.stl" {{type triSurfaceMesh; name {name}; {regions}}}')
        refinements.append(f"{name} {{level {level}; patchInfo {{type wall;}} {local_regions}}}")
    geometry.append(f"surfaceBand {{type searchableBox; min (-1 -1 {-extent:g}); max (53 35 {extent:g});}}")
    point = location or ("(2 2 -1.3)" if full else "(1 1 -1.31)")
    create_file(root, "system/snappyHexMeshDict", f"""castellatedMesh true;
snap true;
addLayers false;
geometry {{ {" ".join(geometry)} }}
castellatedMeshControls
{{
    maxLocalCells 1600000;
    maxGlobalCells 2500000;
    minRefinementCells 0;
    nCellsBetweenLevels 2;
    features ();
    refinementSurfaces {{ {" ".join(refinements)} }}
    resolveFeatureAngle 35;
    refinementRegions {{surfaceBand {{mode inside; levels ((1e15 1));}}}}
    locationInMesh {point};
    allowFreeStandingZoneFaces true;
}}
snapControls
{{
    nSmoothPatch 4;
    tolerance 2;
    nSolveIter 35;
    nRelaxIter 6;
    nFeatureSnapIter 0;
    implicitFeatureSnap false;
    explicitFeatureSnap false;
}}
addLayersControls
{{
    relativeSizes true;
    layers {{}}
    expansionRatio 1.2;
    finalLayerThickness .35;
    minThickness .10;
    nGrow 0;
    featureAngle 60;
    nRelaxIter 3;
    nSmoothSurfaceNormals 1;
    nSmoothNormals 3;
    nSmoothThickness 10;
    maxFaceThicknessRatio .5;
    maxThicknessToMedialRatio .3;
    minMedianAxisAngle 90;
    nBufferCellsNoExtrude 0;
    nLayerIter 10;
}}
meshQualityControls
{{
    maxNonOrtho 68;
    maxBoundarySkewness 4;
    maxInternalSkewness 4;
    maxConcave 80;
    minVol 1e-13;
    minTetQuality 1e-10;
    minArea -1;
    minTwist .02;
    minDeterminant .001;
    minFaceWeight .02;
    minVolRatio .01;
    minTriangleTwist -1;
    nSmoothScale 4;
    errorReduction .75;
}}
mergeTolerance 1e-6;
""")


def fluid_fields(root, surfaces, flows, inlet, outlet, direction, speed, ramp):
    no_slip = "type noSlip;"
    fixed_flux = "type fixedFluxPressure; value uniform 0;"
    alpha_gradient = "type zeroGradient;"
    entries = {}
    for name in OUTER:
        entries[name] = (no_slip, fixed_flux, alpha_gradient)
    entries["atmosphere"] = (
        "type pressureInletOutletVelocity; value uniform (0 0 0);",
        "type totalPressure; p0 uniform 0; value uniform 0;",
        "type inletOutlet; inletValue uniform 0; value uniform 0;",
    )
    if inlet:
        components = ",".join(str(c*speed) for c in direction)
        velocity = f"""type codedFixedValue;
value uniform (0 0 0);
name aquaInletProfile;
code
#{{
    const scalar t = this->db().time().value();
    const scalar ramp = {ramp:g};
    const scalar gain = ramp > SMALL ? min(t/ramp, scalar(1)) : scalar(1);
    const auto& cf = this->patch().Cf();
    vectorField result(this->size(), vector::zero);
    forAll(result, i)
    {{
        if (cf[i].z() < 0) result[i] = gain*vector({components});
    }}
    operator==(result);
#}};
"""
        alpha = """type codedFixedValue;
value uniform 0;
name aquaInletWater;
code
#{
    const auto& cf = this->patch().Cf();
    scalarField result(this->size(), 0);
    forAll(result, i) result[i] = cf[i].z() < 0 ? 1 : 0;
    operator==(result);
#};
"""
        entries[inlet] = (velocity, fixed_flux, alpha)
        entries[outlet] = ("type pressureInletOutletVelocity; value uniform (0 0 0);",
                           "type fixedValue; value uniform 0;", alpha_gradient)
    for name, (kind, _) in surfaces.items():
        if kind != "duct":
            entries[name] = (no_slip, fixed_flux, alpha_gradient)
            continue
        # snappy may prefix explicit STL region names depending on the distribution.
        entries[f'"({name}|{name}_{name})"'] = (no_slip, fixed_flux, "type fixedValue; value uniform 1;")
        entries[f'"({name}Wall|{name}_{name}Wall)"'] = (no_slip, fixed_flux, alpha_gradient)
        volume, injection = flows[name]
        if volume:
            velocity = (f"type flowRateInletVelocity; volumetricFlowRate constant {volume:g}; value uniform (0 0 0);"
                        if injection else
                        f"type flowRateOutletVelocity; volumetricFlowRate constant {volume:g}; value uniform (0 0 0);")
            entries[f'"({name}|{name}_{name})"'] = (
                velocity, fixed_flux, "type fixedValue; value uniform 1;" if injection else alpha_gradient)
    for index, (name, dim, value, kind) in enumerate((
        ("U", "[0 1 -1 0 0 0 0]", "(0 0 0)", "volVectorField"),
        ("p_rgh", "[1 -1 -2 0 0 0 0]", "0", "volScalarField"),
        ("alpha.water", "[0 0 0 0 0 0 0]", "0", "volScalarField"),
    )):
        patches = "\n".join(f"{key}\n{{\n{value[index]}\n}}" for key, value in entries.items())
        create_file(root, f"0/{name}", f"dimensions {dim};\ninternalField uniform {value};\nboundaryField\n{{\n{patches}\n}}", kind)
    create_file(root, "constant/transportProperties", f"""phases (water air);
water {{transportModel Newtonian; nu 1.004e-6; rho {RHO_WATER};}}
air {{transportModel Newtonian; nu 1.50e-5; rho {RHO_AIR};}}
sigma 0.072;
""")
    create_file(root, "constant/turbulenceProperties", "simulationType laminar;")
    create_file(root, "constant/g", "dimensions [0 1 -2 0 0 0 0];\nvalue (0 0 -9.80665);", "uniformDimensionedVectorField")
    create_file(root, "constant/dynamicMeshDict", "dynamicFvMesh staticFvMesh;")


def settings(root, duration, dt, surfaces, width, length, inlet, outlet, patch_flows):
    sampled = [(width*f, length*.48, z) for f in (.18, .36, .53, .68, .83) for z in (-.45, -.16)]
    funcs = []
    for name in surfaces:
        if name.startswith("hull") and name[-1].isdigit():
            funcs.append(f"""{name}Forces
{{
    type forces; libs (forces);
    writeControl writeTime; patches ({name}); p p; U U; rho rho;
    CofR (0 0 0);
}}""")
    for patch in (inlet, outlet, "atmosphere", *patch_flows):
        if patch:
            funcs.append(f"""flux_{patch}
{{
    type surfaceFieldValue; libs (fieldFunctionObjects);
    writeControl timeStep; writeInterval 1;
    regionType patch; name {patch}; operation sum;
    fields (phi rhoPhi); writeFields false;
}}""")
    create_file(root, "system/controlDict", f"""application interFoam;
startFrom startTime;
startTime 0;
stopAt endTime;
endTime {duration:g};
deltaT {dt:g};
adjustTimeStep true;
maxCo .42;
maxAlphaCo .3;
maxDeltaT {dt:g};
writeControl adjustableRunTime;
writeInterval {min(2.,duration/4):g};
writeFormat ascii;
writePrecision 9;
timePrecision 9;
writeCompression off;
purgeWrite 0;
runTimeModifiable true;
functions
{{
    {" ".join(funcs)}
    gauges
    {{
        type probes; libs (sampling);
        fields (U p_rgh alpha.water);
        probeLocations ({" ".join(map(vec, sampled))});
        writeControl writeTime;
    }}
    waterVolume
    {{
        type volFieldValue; libs (fieldFunctionObjects);
        writeControl timeStep; writeInterval 1;
        regionType all; operation volIntegrate;
        fields (alpha.water); writeFields false;
    }}
}}
""")
    create_file(root, "system/fvSchemes", """ddtSchemes {default Euler;}
gradSchemes {default Gauss linear;}
divSchemes
{
    default none;
    div(rhoPhi,U) Gauss limitedLinearV 1;
    div(phi,alpha) Gauss vanLeer;
    div(phirb,alpha) Gauss interfaceCompression;
    div(((rho*nuEff)*dev2(T(grad(U))))) Gauss linear;
}
laplacianSchemes {default Gauss linear corrected;}
interpolationSchemes {default linear;}
snGradSchemes {default corrected;}
fluxRequired {default no; p_rgh; pcorr; alpha.water;}
""")
    create_file(root, "system/fvSolution", """solvers
{
    "alpha.water.*"
    {
        nAlphaCorr 2;
        nAlphaSubCycles 2;
        cAlpha 1;
        MULESCorr yes;
        nLimiterIter 3;
        solver smoothSolver;
        smoother symGaussSeidel;
        tolerance 1e-8;
        relTol 0;
    }
    "pcorr.*" {solver PCG; preconditioner DIC; tolerance 1e-8; relTol 0;}
    p_rgh {solver PCG; preconditioner DIC; tolerance 1e-7; relTol .03;}
    p_rghFinal {$p_rgh; relTol 0;}
    U {solver smoothSolver; smoother symGaussSeidel; tolerance 1e-8; relTol .02;}
    UFinal {$U; relTol 0;}
}
PIMPLE
{
    momentumPredictor no;
    nOuterCorrectors 1;
    nCorrectors 3;
    nNonOrthogonalCorrectors 1;
    pRefCell 0;
    pRefValue 0;
}
""")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--mesh", choices=("coarse","medium","fine"), default="coarse")
    parser.add_argument("--full", action="store_true")
    parser.add_argument("--speed", type=float, default=.25)
    parser.add_argument("--heading", choices=tuple(HEADINGS), default="following")
    parser.add_argument("--ramp", type=float, default=0.)
    parser.add_argument("--duration", type=float, default=4.)
    parser.add_argument("--dt", type=float, default=.01)
    parser.add_argument("--hulls", type=int, default=1)
    parser.add_argument("--hardware", choices=("clear","pump","baffles"), default="clear")
    parser.add_argument("--collector", action="store_true")
    parser.add_argument("--fixed-flow-l-s", type=float, default=15.)
    parser.add_argument("--jet-flow-l-s", type=float, default=0.)
    args = vars(parser.parse_args())
    output = args.pop("output")
    print(json.dumps(generate(output, **args), indent=2))
