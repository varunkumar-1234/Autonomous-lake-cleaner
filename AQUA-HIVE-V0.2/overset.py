"""Build independent overset zones for passive 6-DOF WAM-V motion pilots."""
from __future__ import annotations

import argparse
import json
import math
from shutil import copyfile
from pathlib import Path

import cfd
from geometry import hull_faces, properties, stl, transform


def append_before(path, marker, value):
    original = path.read_text(encoding="ascii")
    if original.count(marker) != 1:
        raise RuntimeError(f"Expected one {marker!r} in {path}")
    path.write_text(original.replace(marker, value+marker), encoding="ascii", newline="\n")


def overset(root, fleet, full, speed, heading, duration, step, dt, coupled=False,
            steering_jets=True, hardware="clear", collector=False, ramp=0.):
    if fleet not in (1,3) or (fleet == 3 and not full):
        raise ValueError("Three hulls require the full basin.")
    bg = root / "background"
    manifest = cfd.generate(bg, mesh=step, full=full, speed=speed, heading=heading,
                            duration=duration, dt=dt, hulls=0, hardware=hardware, collector=collector, ramp=ramp)
    append_before(bg / "system/blockMeshDict", "west {type", "oversetBase {type overset; faces ();} ")
    hydro = properties()
    placements = [(14,17), (17,10), (17,24)] if full else [(5,4)]
    depth_pose = (0, 0, -hydro["waterline_at_midships_m"], 0)
    theta = math.atan(hydro["trim_wl_slope"])
    cg = hydro["cg_m"]
    diag = [hydro["inertia_at_cg_kg_m2"][i][i] for i in range(3)]
    motions = []
    field_names = ["oversetBase"]
    topo = []
    zone_fields = []
    for i, (x, y) in enumerate(placements[:fleet]):
        hull, fringe, selection = f"hull{i}", f"over{i}", f"boatCells{i}"
        zone = f"movingZone{i}"
        field_names.append(fringe)
        local = root / ("zone-"+str(i))
        tri = local / "constant" / "triSurface"
        tri.mkdir(parents=True, exist_ok=True)
        pose=(x,y,depth_pose[2],0.)
        stl(tri / (hull+".stl"), hull_faces(pose,pitch=theta))
        low=(x-2.95,y-2.02,-1.41)
        high=(x+2.95,y+2.02,.66)
        lx,ly,lz=low
        hx,hy,hz=high
        points=[(q,r,z) for z in (lz,0,hz) for q,r in ((lx,ly),(hx,ly),(hx,hy),(lx,hy))]
        cells={"coarse":(27,20,12),"medium":(34,24,15),"fine":(44,32,21)}[step]
        nx, ny, nz = cells
        wet = round(nz*.68)
        faces = []
        for name,corners in cfd.CORNERS.items():
            upper = tuple(i+4 for i in corners)
            faces.extend([corners] if name=="bottom" else [upper] if name=="atmosphere" else [corners,upper])
        cfd.create_file(local,"system/blockMeshDict", f"""scale 1;
vertices ({" ".join(map(cfd.vec,points))});
blocks
(
    hex (0 1 2 3 4 5 6 7) {zone} ({nx} {ny} {wet}) simpleGrading (1 1 1)
    hex (4 5 6 7 8 9 10 11) {zone} ({nx} {ny} {nz-wet}) simpleGrading (1 1 1)
);
edges ();
boundary ({fringe} {{ type overset; faces ({" ".join(map(cfd.vec,faces))}); }});
mergePatchPairs ();
""")
        for dictionary in ("fvSchemes","fvSolution"):
            copyfile(bg/"system"/dictionary,local/"system"/dictionary)
        cfd.create_file(local,"system/controlDict","application snappyHexMesh;\nstartTime 0;\nendTime 1;\ndeltaT 1;\nwriteInterval 1;")
        sample = (x+2.211,y+1.711,-.871)
        cfd.mesh_spec(local,{hull:["wall","(1 1)"]},.12,full,location=cfd.vec(sample))
        target = transform((cg[0]*math.cos(theta)+cg[2]*math.sin(theta),cg[1],
                            cg[2]*math.cos(theta)-cg[0]*math.sin(theta)),pose)
        topo.append(f"""{{ name {selection}; type cellSet; action new; source zoneToCell;
        zone {zone}; }}""")
        zone_fields.append(f"""cellToCell {{set {selection}; fieldValues (volScalarFieldValue zoneID {i+1});}}""")
        link = f"""restraints
            {{
                onboard
                {{
                    sixDoFRigidBodyMotionRestraint aquaActuator;
                    id {i};
                    reference {cfd.vec((x,y,depth_pose[2]))};
                }}
            }}""" if coupled else ""
        motions.append(f"""{hull}Motion
        {{
            motionSolverLibs (sixDoFRigidBodyMotion);
            motionSolver sixDoFRigidBodyMotion;
            cellSet {selection};
            patches ({hull});
            innerDistance 100;
            outerDistance 101;
            mass {hydro["mass_kg"]:g};
            centreOfMass {cfd.vec(target)};
            momentOfInertia {cfd.vec(diag)};
            rho rho;
            report on;
            accelerationRelaxation .6;
            accelerationDamping .9;
            solver {{type Newmark;}}
            {link}
        }}""")
    cfd.create_file(bg,"system/topoSetDict","actions (\n"+"\n".join(topo)+"\n);")
    append_before(bg/"system/setFieldsDict", "    boxToCell", "\n".join(zone_fields)+"\n")
    cfd.create_file(bg,"constant/dynamicMeshDict",
                    "dynamicFvMesh dynamicOversetFvMesh;\nsolvers {\n"+"\n".join(motions)+"\n}")
    for field in ("U","p_rgh","alpha.water"):
        value = "(0 0 0)" if field=="U" else "0"
        overset_fields = "\n".join(f"{name} {{type overset; value uniform {value};}}" for name in field_names)
        hull_values = dict(U="type movingWallVelocity; value uniform (0 0 0);",
                           p_rgh="type fixedFluxPressure; value uniform 0;",
                           **{"alpha.water":"type zeroGradient;"})
        bow = "\n".join(f"hull{i} {{{hull_values[field]}}}" for i in range(fleet))
        append_before(bg/"0"/field, "west\n{", overset_fields+"\n"+bow+"\n")
    globs = "\n".join(f"{name} {{type overset; value uniform 0;}}" for name in field_names)
    cfd.create_file(bg,"0/zoneID", "dimensions [0 0 0 0 0 0 0];\ninternalField uniform 0;\n"
                    'boundaryField {\n'+globs+'\n".*" {type zeroGradient;}\n}',"volScalarField")
    displacement = "\n".join(f"hull{i} {{type calculated; value uniform (0 0 0);}}" for i in range(fleet))
    overset_point = "\n".join(f"{name} {{patchType overset; type zeroGradient;}}" for name in field_names)
    cfd.create_file(bg,"0/pointDisplacement","dimensions [0 1 0 0 0 0 0];\ninternalField uniform (0 0 0);\n"
                    'boundaryField {\n'+overset_point+'\n'+displacement+
                    '\n".*" {type fixedValue; value uniform (0 0 0);}\n}',"pointVectorField")
    v = bg/"system"/"fvSolution"
    original = v.read_text(encoding="ascii").replace("solver PCG; preconditioner DIC;",
                                                      "solver PBiCGStab; preconditioner DILU;")
    original = original.replace("nCorrectors 3;","nCorrectors 2;").replace(
        "nNonOrthogonalCorrectors 1;","nNonOrthogonalCorrectors 0;\n    oversetAdjustPhi no;")
    v.write_text(original,encoding="ascii",newline="\n")
    schemes=bg/"system"/"fvSchemes"
    schemes.write_text(schemes.read_text(encoding="ascii").replace(
        "Gauss limitedLinearV 1","Gauss upwind"),encoding="ascii",newline="\n")
    with schemes.open("a",encoding="ascii",newline="\n") as stream:
        stream.write("\noversetInterpolation {method inverseDistance;}\n"
                     "oversetInterpolationSuppressed {grad(p_rgh); surfaceIntegrate(phiHbyA);}\n")
    ctrl=(bg/"system"/"controlDict")
    ctrl.write_text(ctrl.read_text(encoding="ascii").replace("application interFoam;",
        "application overInterDyMFoam;"),encoding="ascii",newline="\n")
    if coupled:
        with ctrl.open("a",encoding="ascii",newline="\n") as f:
            f.write('\nlibs ("libaquaActuation.so");\n')
        momentum_source(bg,fleet)
    manifest.update(coupled=coupled,steering_jets=steering_jets,placements_m=placements[:fleet],
                    scope=("OpenFOAM/particle controller coupled pilot with overset hulls" if coupled else
                           "Pressure/shear driven passive rigid hulls with overset meshes"),
                    solver="OpenCFD v2606 overInterDyMFoam",hulls=fleet,
                    inertia_model="diagonal approximation to assembled inertia tensor",
                    overset_zones=fleet, hydrostatics=hydro)
    (root/"case.json").write_text(json.dumps(manifest,indent=2)+"\n",encoding="utf-8")
    return manifest

def momentum_source(root, fleet):
    # Integrated force per fluid cell. The sign is the OpenFOAM fvMatrix
    # right-hand-side source convention for fvOptions(rho,U).
    data=str(fleet)
    source="""aquaForcing
{
    type vectorCodedSource;
    selectionMode all;
    fields (U);
    name aquaForcingSource;
    codeInclude
    #{
        #include <fstream>
    #};
    codeCorrect #{ #};
    codeAddSup #{ #};
    codeConstrain #{ #};
    codeAddSupRho
    #{
        const fvMesh& grid = mesh();
        for (label i = 0; i < FLEET_SIZE; ++i)
        {
            const fileName name(grid.time().path()/"bridge"/("water"+Foam::name(i)));
            std::ifstream input(name.c_str());
            scalar x,y,z,fx,fy,fz;
            while (input >> x >> y >> z >> fx >> fy >> fz)
            {
                const label cell = grid.findCell(point(x,y,z));
                if (cell < 0) continue;
                const auto& water = grid.lookupObject<volScalarField>("alpha.water");
                const auto& neighbors = grid.cellCells()[cell];
                scalar weights = water[cell];
                for (const label c : neighbors) weights += water[c];
                if (weights <= SMALL) continue;
                const vector force(fx,fy,fz);
                eqn.source()[cell] -= water[cell]*force/weights;
                for (const label c : neighbors)
                {
                    eqn.source()[c] -= water[c]*force/weights;
                }
            }
        }
    #};
}
"""
    cfd.create_file(root,"constant/fvOptions",source.replace("FLEET_SIZE",data))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("output",type=Path)
    p.add_argument("--fleet",choices=(1,3),type=int,default=1)
    p.add_argument("--full",action="store_true")
    p.add_argument("--speed",type=float,default=.10)
    p.add_argument("--heading",choices=tuple(cfd.HEADINGS),default="following")
    p.add_argument("--duration",type=float,default=.75)
    p.add_argument("--mesh",dest="step",choices=("coarse","medium","fine"),default="coarse")
    p.add_argument("--dt",type=float,default=.005)
    p.add_argument("--coupled",action="store_true")
    p.add_argument("--jets-off",dest="steering_jets",action="store_false")
    p.add_argument("--hardware",choices=("clear","pump","baffles"),default="clear")
    p.add_argument("--collector",action="store_true")
    p.add_argument("--ramp",type=float,default=0.)
    settings=vars(p.parse_args())
    output=settings.pop("output")
    print(json.dumps(overset(output,**settings),indent=2))
