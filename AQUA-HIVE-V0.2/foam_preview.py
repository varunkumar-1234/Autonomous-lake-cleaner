"""Open the water fraction in ParaView and save a replay state and PNG."""
import argparse
from pathlib import Path

from paraview.simple import (ColorBy, GetActiveViewOrCreate, GetAnimationScene,
                             GetColorTransferFunction, GetScalarBar, OpenFOAMReader,
                             Render, SaveScreenshot, SaveState, Show, Slice,
                             _DisableFirstRenderCameraReset)


def preview(path, output, name="fixed-hull-velocity", velocity_max=None):
    _DisableFirstRenderCameraReset()
    output.mkdir(parents=True,exist_ok=True)
    reader=OpenFOAMReader(FileName=str(path.resolve()))
    reader.UpdatePipelineInformation()
    hulls=[region for region in reader.MeshRegions.Available
           if region.rsplit("/",1)[-1] in {"hull0","hull1","hull2"}]
    reader.MeshRegions=["internalMesh"]
    reader.CellArrays=["U","alpha.water","p_rgh"]
    times=list(reader.TimestepValues)
    if not times:
        raise ValueError("OpenFOAM case does not contain saved time steps.")
    view=GetActiveViewOrCreate("RenderView")
    view.ViewSize=[1200,680]
    view.Background=[.07,.105,.15]
    reader.UpdatePipeline(times[-1])
    xmin,xmax,ymin,ymax,zmin,zmax=reader.GetDataInformation().GetBounds()
    cx,cy=(xmin+xmax)/2,(ymin+ymax)/2
    width,height=xmax-xmin,ymax-ymin
    section=Slice(Input=reader)
    section.SliceType="Plane"
    section.SliceType.Origin=[cx,cy,-.14]
    section.SliceType.Normal=[0,0,1]
    section.UpdatePipeline(times[-1])
    representation=Show(section,view)
    ColorBy(representation,("CELLS","U","Magnitude"))
    representation.RescaleTransferFunctionToDataRange(True,False)
    colors=GetColorTransferFunction("U")
    if velocity_max is not None:
        colors.AutomaticRescaleRangeMode="Never"
        colors.RescaleTransferFunction(0,velocity_max)
    representation.SetScalarBarVisibility(view,True)
    legend=GetScalarBar(colors,view)
    legend.Title="Speed (m/s)"
    legend.ComponentTitle=""
    if hulls:
        hull_reader=OpenFOAMReader(FileName=str(path.resolve()))
        hull_reader.MeshRegions=hulls
        hull_reader.UpdatePipeline(times[-1])
        body=Show(hull_reader,view)
        ColorBy(body,None)
        body.DiffuseColor=[.84,.88,.91]
    view.CameraParallelProjection=1
    view.CameraPosition=[cx,cy,zmax+2*max(width,height)]
    view.CameraFocalPoint=[cx,cy,-.14]
    view.CameraViewUp=[0,1,0]
    view.CameraParallelScale=.58*max(height,width*view.ViewSize[1]/view.ViewSize[0])
    GetAnimationScene().UpdateAnimationUsingDataTimeSteps()
    GetAnimationScene().AnimationTime=times[-1]
    view.ViewTime=times[-1]
    Render(view)
    SaveScreenshot(str(output/(name+".png")),view,ImageResolution=[1200,680])
    SaveState(str(output/(name+".pvsm")))
    print(f"ParaView loaded {len(times)} time steps ending at {times[-1]:g} s.")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("case",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("--name",default="fixed-hull-velocity")
    p.add_argument("--velocity-max",type=float)
    args=p.parse_args()
    preview(args.case,args.output,args.name,args.velocity_max)
