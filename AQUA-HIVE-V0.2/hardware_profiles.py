"""Sample identical water lines through the three fixed-hardware CFD startups."""
import csv
from pathlib import Path

from paraview import servermanager
from paraview.simple import OpenFOAMReader, PlotOverLine

ROOT=Path(__file__).resolve().parent


def profile(root, name, y, depth):
    reader=OpenFOAMReader(FileName=str((root/name/"basin.foam").resolve()))
    reader.UpdatePipelineInformation()
    reader.MeshRegions=["internalMesh"]
    reader.CellArrays=["U","p_rgh","alpha.water"]
    timestamp=reader.TimestepValues[-1]
    line=PlotOverLine(Input=reader)
    line.Point1, line.Point2=(34,y,depth),(49,y,depth)
    line.SamplingPattern="Sample Uniformly"
    line.Resolution=60
    line.UpdatePipeline(timestamp)
    sample=servermanager.Fetch(line)
    fields=sample.GetPointData()
    water=fields.GetArray("alpha.water")
    velocity=fields.GetArray("U")
    pressure=fields.GetArray("p_rgh")
    mask=fields.GetArray("vtkValidPointMask")
    for i in range(sample.GetNumberOfPoints()):
        valid=int(mask.GetTuple1(i)) if mask else 1
        fraction=water.GetTuple1(i) if valid else None
        if fraction is not None and fraction>.5:
            yield (name,timestamp,*sample.GetPoint(i),valid,fraction,*velocity.GetTuple3(i),pressure.GetTuple1(i))
        else:
            yield (name,timestamp,*sample.GetPoint(i),0,fraction,None,None,None,None)


def main():
    root=ROOT/"artifacts"/"hardware-smoke"
    output=ROOT/"artifacts"/"evidence"/"hardware-cfd-startup-profiles.csv"
    with output.open("w",newline="",encoding="utf-8") as stream:
        writer=csv.writer(stream)
        writer.writerow(("case","time_s","x_m","y_m","z_m","water_sample_valid","alpha_water",
                         "u_m_s","v_m_s","w_m_s","reduced_pressure_pa"))
        for name in ("clear","pump","baffles"):
            for y in (10,12,17,22,24):
                writer.writerows(profile(root,name,y,-.25))
    print(output)


if __name__=="__main__":
    main()
