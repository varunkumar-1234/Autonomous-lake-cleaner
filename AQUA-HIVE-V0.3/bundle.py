"""Create the independent Windows launch bundle and its reproducibility evidence."""
from __future__ import annotations

import argparse
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZIP_STORED, ZipFile
import os

HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
V01=ROOT/"AQUA-HIVE-V0.1"
V02=ROOT/"AQUA-HIVE-V0.2"
RUNS=HERE/"runs"


def files_under(folder):
    for parent,dirs,names in os.walk(folder):
        dirs[:]=[name for name in dirs if name not in ("__pycache__","dynamicCode","lnInclude")]
        for filename in names:
            item=Path(parent)/filename
            if item.suffix not in (".pyc",".so") and item.is_file():
                yield item


def cfd_records(case):
    for item in files_under(case):
        rel=item.relative_to(case)
        if (
            item.name in ("case.json","exit-status","solver-resources.txt")
            or item.name.startswith("log.")
            or "postProcessing" in rel.parts
            or ("bridge" in rel.parts and item.suffix in (".json",".jsonl",".csv"))
            or ("constant" in rel.parts and item.name=="dynamicMeshDict")
            or ("system" in rel.parts and item.name in ("fvSchemes","fvSolution","setAlphaFieldDict","controlDict"))
        ):
            yield item


def replay_files(cases, time, full=False):
    for case in cases:
        basin=RUNS/case/"result"/"background"
        field=basin/time
        if not (field/"U").is_file():
            continue
        yield basin/"basin.foam"
        for relative in ("0","constant","system"):
            yield from files_under(basin/relative)
        if full:
            yield from files_under(field)
        else:
            selected={"U","p","p_rgh","alpha.water","zoneID","cellTypes","pointDisplacement"}
            yield from (item for item in files_under(field)
                        if item.name in selected or "polyMesh" in item.relative_to(field).parts)
        break


def build(target):
    sources={ROOT/"Run-AQUA-HIVE.cmd",*files_under(V01)}
    for project in (V02,HERE):
        sources.update(item for item in project.iterdir() if item.is_file() and item.suffix in (".py",".md",".json",".sh",".cmd"))
    sources.update(files_under(V02/"foam"))
    sources.update(files_under(V02/"artifacts"/"vessel"))
    sources.update(files_under(V02/"artifacts"/"evidence"))
    sources.update(cfd_records(V02/"artifacts"/"coupled-one-final"))
    for name in ("medium","fine"):
        sources.update(cfd_records(V02/"artifacts"/"study-results-r2"/name))
    for relative in ("hardware-180","fleet-180","fleet-12-layouts","hydraulic-grid","grid-clear","evidence"):
        sources.update(files_under(RUNS/relative))
    for file in RUNS.glob("*.json"):
        sources.add(file)
    moving=RUNS/"moving-loads"/"moving-loads.json"
    if moving.is_file():
        sources.add(moving)
    for case in (RUNS/"moving-loads").glob("*/result"):
        sources.update(cfd_records(case))
    for case in RUNS.glob("diagnostic-*/result"):
        sources.update(cfd_records(case))
    sources.update(replay_files(("diagnostic-volume-startup-retry","diagnostic-volume-extended"),"0.12",full=True))
    sources.update(replay_files(("diagnostic-hardware-pump",),"0.025"))
    sources.update(replay_files(("diagnostic-hardware-baffles-retry","diagnostic-hardware-baffles"),"0.025"))
    for study in ("geometric-fixed","fixed-hull-refined","fixed-extended"):
        for case in (RUNS/study).glob("*/result"):
            sources.update(cfd_records(case))
    target.parent.mkdir(parents=True,exist_ok=True)
    stage=target.with_suffix(".building.zip")
    with ZipFile(stage,"w",ZIP_DEFLATED,compresslevel=3) as release:
        for item in sorted(sources):
            method=ZIP_STORED if item.suffix in (".zip",".npz",".gif",".png") else ZIP_DEFLATED
            release.write(item,item.relative_to(ROOT).as_posix(),compress_type=method)
    with ZipFile(stage) as release:
        if (bad:=release.testzip()) is not None:
            raise RuntimeError(f"Archive CRC failed for {bad}")
        print(f"Verified {len(release.namelist())} entries, {stage.stat().st_size:,} bytes.",flush=True)
    stage.replace(target)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    build(parser.parse_args().output)
