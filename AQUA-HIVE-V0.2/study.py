"""Create matched fixed-geometry CFD inputs and run L1 integration checks."""
import argparse
from pathlib import Path

import cfd
from basin import run

FIXED = {
    "coarse": {"mesh":"coarse"},
    "medium": {"mesh":"medium"},
    "fine": {"mesh":"fine"},
    "half-step": {"mesh":"coarse","dt":.005},
    "water-only": {"hulls":0},
    "three-clear": {"full":True,"hulls":3,"heading":"cross","collector":True,"duration":1.},
    "three-pump": {"full":True,"hulls":3,"heading":"cross","collector":True,"hardware":"pump","duration":1.},
    "three-baffles": {"full":True,"hulls":3,"heading":"cross","collector":True,"hardware":"baffles","duration":1.},
}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    parser.add_argument("--integration", action="store_true")
    parser.add_argument("--only", nargs="+", choices=tuple(FIXED))
    args=parser.parse_args()
    if args.integration:
        baseline={"scenario":"S01","fleet":3,"seed":41001,"speed":.25,"heading":"cross",
                  "ramp":15.,"hardware":"clear","pump":0.,"feedback":False,"jets":True,
                  "particles":36,"duration":180}
        for name, settings in (
            ("one", {"fleet":1}),
            ("three-jets-off", {"jets":False}),
            ("three-jets-on", {}),
            ("three-pump-manual", {"hardware":"pump","pump":.015}),
            ("three-pump-feedback", {"hardware":"pump","pump":.020,"feedback":True}),
            ("three-baffles", {"hardware":"baffles"}),
        ):
            result=run({**baseline,**settings},args.output/name)
            print(name,result["counts"],flush=True)
    else:
        for name in args.only or FIXED:
            cfd.generate(args.output/name,**FIXED[name])
            print(name,flush=True)


if __name__=="__main__":
    main()
