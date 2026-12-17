"""Exercise the two recorded failure poses against reproducible AMCL seed errors."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import itertools
import subprocess

from sweep_entry import ROOT,run_case

OUT=ROOT/"Lab9/results/offline-r1-alignment"


def trial(wsl_root,spec):
    side,bias,rep=spec
    if side=="full":
        case="full-align"
        dx=yaw=0
    else:
        case="entry-align"
        dx,yaw=(-24,18) if side=="left" else (24,-18)
    sign=(1 if side=="right" else -1)*bias
    seed=(10*sign,5*bias,4*sign)
    folder=OUT/f"{side}_bias{bias:+d}_r{rep}"
    run_case(wsl_root,dx,yaw,rep,folder=folder,case=case,seed=seed)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sides",nargs="+",choices=["left","right","full"],default=["left","right"])
    parser.add_argument("--bias",type=int,nargs="+",choices=[-1,0,1],default=[0])
    parser.add_argument("--rep",type=int,nargs="+",default=[1])
    parser.add_argument("--workers",type=int,default=2)
    args=parser.parse_args()
    root=subprocess.check_output(["wsl","-d","Ubuntu-26.04","--exec","wslpath","-u",ROOT.as_posix()],text=True).strip()
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        list(pool.map(lambda s:trial(root,s),itertools.product(args.sides,args.bias,args.rep)))
