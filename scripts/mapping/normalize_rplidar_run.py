#!/usr/bin/env python3
"""Copy a recorded horizon run while applying a fixed RPLIDAR axis yaw."""
import argparse, shutil
from pathlib import Path
import numpy as np

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--src', required=True); ap.add_argument('--dst', required=True)
    ap.add_argument('--yaw-deg', type=float, default=90.0)
    a=ap.parse_args(); src=Path(a.src); dst=Path(a.dst)
    if dst.exists(): raise SystemExit(f'destination exists: {dst}')
    shutil.copytree(src,dst)
    c,s=np.cos(np.deg2rad(a.yaw_deg)),np.sin(np.deg2rad(a.yaw_deg))
    R=np.array([[c,-s],[s,c]])
    n=0
    for p in sorted((dst/'horizon').glob('*.npz')):
        with np.load(p) as z: d={k:z[k] for k in z.files}
        d['xy']=np.asarray(d['xy'],dtype=np.float64)@R.T
        np.savez_compressed(p,**d); n+=1
    print(f'normalized {n} horizon frames, yaw={a.yaw_deg:+.1f} deg -> {dst}')
if __name__=='__main__': main()
