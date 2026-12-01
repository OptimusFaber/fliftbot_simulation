#!/usr/bin/python3
"""Process each completed BS capture with the common offline benchmark."""
import argparse,subprocess,sys,time
from pathlib import Path

def main():
 p=argparse.ArgumentParser();p.add_argument('--suite',type=Path,required=True);p.add_argument('--wait',action='store_true');a=p.parse_args();script=Path(__file__).with_name('bench.sh')
 from bs_suite import ROUTES
 for route in ROUTES:
  folder=a.suite/route['name'];record=folder/'run.jsonl';meta=folder/'route.json'
  while not (record.exists() and meta.exists() and time.time()-record.stat().st_mtime>2):
   if not a.wait:raise RuntimeError(f'capture not ready: {record}')
   time.sleep(2)
  if (folder/'report/summary.json').exists():continue
  print('COMPARE',route['name'],flush=True)
  with (folder/'compare.log').open('w') as log:subprocess.run([str(script),'compare',str(record),'--output',str(folder/'report')],stdout=log,stderr=subprocess.STDOUT,check=True)
  print('COMPLETE',route['name'],flush=True)
if __name__=='__main__':main()
