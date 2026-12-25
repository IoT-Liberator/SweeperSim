#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Summarize a run; usage: summarize_run.py RUN_DIR. Outputs JSON and Markdown.
Missing data remains unavailable.
"""
import argparse, json, math, re, statistics, sys
from pathlib import Path
from run_log import events as run_events, pose, run_summary
from map_fit import analyze

def fields(line):
 return dict(re.findall(r'([A-Za-z_][A-Za-z_0-9]*)=([^\s]+)',line))
def stop_info(pp):
 if len(pp)<2: return None, None
 # A tenth of a millimetre (or of a milliradian) is standing still.
 at=lambda p: [round(v,4) for v in p[1:]]
 i=len(pp)-1
 while i>0 and at(pp[i-1])==at(pp[-1]): i-=1
 if i==0 or pp[-1][0]-pp[i][0]<60: return None, None
 return pp[i][0], {'x_m':pp[i][1], 'y_m':pp[i][2], 'yaw_rad':pp[i][3]}

def main(run, output_dir=None, fit_until=450, pose_lag="auto"):
 run=Path(run); output_dir=Path(output_dir) if output_dir else run; output_dir.mkdir(parents=True, exist_ok=True); pp=[]; events={}; reset=0; last={}
 for e in run_events(run/'run.ndjson','truth','fault','log','console'):
  if e['type']=='truth': pp.append(pose(e))
  elif e['type']=='fault': reset+=e['kind'].endswith('_reset')
  elif e['type']=='console':
   if e['channel']=='ap.uart0.tx': events['uart0_lines']=events.get('uart0_lines',0)+1
  elif e['text'].startswith(('LIDAR_FINAL ', 'UART2 ', 'CLOCK ')): last[e['text'].split()[0]]=e['text']
 closing=run_summary(run/'run.ndjson'); counters=(closing.get('run') or {}).get('counters',{})
 totals={k:closing.get(k) for k in ('virtual_s','wall_s','real_time_ratio')}
 sync={k.removeprefix('sync.'):v for k,v in counters.items() if k.startswith('sync.')}
 distance=sum(math.hypot(b[1]-a[1],b[2]-a[2]) for a,b in zip(pp,pp[1:]))
 stopped_at, stopped_pose=stop_info(pp)
 events.update({'mcu_resets':reset if 'UART2' in last else None,'distance_m':distance if pp else None,'final_lines':last, 'uart2':fields(last.get('UART2','')), 'lidar':fields(last.get('LIDAR_FINAL','')), 'sync':sync, 'uart0_byte_total':None, 'uart1_byte_total':None})
 samples=[]
 if (run/'process.csv').exists():
  for line in (run/'process.csv').read_text().splitlines()[1:]:
   try:
    t,cpu,rss=map(float,line.split()); samples.append({'unix_time':t,'cpu_percent':cpu,'rss_kib':rss})
   except ValueError: pass
 try: slam=analyze(run,(run/'scene.path').read_text().strip(),fit_until,pose_lag)
 except (ValueError,OSError,IndexError) as e: slam={'error':str(e),'series':[]}
 result={'stopped_at_s':stopped_at,'stopped_pose':stopped_pose,'totals':totals,'counters':counters,'events':events,'process_samples':samples,'slam':slam}
 (output_dir/'metrics.json').write_text(json.dumps(result,indent=2)+'\n')
 (output_dir/'slam.json').write_text(json.dumps(slam,indent=2)+'\n')
 with (output_dir/'summary.md').open('w') as f:
  f.write('# Run metrics\n\n## Whole run\n\n```json\n'+json.dumps({**totals,'counters':counters},indent=2)+'\n```\n')
  f.write('\n## Events and process\n\n```json\n'+json.dumps(events,indent=2)+'\n```\n\n')
  f.write(f'Process samples: {len(samples)}; CPU mean: {statistics.mean(s["cpu_percent"] for s in samples) if samples else "unavailable"}; RSS peak KiB: {max((s["rss_kib"] for s in samples),default="unavailable")}. Full time series in metrics.json.\n\n')
  f.write('UART0 and UART1 byte totals are not reported by this log; UART0 line count is not a byte total. The sync figures are counted only in parallel mode.\n\n')
  f.write('## Stopped run\n\n```json\n'+json.dumps({'stopped_at_s':stopped_at,'stopped_pose':stopped_pose},indent=2)+'\n```\n\n')
  both=any('wall_agreement_grid_percent' in x for x in slam['series'])
  if both: truth_note='Wall truth: `'+json.dumps(slam.get('wall_truth'))+'`. Wall agreement % is against that truth; Grid agreement % is against the scene grid (walls only).\n\n'
  else: truth_note='Wall truth: `'+json.dumps(slam.get('wall_truth'))+'`.\n\n'
  f.write('## SLAM\n\n'+truth_note+'Calibration: `'+json.dumps(slam.get('calibration',slam.get('error')))+'`\n\n| Time (s) | Wall agreement % |'+(' Grid agreement % |' if both else '')+' Position error m | Heading error deg | Lag position error m | Lag heading error deg | Best agreement % | Rotation drift deg | Translation drift m |\n|---:|---:|'+('---:|' if both else '')+'---:|---:|---:|---:|---:|---:|---:|\n')
  for x in slam['series']:
   best=x.get('best_transform') or {}
   cols=(x['time_s'],x['wall_agreement_percent'])+((x['wall_agreement_grid_percent'],) if both else ())+(x['position_error_m'],x['heading_error_deg'],x['lag_position_error_m'],x['lag_heading_error_deg'],best.get('wall_agreement_percent'),best.get('rotation_from_fit_deg'),best.get('translation_from_fit_m'))
   f.write('| '+' | '.join(str(v) for v in cols)+' |\n')
if __name__=='__main__':
 parser=argparse.ArgumentParser(); parser.add_argument('run'); parser.add_argument('--output-dir'); parser.add_argument('--fit-until',type=float,default=450); parser.add_argument('--pose-lag',default='auto')
 args=parser.parse_args(); main(args.run,args.output_dir,args.fit_until,args.pose_lag)
