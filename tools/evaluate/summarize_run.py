#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Summarize a run; usage: summarize_run.py RUN_DIR. Outputs JSON and Markdown.
CORE counters are interpolated at 30 s virtual boundaries; idle/busy are
cumulative guest accounting, not host CPU. Missing data remains unavailable.
"""
import argparse, bisect, json, math, re, statistics, sys
from pathlib import Path
from run_log import poses
from map_fit import analyze

def fields(line):
 return dict(re.findall(r'([A-Za-z_][A-Za-z_0-9]*)=([^\s]+)',line))
def interpolate(rows,t,key):
 times=[x['virtual'] for x in rows]; n=bisect.bisect_left(times,t)
 if n<len(rows) and times[n]==t: return rows[n].get(key)
 if n==0 or n==len(rows): return None
 a,b=rows[n-1],rows[n]
 if key not in a or key not in b or b['virtual']==a['virtual']: return None
 return a[key]+(b[key]-a[key])*(t-a['virtual'])/(b['virtual']-a['virtual'])
def stop_info(pp):
 if len(pp)<2: return None, None
 i=len(pp)-1
 while i>0 and pp[i-1][1:]==pp[-1][1:]: i-=1
 if i==0 or pp[-1][0]-pp[i][0]<60: return None, None
 return pp[i][0], {'x_m':pp[i][1], 'y_m':pp[i][2], 'yaw_rad':pp[i][3]}

def held_bumpers(run):
 # A channel 9 event is the complete current switch mask, not an episode.
 pattern=re.compile(r'\[(\d+),9,(\d+),\d+\]')
 mask=0; starts={}; traced=False
 with (run/'run.log').open(errors='replace') as f:
  for line in f:
   if not line.startswith('MCU_EVENTS ['): continue
   traced=True
   for match in pattern.finditer(line):
    tick, new=map(int,match.groups())
    for bit,name in enumerate(('left','right')):
     if new & (1<<bit) and not mask & (1<<bit): starts[name]=tick/72e6
     if mask & (1<<bit) and not new & (1<<bit): starts.pop(name,None)
    mask=new
 if traced:
  return {'known':True, 'source':'run.log MCU_EVENTS', 'pressed_never_released':[{'switch':k,'trace_time_s':v} for k,v in starts.items()]}
 path=run/'mcu-events.json'
 if path.exists():
  data=json.loads(path.read_text()); episodes=data.get('bumper_presses')
  if isinstance(episodes,list):
   held=[p for p in episodes if p.get('duration_s') is None]
   # Aggregated episodes do not identify individual transitions when switches overlap.
   if any(len(p.get('switches',[])) != 1 for p in held):
    return {'known':False, 'source':'mcu-events.json', 'pressed_never_released':None}
   return {'known':True, 'source':'mcu-events.json', 'pressed_never_released':[{'switch':p['switches'][0],'trace_time_s':p['time_s']} for p in held]}
 return {'known':False, 'source':None, 'pressed_never_released':None}

def main(run, output_dir=None, fit_until=450, pose_lag="auto"):
 run=Path(run); output_dir=Path(output_dir) if output_dir else run; output_dir.mkdir(parents=True, exist_ok=True); rows=[]; events={}; reset=0; last={}
 with (run/'run.log').open(errors='replace') as f:
  for line in f:
   if line.startswith('CORE '):
    d=fields(line)
    try: rows.append({k:float(d[k]) for k in ('virtual','wall','idle','busy','sync_gap_us')})
    except (ValueError,KeyError): pass
   elif line.startswith('MCU_RESET'): reset+=1
   elif line.startswith(('LIDAR_FINAL ', 'UART2 ', 'SYNC ', 'CPU ', 'CLOCK ')): last[line.split()[0]]=line.strip()
   elif line.startswith('UART0 '): events['uart0_lines']=events.get('uart0_lines',0)+1
 rows.sort(key=lambda r:r['virtual']); intervals=[]
 for start in range(0,900,30):
  vals={k:(interpolate(rows,start,k),interpolate(rows,start+30,k)) for k in ('wall','busy','idle')}
  if any(a is None or b is None for a,b in vals.values()): continue
  elapsed=vals['wall'][1]-vals['wall'][0]
  intervals.append({'start_s':start,'end_s':start+30,'speed':30/elapsed if elapsed>0 else None,'wall_s':elapsed,'guest_busy_s':vals['busy'][1]-vals['busy'][0],'guest_idle_s':vals['idle'][1]-vals['idle'][0]})
 try:
  pp=poses(run/'run.log'); distance=sum(math.hypot(b[1]-a[1],b[2]-a[2]) for a,b in zip(pp,pp[1:]))
 except ValueError as exc: pp=[]; distance=None; events['pose_error']=str(exc)
 stopped_at, stopped_pose=stop_info(pp); bumpers=held_bumpers(run)
 events.update({'mcu_reset_lines':reset if 'UART2' in last else None,'distance_m':distance if pp else None,'final_lines':last, 'uart2':fields(last.get('UART2','')), 'lidar':fields(last.get('LIDAR_FINAL','')), 'sync':fields(last.get('SYNC','')), 'uart0_byte_total':None, 'uart1_byte_total':None})
 samples=[]
 if (run/'process.csv').exists():
  for line in (run/'process.csv').read_text().splitlines()[1:]:
   try:
    t,cpu,rss=map(float,line.split()); samples.append({'unix_time':t,'cpu_percent':cpu,'rss_kib':rss})
   except ValueError: pass
 try: slam=analyze(run,(run/'scene.path').read_text().strip(),fit_until,pose_lag)
 except (ValueError,OSError,IndexError) as e: slam={'error':str(e),'series':[]}
 speeds=[x['speed'] for x in intervals if x['speed'] is not None]
 trend=None
 if len(speeds)>=2:
  n=len(speeds); mean=(n-1)/2; trend=sum((i-mean)*(v-statistics.mean(speeds)) for i,v in enumerate(speeds))/sum((i-mean)**2 for i in range(n))
 result={'stopped_at_s':stopped_at,'stopped_pose':stopped_pose,'bumper_at_end':bumpers,'intervals':intervals,'speed_trend_per_interval':trend,'events':events,'process_samples':samples,'slam':slam}
 (output_dir/'metrics.json').write_text(json.dumps(result,indent=2)+'\n')
 (output_dir/'slam.json').write_text(json.dumps(slam,indent=2)+'\n')
 with (output_dir/'summary.md').open('w') as f:
  f.write('# Run metrics\n\nSpeed trend (linear slope per 30 s interval): '+str(trend)+'\n\n| Virtual interval (s) | Speed × | Guest busy (s) | Guest idle (s) |\n|---|---:|---:|---:|\n')
  for x in intervals: f.write(f"| {x['start_s']}–{x['end_s']} | {x['speed']:.4f} | {x['guest_busy_s']:.3f} | {x['guest_idle_s']:.3f} |\n")
  f.write('\n## Events and process\n\n```json\n'+json.dumps(events,indent=2)+'\n```\n\n')
  f.write(f'Process samples: {len(samples)}; CPU mean: {statistics.mean(s["cpu_percent"] for s in samples) if samples else "unavailable"}; RSS peak KiB: {max((s["rss_kib"] for s in samples),default="unavailable")}. Full time series in metrics.json.\n\n')
  f.write('UART0 and UART1 byte totals are not reported by this log; UART0 line count is not a byte total. SYNC is emitted only in parallel mode.\n\n')
  f.write('## Stopped run and bumper state\n\n```json\n'+json.dumps({'stopped_at_s':stopped_at,'stopped_pose':stopped_pose,'bumper_at_end':bumpers},indent=2)+'\n```\n\n')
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
