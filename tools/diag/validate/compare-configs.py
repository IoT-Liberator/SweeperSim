#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Compare two measured run directories; usage: compare-configs.py DIR_A DIR_B.
CORE/CPU/SYNC are host-timing lines; MAP host_us is normalized. Does not claim
behavioral equivalence from matching summaries alone.
"""
import itertools,json,re,sys
from pathlib import Path

def lines(path):
 with path.open(errors='replace') as f:
  for n,line in enumerate(f,1):
   if line.startswith(('CORE ','CPU ','SYNC ')): continue
   if line.startswith('MAP '): line=re.sub(r' host_us=\d+',' host_us=<host>',line)
   yield n,line.rstrip('\n')
def main(a,b):
 a,b=Path(a),Path(b); ma=json.loads((a/'metrics.json').read_text()); mb=json.loads((b/'metrics.json').read_text())
 first=None
 for x,y in itertools.zip_longest(lines(a/'run.log'),lines(b/'run.log')):
  if x is None or y is None or x[1]!=y[1]: first=(x,y); break
 print('First non-wall-clock difference:',first if first else 'none')
 print('\nInterval s | A speed | B speed | B/A')
 ia={x['start_s']:x for x in ma['intervals']}; ib={x['start_s']:x for x in mb['intervals']}
 for t in sorted(ia.keys() & ib.keys()):
  x,y=ia[t]['speed'],ib[t]['speed']; print(f'{t}-{t+30} | {x:.4f} | {y:.4f} | {y/x:.4f}')
 print('\nEvent totals A / B:\n',json.dumps([ma['events'],mb['events']],indent=2))
 sa={x['time_s']:x for x in ma['slam']['series']}; sb={x['time_s']:x for x in mb['slam']['series']}
 print('\nSLAM time | A (wall %, position m, heading deg) | B (wall %, position m, heading deg)')
 for t in sorted(sa.keys() | sb.keys()):
  def display(d): return tuple(d.get(k) for k in ('wall_agreement_percent','position_error_m','heading_error_deg')) if d else None
  print(t,display(sa.get(t)),display(sb.get(t)))
 print('\nVerdict:', 'Incomplete data; equivalence is not established.' if not ma['intervals'] or not mb['intervals'] else ('Non-wall-clock output differs.' if first else 'No non-wall-clock differences found in available output.'), 'Speed and SLAM require interpreting the table and completeness of each run.')
if __name__=='__main__':
 if len(sys.argv)!=3: sys.exit('usage: compare-configs.py DIR_A DIR_B')
 main(*sys.argv[1:])
