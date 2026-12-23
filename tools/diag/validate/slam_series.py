#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Offline SLAM pose-fit diagnostics and bounded wall registration."""
import argparse
import json
import math
import sys
from pathlib import Path
from map_log import GRID, CELL_MM, WALL, poses, pose_at, shared_map_info, scene
from truth_slice import scene_truth


def register(points, near, cell, angle, ox, oy):
    """Coarse search around fit, then refine; deterministic sample then all walls.

    Search fit +/- 30 degrees (5 degree steps), +/- 1.5 m per axis
    (0.3 m steps), using at most 250 evenly indexed wall cells. Refine the
    best 4 candidates at +/- 5 degrees / 1 degree and +/- 0.3 m / 0.1 m,
    then the best 4 at +/- 1 degree / 0.5 degree and +/- 0.1 m / 0.05 m.
    The final candidates and the original fit are scored using all wall cells.
    This is a bounded heuristic, not a global rigid-registration optimum.
    """
    if not points:
        return None
    sample = points if len(points) <= 250 else [points[i * len(points) // 250] for i in range(250)]
    def score(a, x, y, pts):
        c, s = math.cos(a), math.sin(a)
        return sum((math.floor((x+c*px-s*py)/cell), math.floor((y+s*px+c*py)/cell)) in near for px, py in pts)
    def stage(seeds, da, na, dt, nt):
        candidates = []
        for a, x, y in seeds:
            for i in range(-na, na+1):
                aa = a + math.radians(i*da)
                for j in range(-nt, nt+1):
                    for k in range(-nt, nt+1):
                        xx, yy = x+j*dt, y+k*dt
                        candidates.append((score(aa,xx,yy,sample), aa,xx,yy))
        candidates.sort(key=lambda v: (-v[0], abs(v[1]-angle), (v[2]-ox)**2+(v[3]-oy)**2, v[1],v[2],v[3]))
        return [(a,x,y) for _,a,x,y in candidates[:4]]
    seeds = stage([(angle,ox,oy)], 5, 6, .3, 5)
    seeds = stage(seeds, 1, 5, .1, 3)
    seeds = stage(seeds, .5, 2, .05, 2)
    candidates = [(angle,ox,oy)] + seeds
    scored = [(score(a,x,y,points),a,x,y) for a,x,y in candidates]
    hit,a,x,y = max(scored, key=lambda v: (v[0], -abs(v[1]-angle), -((v[2]-ox)**2+(v[3]-oy)**2)))
    return {'wall_agreement_percent': 100*hit/len(points), 'rotation_deg':math.degrees(a),
            'translation_m':[x,y], 'rotation_from_fit_deg':math.degrees(math.atan2(math.sin(a-angle),math.cos(a-angle))),
            'translation_from_fit_m':math.hypot(x-ox,y-oy)}


def analyze(run, scene_path, fit_until=450, pose_lag="auto", truth_cache=None):
    """Wall agreement is scored against the scene's grid, or, when the scene
    names a mesh, against the mesh sliced at the scanner's height
    (truth_slice.py); `wall_truth` in the result says which. With a mesh the
    grid-based percentage stays in each row as wall_agreement_grid_percent.
    The pose calibration and the position/heading errors do not use the wall
    truth; the best_transform search does (it maximises agreement with it)."""
    run = Path(run); truth = poses(run / 'run.log'); sc = scene(scene_path)
    wt = scene_truth(sc, scene_path, truth_cache)
    print('wall truth:', json.dumps(wt['info']), file=sys.stderr)
    dumps = []
    for grid in sorted((run / 'maps').glob('GridMap-*.bin')):
        t = float(grid.stem.split('-')[-1]); infofile = grid.with_name('SharedMapInfo-' + grid.name.split('-', 1)[1])
        if not infofile.exists() or not truth: continue
        if t < truth[0][0]:
            if truth[0][0]-t >= .5: continue
            gt = truth[0]
        elif t > truth[-1][0]:
            if t-truth[-1][0] >= .5: continue
            gt = truth[-1]
        else: gt = pose_at(truth,t)
        dumps.append((t, grid, shared_map_info(infofile.read_bytes()), gt))
    fit = [d for d in dumps if d[0] <= fit_until and d[2]['valid'] and len(d[2]['path']) >= 5]
    if len(fit) < 2: return {'error': 'Insufficient valid early map poses for calibration', 'series': []}
    def truth_at(t):
        # Preserve the existing sub-half-second endpoint handling.
        if t < truth[0][0]:
            return truth[0] if truth[0][0] - t < .5 else None
        if t > truth[-1][0]:
            return truth[-1] if t - truth[-1][0] < .5 else None
        return pose_at(truth, t)

    def fit_at(lag):
        paired = [(d, truth_at(d[0] - lag)) for d in fit]
        if any(gt is None for _, gt in paired):
            raise ValueError(f'No truth pose for calibration at lag {lag:g} s')
        xs = [d[2]['x']/1000 for d, gt in paired]; ys = [d[2]['y']/1000 for d, gt in paired]
        us = [gt[1] for d, gt in paired]; vs = [gt[2] for d, gt in paired]
        mx,my,mu,mv = (sum(a)/len(a) for a in (xs,ys,us,vs))
        cross = sum((x-mx)*(v-mv)-(y-my)*(u-mu) for x,y,u,v in zip(xs,ys,us,vs))
        dot = sum((x-mx)*(u-mu)+(y-my)*(v-mv) for x,y,u,v in zip(xs,ys,us,vs))
        if math.hypot(cross,dot) < 1e-12: raise ValueError('Degenerate calibration path')
        angle=math.atan2(cross,dot); c,s=math.cos(angle),math.sin(angle)
        ox,oy=mu-c*mx+s*my,mv-s*mx-c*my
        residuals=[{'time_s':d[0], 'residual_m':math.hypot(ox+c*x-s*y-u,oy+s*x+c*y-v)} for (d,gt),x,y,u,v in zip(paired,xs,ys,us,vs)]
        a=sum((u-mu)**2 for u in us)/len(us); b=sum((u-mu)*(v-mv) for u,v in zip(us,vs))/len(us); d=sum((v-mv)**2 for v in vs)/len(vs)
        eigen=math.hypot(a-d,2*b)
        spread=[math.sqrt(max(0,(a+d+eigen)/2)), math.sqrt(max(0,(a+d-eigen)/2))]
        rms=math.sqrt(sum(r['residual_m']**2 for r in residuals)/len(residuals))
        return angle,ox,oy,residuals,spread,rms

    curve = []
    if pose_lag == 'auto':
        for i in range(21):
            lag = i / 10
            curve.append({'lag_s': lag, 'rms_residual_m': fit_at(lag)[5]})
        lag = min(curve, key=lambda x: x['rms_residual_m'])['lag_s']
    else:
        lag = float(pose_lag)
        if not math.isfinite(lag): raise ValueError('pose lag must be finite')
    zero = fit_at(0)
    angle,ox,oy,residuals,spread,rms = fit_at(lag)
    c,s=math.cos(angle),math.sin(angle)
    zero_angle,zero_ox,zero_oy = zero[:3]
    zc,zs=math.cos(zero_angle),math.sin(zero_angle)
    def dilate(g):
        walls={(i%sc['width'],i//sc['width']) for i,v in enumerate(g) if v=='#'}
        return {(x+dx,y+dy) for x,y in walls for dx in (-1,0,1) for dy in (-1,0,1)}
    near=dilate(wt['grid'])
    mesh=wt['kind']=='mesh slice'
    near_grid=dilate(sc['grid']) if mesh else near
    result=[]
    for t,grid,info,gt in dumps:
        data=grid.read_bytes()
        if len(data)!=GRID*GRID: continue
        points=[((i%GRID-GRID//2+0.5)*CELL_MM/1000,(i//GRID-GRID//2+0.5)*CELL_MM/1000) for i,v in enumerate(data) if v==WALL]
        count=len(points)
        hit=sum((math.floor((ox+c*x-s*y)/sc['cell']),math.floor((oy+s*x+c*y)/sc['cell'])) in near for x,y in points)
        best=register(points,near,sc['cell'],angle,ox,oy)
        hit_grid=sum((math.floor((ox+c*x-s*y)/sc['cell']),math.floor((oy+s*x+c*y)/sc['cell'])) in near_grid for x,y in points) if mesh else None
        x=info['x']/1000; y=info['y']/1000
        delta=info['angle']+zero_angle-gt[3]; valid=bool(info['valid'])
        lag_gt=truth_at(t-lag)
        lag_delta=info['angle']+angle-lag_gt[3] if lag_gt else None
        result.append({'time_s':t,'wall_cells':count,'wall_agreement_percent':100*hit/count if count else None,
            **({'wall_agreement_grid_percent':100*hit_grid/count if count else None} if mesh else {}),
            'position_error_m':math.hypot(zero_ox+zc*x-zs*y-gt[1],zero_oy+zs*x+zc*y-gt[2]) if valid else None,
            'pose_lag_s':lag, 'lag_position_error_m':math.hypot(ox+c*x-s*y-lag_gt[1],oy+s*x+c*y-lag_gt[2]) if valid and lag_gt else None,
            'lag_heading_error_deg':math.degrees(math.atan2(math.sin(lag_delta),math.cos(lag_delta))) if valid and lag_gt else None,
            'heading_error_deg':math.degrees(math.atan2(math.sin(delta),math.cos(delta))) if valid else None,'pose_valid':valid,
            'truth_time_offset_s':gt[0]-t, 'best_transform':best})
    return {'wall_truth':wt['info'],'calibration':{'first_s':fit[0][0],'last_s':fit[-1][0],'samples':len(fit),'rotation_deg':math.degrees(angle),'translation_m':[ox,oy],
        'pose_lag_s':lag, 'rms_residual_zero_lag_m':zero[5], 'lag_rms_curve':curve,
        'heading_error_definition':'wrapped believed yaw plus fitted rotation minus true yaw; SharedMapInfo little-endian float at offset 8',
        'method':f'least squares on paired dump poses; path count >= 5; through {fit_until:g} s',
        'rms_residual_m':math.sqrt(sum(r['residual_m']**2 for r in residuals)/len(residuals)),
        'max_residual_m':max(r['residual_m'] for r in residuals), 'true_position_principal_stddev_m':spread,'residuals':residuals},
        'wall_search':{'method':'bounded deterministic coarse-to-fine heuristic; sample up to 250 wall cells; final candidates scored on all cells',
        'coarse':'fit +/- 30 degrees in 5 degree steps; translation +/- 1.5 m per axis in 0.3 m steps',
        'refinement':'top 4: +/- 5 degrees in 1 degree steps and +/- 0.3 m in 0.1 m steps; then top 4: +/- 1 degree in 0.5 degree steps and +/- 0.1 m in 0.05 m steps'},'series':result}


def main():
    parser=argparse.ArgumentParser(); parser.add_argument('run'); parser.add_argument('scene',nargs='?'); parser.add_argument('--fit-until',type=float,default=450); parser.add_argument('--pose-lag',default='auto'); parser.add_argument('--output-dir'); parser.add_argument('--truth-cache')
    args=parser.parse_args(); run=Path(args.run); sc=args.scene or (run/'scene.path').read_text().strip()
    out=Path(args.output_dir) if args.output_dir else run; out.mkdir(parents=True,exist_ok=True)
    result=analyze(run,sc,args.fit_until,args.pose_lag,args.truth_cache); (out/'slam.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))
    if 'error' in result: raise SystemExit(1)
if __name__=='__main__': main()
