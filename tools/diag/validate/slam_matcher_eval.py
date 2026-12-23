#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Offline scoring. Simulator knowledge stays here, outside replay and the matcher.

Fix the rigid frame once from the first truth sample and uncorrected odometry
interpolated at that same AP tick. At each recorded LDS delivery (one T row),
take the latest valid, fresh pose already published. Primary error compares
that pose with truth interpolated at its own pose_tick, with wrapped heading.
Coverage and 60 s windows still use delivery time. The optional legacy
diagnostic instead compares with truth at the LDS delivery tick.
"""
import argparse
from bisect import bisect_right
from collections import Counter
import csv
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from map_log import GRID, CELL_MM, FREE, WALL, scene
from slam_series import analyze, register

HZ = 24_000_000


def wrap(angle):
    return (angle + math.pi) % math.tau - math.pi


def read_record(path):
    header = {}
    motion, truth, packets = [], [], []
    last_yaw = 0.0
    yaw = 0.0
    with path.open() as stream:
        for line in stream:
            fields = line.split()
            if not fields:
                continue
            kind = fields[0]
            if kind == "H":
                header.update(f.split("=", 1) for f in fields[1:])
            if kind == "M":
                motion.append(tuple(float(fields[i]) for i in (1, 21, 9, 16, 17, 11, 12, 13, 14)))
            if kind == "T":
                tick, x, y, raw = map(float, fields[1:])
                yaw = yaw + wrap(raw-last_yaw) if truth else raw
                truth.append((tick, x, y, yaw))
                last_yaw = raw
            if kind == "L":
                packets.append(tuple(int(fields[i]) for i in (1, 3, 5, 21, 22, 23, 24)))
    return header, motion, truth, packets


class PoseSeries:
    """Linear interpolation at a requested AP tick, with clamped endpoints."""
    def __init__(self, rows):
        self.ticks = [row[0] for row in rows]
        self.value = [tuple(row[1:4]) for row in rows]

    def at(self, tick):
        right = bisect_right(self.ticks, tick)
        if right == 0:
            return self.value[0]
        if right == len(self.ticks):
            return self.value[-1]
        left = right - 1
        elapsed = tick - self.ticks[left]
        interval = self.ticks[right] - self.ticks[left]
        return tuple(a + (b-a)/interval*elapsed for a,b in zip(self.value[left], self.value[right]))

    def position_fit(self, scored, lag):
        """Squared position residuals only, for the fixed-frame lag search."""
        total = 0.0
        ticks, values = self.ticks, self.value
        count = len(ticks)
        for tick, (x, y, _) in scored:
            target = tick-lag
            i = bisect_right(ticks, target)-1
            if i < 0:
                u, v, _ = values[0]
            elif i+1 == count:
                u, v, _ = values[-1]
            else:
                u, v, _ = values[i]
                a, b, _ = values[i+1]
                f = (target-ticks[i])/(ticks[i+1]-ticks[i])
                u += f*(a-u)
                v += f*(b-v)
            total += (x-u)**2+(y-v)**2
        return total


def apply(pose, point):
    x, y, yaw = pose
    a, b = point
    c, s = math.cos(yaw), math.sin(yaw)
    return x+c*a-s*b, y+s*a+c*b


def alignment(truth_pose, odom_pose):
    angle = truth_pose[2]-odom_pose[2]
    x, y = apply((0, 0, angle), odom_pose[:2])
    return truth_pose[0]-x, truth_pose[1]-y, angle


def align(frame, pose):
    return (*apply(frame, pose[:2]), pose[2]+frame[2])


def quantiles(data, q=(0, 5, 50, 90, 95, 99, 100)):
    values = sorted(data)
    result = []
    for p in q:
        i = (len(values)-1)*p/100
        a, b = values[math.floor(i)], values[math.ceil(i)]
        result.append(a if a == b else a+(b-a)*(i%1))
    return result


def error(estimated, true):
    return (math.hypot(estimated[0]-true[0], estimated[1]-true[1]),
            abs(math.degrees(wrap(estimated[2]-true[2]))))


def stats(data):
    data = list(data)
    if not data:
        return None
    axes = list(zip(*data))
    return dict(n=len(data), rms=[math.sqrt(math.fsum(x*x for x in a)/len(a)) for a in axes],
                max=[max(a) for a in axes])


def by_window(ticks, residuals):
    start = 0
    result = {}
    if ticks:
        for t in range(0, int(ticks[-1]/HZ)+1, 60):
            stop = bisect_right(ticks, (t+60)*HZ-1, lo=start)
            result[str(t)] = stats(residuals[start:stop])
            start = stop
    return result


def travelled(a, b, scale):
    return tuple(((b[i]-a[i]+2**31) % 2**32-2**31)*s for i,s in zip((3,4),scale))


def wheel_scale(header):
    return [float(header[f"wheel_{side}_m_per_count"]) for side in ("left","right")]


def baselines(motion, header, odom, truth):
    ticks = [int(p[0]) for p in truth]
    scale = wheel_scale(header)
    quats = []
    for row in motion:
        x,y,z,w = row[5:9]
        quats.append(math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))
    bias = PoseSeries([(row[0], row[4], row[5], 0) for row in odom])
    inputs = []
    for a,b,qa,qb in zip(motion,motion[1:],quats,quats[1:]):
        dt = b[1]-a[1]
        valid = 0 < dt <= 60 and 0 < b[0]-a[0] <= .06*HZ
        ds = sum(travelled(a,b,scale))/2 if valid else 0
        ba, _, _ = bias.at(a[0])
        bb, still, _ = bias.at(b[0])
        dg = (a[2]-ba+b[2]-bb)*dt/2000 if valid and not still else 0
        inputs.append((b[0],ds,dg,wrap(qb-qa) if valid else 0))
    outputs = {}
    for j,name in enumerate(("wheel_gyro","wheel_quaternion"),2):
        x = y = yaw = 0.0
        path = [(motion[0][0],x,y,yaw)]
        for row in inputs:
            t,ds = row[:2]
            dyaw = row[j]
            mid = dyaw/2
            chord = ds * (math.sin(mid)/mid if mid else 1)
            x += chord*math.cos(yaw+mid)
            y += chord*math.sin(yaw+mid)
            yaw += dyaw
            path.append((t,x,y,yaw))
        series = PoseSeries(path)
        frame = alignment(truth[0][1:],series.at(ticks[0]))
        r = [error(align(frame,series.at(p[0])),p[1:]) for p in truth]
        outputs[name] = dict(total=stats(r),windows=by_window(ticks,r),final=r[-1])
    return outputs


class House:
    def __init__(self,path):
        sc = scene(path)
        self.width, self.height, self.cell, self.grid = (sc[k] for k in ("width","height","cell","grid"))
        self.walls = {(i%self.width,i//self.width) for i,v in enumerate(self.grid) if v == "#"}
        self.near = neighbourhood(self.walls)

    def coordinates(self,x,y):
        return math.floor(x/self.cell),math.floor(y/self.cell)

    def tile(self,point):
        x,y = point
        return self.grid[y*self.width+x] if 0 <= x < self.width and 0 <= y < self.height else "?"

    def boundary_distance(self,x,y):
        """Distance to a wall boundary, including the depth of points inside walls."""
        i,j = self.coordinates(x,y)
        cell = self.cell
        inside = (min(self.width-1,max(0,i)),min(self.height-1,max(0,j))) in self.walls
        best = math.inf
        for b in range(max(0,j-8),min(self.height,j+9)):
            for a in range(max(0,i-8),min(self.width,i+9)):
                if ((a,b) in self.walls) == inside:
                    continue
                ex = x-min(a*cell+cell,max(a*cell,x))
                ey = y-min(b*cell+cell,max(b*cell,y))
                best = min(best,math.hypot(ex,ey))
        return best


def neighbourhood(points):
    return {(x+dx,y+dy) for x,y in points for dx in (-1,0,1) for dy in (-1,0,1)}


def ray_evaluation(rays_file, truth, packets, house):
    packet_at = {p[0]:p[3:] for p in packets}
    with rays_file.open() as stream:
        turns = list(dict.fromkeys(int(row.split(",",1)[0]) for row in stream if row[0].isdigit()))
    selected = {turns[int(i*(len(turns)-1)/39)] for i in range(40)}
    best = {}
    stats_by_variant = {k: [] for k in ("deskew","one_pose_per_turn","recorded_sample_time")}
    reference_tick = None
    with rays_file.open() as stream:
        for tick, bin_, x, y, delivery, bx, by in csv.reader(line for line in stream if line[0].isdigit()):
            tick, delivery = int(tick),int(delivery)
            acquired = packet_at[delivery][int(bin_)%4]
            if acquired <= 0:
                continue
            local = float(bx),float(by)
            true_hit = apply(truth.at(acquired), local)
            cell = house.coordinates(*true_hit)
            best[cell] = min(delivery, best.get(cell,delivery))
            if tick in selected:
                if tick != reference_tick:
                    reference_tick, reference_pose = tick,truth.at(tick)
                points = (apply(reference_pose,(float(x),float(y))),apply(reference_pose,local),true_hit)
                for data,point in zip(stats_by_variant.values(),points):
                    data.append(house.boundary_distance(*point)*1000)
    observed = {}
    for (x,y),tick in best.items():
        candidates = [(dx*dx+dy*dy,x+dx,y+dy) for dx in (-1,0,1) for dy in (-1,0,1)
                      if (x+dx,y+dy) in house.walls]
        if candidates:
            _,a,b = min(candidates)
            observed[a,b] = min(tick, observed.get((a,b),tick))
    result = {key:dict(n=len(d),beyond_search=sum(not math.isfinite(x) for x in d),
                       median_p95_mm=quantiles(d,(50,95))) for key,d in stats_by_variant.items()}
    return result, [[*cell,tick] for cell,tick in sorted(observed.items())]


def motion_evaluation(motion, packets, header, odom, truth):
    ap = [(b[0]-a[0])/(HZ/1000) for a,b in zip(motion,motion[1:])]
    mcu = [int(b[1]-a[1]) for a,b in zip(motion,motion[1:])]
    windows = {}
    for row in odom:
        windows.setdefault(str(int(row[0]//(60*HZ))*60),[]).append(row[4])
    return dict(motion_reports=len(motion),lds_packets=len(packets),ap_interval_ms=quantiles(ap),
                mcu_intervals=Counter(mcu),
                missing_intervals=[[motion[i][0]/HZ,motion[i+1][0]/HZ,dt] for i,dt in enumerate(mcu) if dt>60],
                packet_interval_ms=quantiles((b[0]-a[0])/(HZ/1000) for a,b in zip(packets,packets[1:])),
                latency_ms=[quantiles((p[0]-p[i])/(HZ/1000) for p in packets if p[-1]>0) for i in range(3,7)],
                bias_by_window={k:[len(v),*quantiles(v,(5,50,95))] for k,v in windows.items()},
                baselines=baselines(motion,header,odom,truth))


def grid_metrics(grid, house, frame, observed, checkpoint):
    def point(i):
        return ((i%GRID-GRID//2+.5)*CELL_MM/1000,(i//GRID-GRID//2+.5)*CELL_MM/1000)
    occ = [point(i) for i,kind in enumerate(grid) if kind == WALL]
    free = [point(i) for i,kind in enumerate(grid) if kind == FREE]
    indices = [house.coordinates(*apply(frame,p)) for p in occ]
    free_indices = [house.coordinates(*apply(frame,p)) for p in free]
    bands = Counter()
    for x,y in indices:
        band = min((math.hypot(i,j) for j in range(-2,3) for i in range(-2,3)
                    if (x+i,y+j) in house.walls),default=math.inf)
        bands["on" if band < .5 else "within_1" if band < 1.5 else "within_2" if band < 2.5 else "far"] += 1
    visible = {(x,y) for x,y,t in observed if t <= checkpoint*HZ}
    return dict(wall_cells=len(occ),free_cells=len(free),
                wall_agreement=sum(p in house.near for p in indices)/len(occ) if occ else None,
                free_in_wall=sum(p in house.walls for p in free_indices),
                free_tiles=Counter(map(house.tile,free_indices)),
                best=register(occ,house.near,house.cell,frame[2],frame[0],frame[1]),
                wall_distance_cells=bands,visible_walls=len(visible),
                visible_recall=len(visible & neighbourhood(set(indices)))/len(visible) if visible else None)


class PublishedPoses:
    def __init__(self,path):
        self.ticks,self.poses,self.reference,self.states,self.valid = [],[],[],[],[]
        with path.open() as stream:
            for t,ref,x,y,yaw,state,valid in list(csv.reader(stream))[1:]:
                self.ticks.append(int(t))
                self.reference.append(int(ref))
                self.poses.append((float(x),float(y),float(yaw)))
                self.states.append(state)
                self.valid.append(bool(int(valid)))

    def index(self,tick):
        i = bisect_right(self.ticks,tick)-1
        return i if i >= 0 and self.valid[i] and 0 <= tick-self.reference[i] <= .06*HZ else None


def playback(turns, poses, truth, frame, motion_start, legacy=False):
    first_valid = poses.ticks[poses.valid.index(True)]
    records = []
    base = 0
    legacy_errors, lag_sample = [], []
    for tick, pose in zip(truth.ticks, truth.value):
        base += tick >= first_valid
        i = poses.index(tick)
        if i is not None and truth.ticks[0] <= poses.reference[i] <= truth.ticks[-1]:
            estimate = align(frame, poses.poses[i])
            records.append((int(tick), error(estimate, truth.at(poses.reference[i])), poses.states[i]))
            if legacy:
                legacy_errors.append(error(estimate, pose))
                if truth.ticks[0]+.25*HZ <= tick <= truth.ticks[-1]-.25*HZ:
                    lag_sample.append((int(tick), estimate))
    ticks, r, state = map(list, zip(*records)) if records else ([], [], [])
    counts = Counter(t["outcome"] for t in turns)
    rejects = Counter(t["reason"] for t in turns if t["outcome"] == "rejected")
    longest,start = 0,None
    for tick,s in zip(poses.ticks,poses.states):
        if s == "lost":
            if start is None:
                start = tick
        elif start is not None:
            longest = max(longest,tick-start)
            start = None
    if start is not None:
        longest = max(longest,poses.ticks[-1]-start)
    result = dict(reference_tick=stats(r),windows=by_window(ticks,r),
                coverage=len(r)/base if base else 0.0,unscored=base-len(r),turn_outcomes=counts,rejection_reasons=rejects,
                lost_turns=sum(t["state"] == "lost" for t in turns),longest_lost_s=longest/HZ,
                edges=sum(t["edge"] == "1" for t in turns),
                slices={"tracked":stats(e for e,s in zip(r,state) if s == "tracking"),
                        "predicted_or_lost":stats(e for e,s in zip(r,state) if s in ("predicted","lost")),
                        "first_300s_motion":stats(e for e,t in zip(r,ticks) if motion_start<=t<motion_start+300*HZ),
                        "last_300s":stats(e for e,t in zip(r,ticks) if t>=600*HZ)})
    if legacy:
        result["legacy_delivery_tick"] = stats(legacy_errors)
        result["legacy_delivery_windows"] = by_window(ticks, legacy_errors)
        if lag_sample:
            best = min(range(-250,251,5),
                       key=lambda ms:(truth.position_fit(lag_sample,ms*HZ/1000),abs(ms),ms))
            lag_errors = [error(p,truth.at(t-best*HZ/1000)) for t,p in lag_sample]
            result["legacy_delivery_best_lag_ms"] = best
            result["legacy_delivery_lag_fit"] = stats(lag_errors)
            result["legacy_delivery_lag_windows"] = by_window([t for t,_ in lag_sample], lag_errors)
    return result


def vendor_comparison(run,scene_path,poses,truth,frame):
    vendor = analyze(run,scene_path,pose_lag=0)
    if "error" in vendor:
        return vendor
    rows = [r for r in vendor["series"] if r["pose_valid"]]
    ticks,obs,old = [],[],[]
    for row in rows:
        t = round(row["time_s"]*HZ)
        i = poses.index(t)
        if i is not None and truth.ticks[0] <= poses.reference[i] <= truth.ticks[-1]:
            ticks.append(t)
            obs.append(error(align(frame,poses.poses[i]),truth.at(poses.reference[i])))
            old.append((row["position_error_m"],abs(row["heading_error_deg"])))
    vendor["common_pose"] = {"available":len(ticks),"vendor_valid_dumps":len(rows),
        "observer_windows":by_window(ticks,obs),"vendor_windows":by_window(ticks,old),
        "observer_600_to_900":stats(e for t,e in zip(ticks,obs) if t>=600*HZ),
        "vendor_600_to_900":stats(e for t,e in zip(ticks,old) if t>=600*HZ)}
    return vendor


def plot_diagnostics(path, turns, truth, packet_start, frame, motion, header):
    """Fixed axes with log-scaled errors preserve both initial and late excursions."""
    rows = [r for r in turns if r["x"]]
    ticks = [int(r["tick"]) for r in rows]
    residual = [error(align(frame,tuple(float(r[k]) for k in ("x","y","yaw"))),truth.at(t))
                for r,t in zip(rows,ticks)]
    scale = wheel_scale(header)
    speed = [0]+[abs(sum(travelled(a,b,scale))/2)*1000/max(b[1]-a[1],1) for a,b in zip(motion,motion[1:])]
    speeds = PoseSeries([(row[0],v,0,0) for row,v in zip(motion,speed)])
    values = [
        ("Position error, m (log)",[math.log10(max(p,.001)) for p,_ in residual],-3,1),
        ("Heading error, deg (log)",[math.log10(max(h,.01)) for _,h in residual],-2,2.3),
        ("Translation correction, m",[math.hypot(float(r["dx"]),float(r["dy"])) for r in rows],0,.9),
        ("Wheel speed, m/s",[speeds.at(t)[0] for t in ticks],0,.6),
    ]
    def xcoord(t):
        return 70+1010*(t-packet_start)/(900*HZ-packet_start)
    x = list(map(xcoord,ticks))
    parts = ['<svg xmlns="http://www.w3.org/2000/svg" width="1120" height="610" viewBox="0 0 1120 610">',
             '<rect width="100%" height="100%" fill="white"/>',
             '<text x="70" y="20" font-family="sans-serif" font-size="12">Rejected turns (red), flagged slip (orange)</text>']
    for i,(label,series,lo,hi) in enumerate(values):
        y0 = 35+135*i
        parts += [f'<text x="70" y="{y0+12}" font-family="sans-serif" font-size="12">{label}</text>',
                  f'<rect x="70" y="{y0+20}" width="1010" height="102" fill="#f3f5f8"/>']
        yy = [y0+122-102*min(1,max(0,(v-lo)/(hi-lo))) for v in series]
        pts = " ".join(f"{a:.2f},{b:.2f}" for a,b in zip(x,yy))
        parts.append(f'<polyline points="{pts}" fill="none" stroke="#264379" stroke-width="1"/>')
        for at,y,row in zip(x,yy,rows):
            if row["slip"] == "1" or row["outcome"] == "rejected":
                color = "#d97706" if row["slip"] == "1" else "#b21c32"
                parts.append(f'<circle cx="{at:.2f}" cy="{y:.2f}" r="0.9" fill="{color}"/>')
    for s in range(180,901,60):
        parts.append(f'<text x="{xcoord(s*HZ):.2f}" y="584" text-anchor="middle" font-family="sans-serif" font-size="10">{s} s</text>')
    parts.append("</svg>")
    path.write_text("\n".join(parts)+"\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("record",type=Path)
    parser.add_argument("run",type=Path,help="directory with scene.path and vendor dumps")
    parser.add_argument("--motion",required=True,type=Path)
    parser.add_argument("--rays",required=True,type=Path)
    parser.add_argument("--trace",type=Path)
    parser.add_argument("--poses",type=Path)
    parser.add_argument("--grids",type=Path)
    parser.add_argument("--vendor",action="store_true")
    parser.add_argument("--legacy-delivery-tick", action="store_true")
    parser.add_argument("--plot",type=Path)
    parser.add_argument("--visible-cache",type=Path,help="JSON cache for repeated scoring of the same recording and scene")
    args = parser.parse_args()
    header,m,truth_rows,packets = read_record(args.record)
    truth = PoseSeries(truth_rows)
    scene_path = Path((args.run/"scene.path").read_text().strip())
    house = House(scene_path)
    with args.motion.open() as stream:
        odom = [tuple(map(float,row)) for row in list(csv.reader(stream))[1:]]
    if args.visible_cache and args.visible_cache.exists():
        observed = json.loads(args.visible_cache.read_text())
        deskew = None
    else:
        deskew,observed = ray_evaluation(args.rays,truth,packets,house)
        if args.visible_cache:
            args.visible_cache.write_text(json.dumps(observed)+"\n")
    if args.trace:
        if not (args.poses and args.grids):
            parser.error("--trace requires --poses and --grids")
        initial = PoseSeries(odom).at(truth.ticks[0])
        frame = alignment(truth.value[0],initial)
        start = next(b[0] for a,b in zip(m,m[1:]) if a[3:5] != b[3:5])
        with args.trace.open() as stream:
            turns = list(csv.DictReader(stream))
        poses = PublishedPoses(args.poses)
        result = playback(turns, poses, truth, frame, start, legacy=args.legacy_delivery_tick)
        result["maps"] = {str(t):grid_metrics(p.read_bytes(),house,frame,observed,t)
                          for t in range(60,901,60) if (p:=args.grids/f"{t}.bin").exists()}
        if args.vendor:
            result["vendor"] = vendor_comparison(args.run,scene_path,poses,truth,frame)
        if args.plot:
            plot_diagnostics(args.plot,turns,truth,packets[0][0],frame,m,header)
    else:
        result = motion_evaluation(m,packets,header,odom,truth_rows)
    if deskew is not None:
        result["deskew"] = deskew
    print(json.dumps(result,indent=2,allow_nan=False))


if __name__ == "__main__":
    main()
