"""For every people message while LOCKED: distance from each other track to the leader track,
labelled by ground truth as the leader's own duplicate or a real bystander."""
import csv, json, math, bisect, sys, glob, os, collections
def load(run):
    gt=collections.defaultdict(dict)
    for r in csv.DictReader(open(f'{run}/ground_truth.csv')):
        gt[float(r['sim_time'])][r['person']]=(r['role'],float(r['x']),float(r['y']))
    gts=sorted(gt)
    rob=[(float(r['stamp']),float(r['x']),float(r['y']),float(r['yaw'])) for r in csv.DictReader(open(f'{run}/robot_truth.csv'))]
    return gt,gts,rob
res=collections.defaultdict(list)   # key (scen, 'dup'|'by') -> distances
for run in sorted(glob.glob(sys.argv[1]+'/*-r[0-9][0-9]')):
    scen=os.path.basename(run).rsplit('-r',1)[0]
    gt,gts,rob=load(run); rt=[r[0] for r in rob]
    odom=None; od=[]; leader=None; state=None
    for l in open(run+'.events.jsonl'):
        e=json.loads(l)
        k=e.get('kind')
        if k=='odom': od.append(e)
        elif k=='leader': state=e['state']; leader=e.get('track_id') if e.get('has_leader') else None
        elif k=='people' and state==1 and leader is not None and od:
            o=od[-1]; T=e['stamp']
            r=rob[min(bisect.bisect(rt,o['stamp']),len(rob)-1)]
            dyaw=r[3]-o['yaw']; c,s=math.cos(dyaw),math.sin(dyaw)
            def w(x,y):
                dx,dy=x-o['x'],y-o['y']; return r[1]+c*dx-s*dy, r[2]+s*dx+c*dy
            g=gt[gts[min(bisect.bisect(gts,T),len(gts)-1)]]
            P={p[0]:w(p[1],p[2]) for p in e['people']}
            if leader not in P: continue
            lx,ly=P[leader]
            for tid,(x,y) in P.items():
                if tid==leader: continue
                d=math.hypot(x-lx,y-ly)
                if d>2: continue
                who=min(g.items(),key=lambda kv:math.hypot(kv[1][1]-x,kv[1][2]-y))
                res[(scen.split('-')[1] if scen.count('-')<2 else scen.split('-',1)[1],'dup' if who[1][0]=='leader' else 'by')].append(d)
for (sc,kind),v in sorted(res.items()):
    v.sort(); n=len(v)
    print(f"{sc:20s} {kind:3s} n={n:6d} min={v[0]:.2f} p05={v[n//20]:.2f} p50={v[n//2]:.2f} p95={v[n*19//20]:.2f} max={v[-1]:.2f}")
