"""usage: crosser.py DIR... : per gz crowd run, first LOCKED time, robot x/speed at t=5.5, crosser lf_crowd_0 min distance,
fraction of 0.1 s steps with the crosser 1-3 m away in which the limit was >=1.0 (predictor not slowing)."""
import csv, json, math, bisect, sys, glob, os
for d in sys.argv[1:]:
    print(os.path.basename(d.rstrip('/')))
    for run in sorted(glob.glob(d + '/gz-crowd-*-r??')):
        rob=[(float(r['stamp']),float(r['x']),float(r['y'])) for r in csv.DictReader(open(run+'/robot_truth.csv'))]; ts=[r[0] for r in rob]
        wk=[(float(r['sim_time']),float(r['x']),float(r['y'])) for r in csv.DictReader(open(run+'/ground_truth.csv')) if r['person']=='lf_crowd_0']
        wt=[w[0] for w in wk]
        ev=[json.loads(l) for l in open(run+'.events.jsonl')]
        lock=next((e['t'] for e in ev if e['kind']=='leader' and e.get('state')==2), None)
        def at(t):
            i=min(len(rob)-1,bisect.bisect_left(ts,t)); j=max(0,i-3)
            return rob[i], math.hypot(rob[i][1]-rob[j][1],rob[i][2]-rob[j][2])/max(rob[i][0]-rob[j][0],1e-3)
        r55,v55=at(5.5)
        lim=1.3; nxt=0; near=fast=0; dmin=9
        for e in ev:
            if e['kind']=='limit': lim=e['speed']
            if e['t']>=nxt:
                nxt=e['t']+.1; r,_=at(e['t']); j=min(len(wk)-1,bisect.bisect_left(wt,e['t'])); w=wk[j]
                dd=math.hypot(w[1]-r[1],w[2]-r[2]); dmin=min(dmin,dd)
                if 1<dd<3 and w[2]<r[2]: near+=1; fast+= lim>=1.0
        print(f"  {os.path.basename(run):16} lock {lock} x@5.5 {r55[1]:.2f} v {v55:.2f} crosser_min {dmin:.2f} unslowed {fast}/{near}")
