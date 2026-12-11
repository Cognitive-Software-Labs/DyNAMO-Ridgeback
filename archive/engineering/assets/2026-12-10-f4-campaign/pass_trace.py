"""usage: pass_trace.py RUN PERSON T0 T1 : per ~0.1 s truth robot/walker, limit, escape, nav/out cmd, estimate of walker."""
import csv, json, math, bisect, sys
run, person, t0, t1 = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
rob=[(float(r['stamp']),float(r['x']),float(r['y'])) for r in csv.DictReader(open(run+'/robot_truth.csv'))]
ts=[r[0] for r in rob]
wk=[(float(r['sim_time']),float(r['x']),float(r['y'])) for r in csv.DictReader(open(run+'/ground_truth.csv')) if r['person']==person]
wt=[w[0] for w in wk]
ev=[json.loads(l) for l in open(run+'.events.jsonl')]
state={}; nxt=t0
for e in ev:
    k=e['kind']
    if k=='cmd': state[e['stage']]=e
    elif k in('limit','escape','odom','people','movers'): state[k]=e
    if e['t']>=nxt and e['t']<=t1:
        nxt=e['t']+.1; t=e['t']
        i=min(len(rob)-1,bisect.bisect_left(ts,t)); j=min(len(wk)-1,bisect.bisect_left(wt,t))
        r=rob[i]; w=wk[j]; rp=rob[max(0,i-3)]
        sp=math.hypot(r[1]-rp[1],r[2]-rp[2])/max(r[0]-rp[0],1e-3)
        esc=state.get('escape'); esc=(esc['vx'],esc['vy']) if esc and t-esc['t']<.15 else None
        o=state.get('odom'); 
        # nearest estimate to walker truth (odom frame ~ world - start)
        nav=state.get('nav'); out=state.get('out')
        print(f"{t:6.2f} rob({r[1]:.2f},{r[2]:.2f}) v{sp:.2f} walker({w[1]:.2f},{w[2]:.2f}) d{math.hypot(w[1]-r[1],w[2]-r[2]):.2f} lim {state.get('limit',{}).get('speed')} esc {esc} nav({nav['vx']:.2f},{nav['vy']:.2f}) out({out['vx']:.2f},{out['vy']:.2f})" if nav and out else t)
