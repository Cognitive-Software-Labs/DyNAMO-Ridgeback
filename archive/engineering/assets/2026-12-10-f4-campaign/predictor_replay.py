"""usage: predictor_replay.py RUN T0 T1 : rerun people_predictor's avoid_people on the recorded people/movers/odom/leader.
Prints recorded limit vs replayed limit/escape, whether the walker nearest the robot was excluded near the leader."""
import json, math, sys
sys.path.insert(0, '/home/pratham/Documents/ChatGPT/DyNAMO-Ridgeback/src/ridgeback_leader_follow')
from ridgeback_leader_follow.people_predictor import PredictionSettings, avoid_people, bystanders, away_from, advanced
run, t0, t1 = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
S = PredictionSettings(); dup, excl, mem, hold = .45, 1., 2., .5
odo = []; leader_id = None; seen = None; movers = None; lim = None; escaped = None
for l in open(run + '.events.jsonl'):
    e = json.loads(l); k = e['kind']
    if k == 'odom': odo.append(e); odo = odo[-6:]
    elif k == 'leader': leader_id = e['track_id'] if e['has_leader'] else None
    elif k == 'movers': movers = e
    elif k == 'limit': lim = e['speed']
    elif k == 'people':
        at = e['stamp']
        for p in e['people']:
            if p[0] == leader_id: seen = (at, *p[1:])
        centre = None
        if seen and 0 <= at - seen[0] <= mem: centre = (seen[1] + seen[3]*(at-seen[0]), seen[2] + seen[4]*(at-seen[0]))
        people = bystanders([tuple(p) for p in e['people']], leader_id, centre, dup)
        dropped = []
        if movers and abs(at - movers['stamp']) <= .5:
            w = advanced([tuple(p[1:]) for p in movers['people']], at - movers['stamp'])
            kept = away_from(w, centre, excl); dropped = [p for p in w if p not in kept]; people += kept
        if len(odo) < 2 or not t0 <= e['t'] <= t1: continue
        a, b = odo[0], odo[-1]; dt = max(b['stamp'] - a['stamp'], 1e-3)
        vel = ((b['x'] - a['x']) / dt, (b['y'] - a['y']) / dt)
        escaping = escaped is not None and 0 <= at - escaped <= hold
        limit, away = avoid_people((b['x'], b['y']), vel, people, S, b['yaw'], escaping)
        if away: escaped = at
        near = min(people, key=lambda p: math.hypot(p[0]-b['x'], p[1]-b['y']), default=None)
        nd = [round(math.hypot(p[0]-b['x'], p[1]-b['y']), 2) for p in dropped]
        print(f"{e['t']:5.2f} rob({b['x']:.2f},{b['y']:.2f}) v({vel[0]:.2f},{vel[1]:.2f}) leader {None if centre is None else tuple(round(c,2) for c in centre)} "
              f"rec_lim {lim} rep_lim {limit:.2f} esc {None if away is None else tuple(round(v,2) for v in away)} "
              f"nearest {None if near is None else (round(near[0],2), round(near[1],2), round(near[3],1))} dropped_movers_dist {nd}")
