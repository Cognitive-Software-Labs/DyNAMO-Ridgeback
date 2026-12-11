"""Per-configuration closest passes and robot speed at them, for campaign directories.

usage: close_compare.py DIR [DIR...]   (optionally DIR:maxrep to use only runs r00..r<maxrep-1>)
Prints per scenario: runs, success, min/median closest pass, passes < 0.5 m moving (>0.3 m/s) and
stopped, safety stops, median distance error, escape seconds per run.
"""
import csv, json, math, sys, statistics, collections
from pathlib import Path


def closest(run: Path):
    rob = [(float(r['stamp']), float(r['x']), float(r['y'])) for r in csv.DictReader(open(run / 'robot_truth.csv'))]
    ts = [r[0] for r in rob]
    import bisect
    best = (9., 0., 0.)
    for r in csv.DictReader(open(run / 'ground_truth.csv')):
        if r['role'] == 'leader':
            continue
        t = float(r['sim_time']); i = min(len(rob) - 1, bisect.bisect_left(ts, t))
        d = math.hypot(float(r['x']) - rob[i][1], float(r['y']) - rob[i][2])
        if d < best[0]:
            j = max(0, i - 6)
            sp = math.hypot(rob[i][1] - rob[j][1], rob[i][2] - rob[j][2]) / max(rob[i][0] - rob[j][0], 1e-3)
            best = (d, sp, t - rob[0][0])
    return best


for arg in sys.argv[1:]:
    d, _, maxrep = arg.partition(':')
    d = Path(d); maxrep = int(maxrep) if maxrep else 99
    m = json.loads((d / 'metrics.json').read_text())
    groups = collections.defaultdict(list)
    for r in m['runs']:
        rep = int(r['run'].rsplit('-r', 1)[1])
        if rep >= maxrep or not r.get('complete'):
            continue
        key = r['backend'] + ' ' + r['scenario'] + (f"-{r['crowd_size']}" if r['scenario'] == 'crowd' else '')
        c = closest(d / r['run'])
        ev = d / f"{r['run']}.events.jsonl"
        esc = sum(1 for l in open(ev) if '"escape"' in l) / 15. if ev.exists() else 0.
        groups[key].append((r, c, esc))
    print(d.name)
    for key, rows in sorted(groups.items()):
        cl = [c[0] for _, c, _ in rows]
        moving = [(r['run'], round(c[0], 2), round(c[1], 2)) for r, c, _ in rows if c[0] < .5 and c[1] > .3]
        stopped = [(r['run'], round(c[0], 2), round(c[1], 2)) for r, c, _ in rows if c[0] < .5 and c[1] <= .3]
        stops = sum(r.get('safety_stops', 0) or 0 for r, _, _ in rows)
        err = statistics.median(r['distance_error_median_m'] for r, _, _ in rows)
        ok = sum(1 for r, _, _ in rows if r.get('success'))
        print(f"  {key:16} n {len(rows):2} ok {ok:2} min {min(cl):.2f} med {statistics.median(cl):.2f} "
              f"moving<0.5 {len(moving)} stopped<0.5 {len(stopped)} stops {stops} err {err:.2f} "
              f"escape/run {statistics.mean(e for _, _, e in rows):.1f}s")
        for x in moving + stopped:
            print('     ', x)
