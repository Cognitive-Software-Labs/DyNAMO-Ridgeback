"""Closed loop of the Gazebo crowd-4 r01 crossing with people_predictor's avoid_people.
Robot at 1.3 m/s along +x; a walker crosses its line ahead. Nav2 drives +x at the cap; escapes replace it.
usage: cross_loop.py  (prints nearest distance per walker offset/speed/noise seed)"""
import math, random, sys, statistics
sys.path.insert(0, '/home/pratham/Documents/ChatGPT/DyNAMO-Ridgeback/src/ridgeback_leader_follow')
from ridgeback_leader_follow import people_predictor as pp
S = pp.PredictionSettings()

def run(dx, dy, wv, est_v, seed, step=1/30, duration=5., noise=.05, v0=1.3):
    rng = random.Random(seed)
    robot, vel, escaped, nearest, flips, prev, last = [0., 0.], [v0, 0.], -9., 9., 0, None, None
    for k in range(int(duration / step)):
        t = k * step
        w = (dx, dy + wv * t)
        est = (w[0] + rng.gauss(0, noise), w[1] + rng.gauss(0, noise), rng.gauss(0, .1), est_v + rng.gauss(0, .1))
        cap, away = pp.avoid_people(tuple(robot), tuple(vel), [est], S, 0., t - escaped <= .5, last)
        last = away
        mode = 'esc' if away is not None else ('fast' if cap > .6 else 'slow')
        flips += prev is not None and mode != prev; prev = mode
        if away is not None: escaped = t
        target = away if away is not None else (min(cap, S.max_speed), 0.)
        ch = (target[0] - vel[0], target[1] - vel[1]); sc = min(1., S.acceleration * step / max(math.hypot(*ch), 1e-9))
        vel = [vel[0] + ch[0] * sc, vel[1] + ch[1] * sc]
        robot = [robot[0] + vel[0] * step, robot[1] + vel[1] * step]
        nearest = min(nearest, math.hypot(w[0] - robot[0], w[1] + wv * step - robot[1]))
    return nearest, flips

if __name__ == '__main__':
    rows = []
    for dx in (1.4, 1.6, 1.8, 2.0, 2.2, 2.4, 2.6, 2.8, 3.0):
        for dy in (-2.6, -2.9, -3.2):
            for wv, ev in ((1.35, 1.35), (1.35, 1.5)):
                for seed in range(3):
                    n, f = run(dx, dy, wv, ev, seed); rows.append((n, f, dx, dy, ev, seed))
    n = [r[0] for r in rows]
    print(f"runs {len(rows)} min {min(n):.2f} <0.5 {sum(x < .5 for x in n)} <0.7 {sum(x < .7 for x in n)} median {statistics.median(n):.2f} flips/run {statistics.mean(r[1] for r in rows):.1f}")
    for r in sorted(rows)[:8]: print('  ', tuple(round(x, 2) if isinstance(x, float) else x for x in r))
