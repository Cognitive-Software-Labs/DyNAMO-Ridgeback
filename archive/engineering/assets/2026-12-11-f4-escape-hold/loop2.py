"""Offline closed loop for people_predictor escapes, with the collision monitor's stop zone and command lag.

Robot follows +x (Nav2 at the speed cap; an escape replaces it). Commands take effect after `lag` s.
Stop zone: a walker centre within |dx|<0.93, |dy|<0.85 of the robot (robot frame) halts all motion
(decel 2.5 m/s^2), as the 1.46 x 1.30 m StopZone polygon does for lidar points on a 0.2 m body.
Cases: crossing walkers (x = dx, from either side) and head-on walkers (along -x at offset).
Estimate noise: position sd 0.05 m; speed bias swinging +-`swing` every ~0.27 s.
usage: loop2.py"""
import math, random, sys, statistics, itertools, collections
sys.path.insert(0, '/home/pratham/Documents/ChatGPT/DyNAMO-Ridgeback/src/ridgeback_leader_follow')
from ridgeback_leader_follow import people_predictor as pp

def run(S, hold, walker, v0, seed, swing, lag, step=1/30, duration=6.):
    rng = random.Random(seed)
    robot, vel, escaped, last, near, bias = [0., 0.], [v0, 0.], -9., None, 9., 1.
    queue = collections.deque([(v0, 0.)] * max(1, int(round(lag / step))))
    for k in range(int(duration / step)):
        t = k * step
        wx, wy, wvx, wvy = walker(t)
        if k % 8 == 0: bias = 1 + rng.uniform(-swing, swing)
        est = (wx + rng.gauss(0, .05), wy + rng.gauss(0, .05), wvx * bias + rng.gauss(0, .1), wvy * bias + rng.gauss(0, .1))
        cap, away = pp.avoid_people(tuple(robot), tuple(vel), [est], S, 0., t - escaped <= .5, last if hold else None)
        last = away
        if away is not None: escaped = t
        queue.append(away if away is not None else (min(cap, S.max_speed), 0.))
        tgt = queue.popleft()
        stop = abs(wx - robot[0]) < .93 and abs(wy - robot[1]) < .85
        if stop: tgt = (0., 0.)
        acc = 2.5 if stop else S.acceleration
        ch = (tgt[0] - vel[0], tgt[1] - vel[1]); sc = min(1., acc * step / max(math.hypot(*ch), 1e-9))
        vel = [vel[0] + ch[0] * sc, vel[1] + ch[1] * sc]; robot = [robot[0] + vel[0] * step, robot[1] + vel[1] * step]
        near = min(near, math.hypot(wx - robot[0], wy - robot[1]))
    return near

def crossing(dx, dy, speed):
    v = speed if dy < 0 else -speed
    return lambda t: (dx, dy + v * t, 0., v)

def head_on(offset, start, speed):
    return lambda t: (start - speed * t, offset, -speed, 0.)

def cases(model):
    if model == 'gazebo':
        ws = [crossing(dx, dy, 1.35) for dx in (1.4, 1.8, 2.2, 2.6, 3.0) for dy in (-2.6, -3.2)]
        return [(w, 1.3, s, .1, 0.) for w in ws for s in range(3)]
    ws = ([crossing(dx, dy, .9) for dx in (1.0, 1.5, 2.0) for dy in (-2., 2.)]
          + [head_on(o, 4., 1.15) for o in (-.3, 0., .3)])
    return [(w, v0, s, .4, .25) for w in ws for v0 in (.4, .9) for s in range(3)]

def evaluate(label, S, hold):
    out = []
    for model in ('gazebo', 'isaac'):
        n = [run(S, hold, *c) for c in cases(model)]
        out.append(f"{model}: <0.3 {sum(x < .3 for x in n):2d} <0.5 {sum(x < .5 for x in n):2d} <0.7 {sum(x < .7 for x in n):2d} min {min(n):.2f} med {statistics.median(n):.2f}")
    print(f"{label:30}", ' | '.join(out), flush=True)

if __name__ == '__main__':
    evaluate('fresh (committed)', pp.PredictionSettings(), False)
    for keep, switch in ((0., 0.), (.05, .1), (.1, .1), (.2, .1), (.2, .3)):
        evaluate(f'hold keep {keep} switch {switch}', pp.PredictionSettings(escape_keep=keep, escape_switch=switch), True)
