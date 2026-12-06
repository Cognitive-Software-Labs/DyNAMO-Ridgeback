#!/usr/bin/env python3
"""Process hygiene of one execution: nothing it started may outlive it.

    process_check.py before EXECUTION_DIR                       snapshot (before any recorder starts)
    process_check.py after EXECUTION_DIR --script-pid PID --session SID|0   after teardown

`before` lists this user's ROS 2 CLI daemons (process_before.json). `after` writes
process_check.json with
  * leftover_in_execution_dir: live processes whose command line names EXECUTION_DIR (recorders,
    extractors, ...), except the run script itself and this checker;
  * leftover_in_stack_session: live processes of the stack's session (setsid);
  * new_ros2_daemons: this user's ROS 2 daemons that did not exist before. They are recorded, never
    terminated here: a daemon cannot be attributed to this execution with certainty, and an
    existing or another user's daemon must never be stopped.
Only /proc is read; nothing is signalled.
"""
from __future__ import annotations

import json
import os
import sys
import time
from pathlib import Path

DAEMON_MARK = 'ros2cli.daemon.daemonize'


def ancestors(pid):
    """pid and every ancestor of it (from /proc/PID/stat), up to init."""
    out = set()
    while pid > 1 and pid not in out:
        out.add(pid)
        try:
            stat = Path(f'/proc/{pid}/stat').read_text()
            pid = int(stat[stat.rindex(')') + 2:].split()[1])
        except (OSError, ValueError, IndexError):
            break
    return out


def processes():
    """{pid: (uid, sid, argv)} for every readable live process."""
    out = {}
    for p in Path('/proc').iterdir():
        if not p.name.isdigit():
            continue
        try:
            argv = [a for a in (p / 'cmdline').read_bytes().decode(errors='replace').split('\0') if a]
            uid = (p / 'status').stat().st_uid
            stat = (p / 'stat').read_text()
            sid = int(stat[stat.rindex(')') + 2:].split()[3])
        except (OSError, ValueError, IndexError):
            continue
        out[int(p.name)] = (uid, sid, argv)
    return out


def own_daemons(procs, uid):
    ds = {}
    for pid, (u, _, argv) in procs.items():
        line = ' '.join(argv)
        if u == uid and DAEMON_MARK in line:
            dom = argv[argv.index('--ros-domain-id') + 1] if '--ros-domain-id' in argv[:-1] else None
            ds[pid] = {'domain': dom, 'args': line}
    return ds


def after(d, script_pid, session, procs, uid, me):
    before = json.loads((d / 'process_before.json').read_text()) if (d / 'process_before.json').exists() else None
    known = set(map(int, (before or {}).get('ros2_daemons', {})))
    daemons = own_daemons(procs, uid)
    skip = ancestors(script_pid) | {me}
    in_dir = {pid: ' '.join(a) for pid, (_, _, a) in procs.items() if pid not in skip and str(d) in ' '.join(a)}
    in_session = ({pid: ' '.join(a) for pid, (_, s, a) in procs.items() if s == session and pid not in skip}
                  if session else {})
    return {
        'checked_wall_s': time.time(),
        'before_recorded': before is not None,
        'ros2_daemons_before': sorted(known),
        'new_ros2_daemons': {str(p): v for p, v in daemons.items() if p not in known},
        'leftover_in_execution_dir': {str(p): v for p, v in in_dir.items()},
        'leftover_in_stack_session': {str(p): v for p, v in in_session.items()},
        'note': 'recorded only; nothing was signalled by process_check.py',
    }


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    mode, d = argv[0], Path(argv[1])
    uid = os.getuid()
    procs = processes()
    if mode == 'before':
        data = {'recorded_wall_s': time.time(), 'ros2_daemons': {str(p): v for p, v in own_daemons(procs, uid).items()}}
        (d / 'process_before.json').write_text(json.dumps(data, indent=1))
        return 0
    if mode == 'after':
        script_pid = int(argv[argv.index('--script-pid') + 1])
        session = int(argv[argv.index('--session') + 1]) if '--session' in argv else 0
        session = session or None   # 0: no stack session was started
        res = after(d, script_pid, session, procs, uid, os.getpid())
        (d / 'process_check.json').write_text(json.dumps(res, indent=1))
        return 0
    print(__doc__, file=sys.stderr)
    return 2


if __name__ == '__main__':
    sys.exit(main())
