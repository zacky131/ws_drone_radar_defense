#!/usr/bin/python3
"""Run one scenario through the web console without windows and log what the console sees, for
analysis and the paper: truth, fused estimate, target coordinates seen from every drone, metrics
and mission events, one sample every --period s of wall time.

    /usr/bin/python3 scripts/capture_run.py s1            # console must be up, no sim running
    /usr/bin/python3 scripts/capture_run.py s2 --gnss l1 --tail 30

Output: logs/runs/<time>_<scenario>/samples.jsonl (one console state per line, trimmed) and
summary.json (events after the cue, and on-station statistics: fix error, r95, coverage).
Stops after the formation is on station (and the master failover, if the scenario has one)
plus --tail s, or after --max-time s; then stops the simulation.
"""

import argparse
import json
import os
import statistics
import sys
import threading
import time
import urllib.request

CONSOLE = 'http://localhost:8080'
WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def api(path, body=None):
    req = urllib.request.Request(CONSOLE + path, method='GET' if body is None else 'POST',
                                 data=None if body is None else json.dumps(body).encode(),
                                 headers={'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=30) as r:
        return json.load(r)


class Stream(threading.Thread):
    """Keeps the latest state of the console's event stream."""

    def __init__(self):
        super().__init__(daemon=True)
        self.state = None

    def run(self):
        while True:
            try:
                with urllib.request.urlopen(CONSOLE + '/api/stream', timeout=10) as r:
                    for line in r:
                        if line.startswith(b'data: '):
                            self.state = json.loads(line[6:])
            except Exception:
                time.sleep(1)


def trim(s, t0):
    """The parts of a console state worth keeping."""
    keep = ('t', 'sim_clock', 'drones', 'target', 'estimate', 'coords', 'radar', 'metrics', 'failed')
    out = {k: s.get(k) for k in keep}
    out['wall'] = round(time.time() - t0, 2)
    m = s.get('mission') or {}
    out['mission'] = {k: m.get(k) for k in ('mode', 'master', 'failed', 'budget')}
    out['mission']['drones'] = [{k: d.get(k) for k in ('id', 'role', 'phase', 'pos', 'station')}
                                for d in m.get('drones', [])]
    out['sim'] = (s.get('sim') or {}).get('state')
    return out


def summarize(samples, scenario):
    budget = {}
    for s in samples:
        b = (s.get('mission') or {}).get('budget') or {}
        if b:
            budget = b
    on = budget.get('on_station')
    station = [s for s in samples
               if on is not None and (s['mission'].get('budget') or {}).get('elapsed', -1) >= on
               and (s.get('metrics') or {}).get('error_fix') is not None
               and (s.get('estimate') or {}).get('source', 'radar') != 'radar']

    def stats(xs):
        xs = [x for x in xs if x is not None]
        if not xs:
            return None
        q = statistics.quantiles(xs, n=20) if len(xs) >= 2 else [xs[0]] * 19
        return {'n': len(xs), 'median': round(statistics.median(xs), 3), 'p05': round(q[0], 3),
                'p95': round(q[-1], 3)}

    err = [s['metrics']['error_fix'] for s in station]
    r95 = [s['estimate'].get('r95') for s in station]
    return {
        'scenario': scenario,
        'budget': budget,
        'on_station': {
            'samples': len(station),
            'error_fix_m': stats(err),
            'r95_m': stats(r95),
            'inside_r95': round(sum(e <= r for e, r in zip(err, r95) if r is not None) / len(station), 3)
            if station else None,
        },
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('scenario', nargs='?', default='s1')
    ap.add_argument('--n', type=int, default=3)
    ap.add_argument('--gnss', default='rtk')
    ap.add_argument('--target-delay', type=float, default=0.0)
    ap.add_argument('--period', type=float, default=0.5, help='s between samples (wall time)')
    ap.add_argument('--tail', type=float, default=20.0, help='s recorded after the last event')
    ap.add_argument('--max-time', type=float, default=400.0)
    ap.add_argument('--keep', action='store_true', help='leave the simulation running')
    a = ap.parse_args()
    sys.stdout.reconfigure(line_buffering=True)

    try:
        cfg = api('/api/config')
    except Exception:
        sys.exit('web console not reachable: start it with scripts/web.sh')
    scn = cfg['scenarios'].get(a.scenario)
    if scn is None:
        sys.exit(f'unknown scenario {a.scenario}')
    stream = Stream()
    stream.start()
    for _ in range(50):
        if stream.state is not None:
            break
        time.sleep(0.1)
    if (stream.state or {}).get('sim', {}).get('state') != 'stopped':
        sys.exit('a simulation is running: stop it first')

    args = {'n': a.n, 'gnss': a.gnss, 'gui': False, 'rviz': False, 'qgc': False}
    if a.target_delay > 0:
        args['target_delay'] = a.target_delay
    r = api('/api/launch', {'scenario': a.scenario, 'args': args})
    if not r.get('ok'):
        sys.exit(r.get('message'))
    out = os.path.join(WS, 'logs', 'runs', time.strftime('%Y%m%d_%H%M%S') + '_' + a.scenario)
    os.makedirs(out)
    print(f'launched {a.scenario.upper()} ({scn["title"]}), logging to {out}')
    want_fail = 'fail_master_after' in scn.get('args', {})

    t0 = time.time()
    samples, done_at, last = [], None, None
    with open(os.path.join(out, 'samples.jsonl'), 'w') as f:
        while time.time() - t0 < a.max_time:
            time.sleep(a.period)
            s = stream.state
            if s is None:
                continue
            row = trim(s, t0)
            samples.append(row)
            f.write(json.dumps(row) + '\n')
            b = row['mission'].get('budget') or {}
            seen = tuple(k for k in ('first_fix', 'on_station', 'arrival', 'fail') if b.get(k) is not None)
            if seen != last:
                print(f'{row["wall"]:6.0f} s  events: {", ".join(seen) or "none yet"}')
                last = seen
            complete = 'on_station' in seen and (not want_fail or 'fail' in seen)
            if complete and done_at is None:
                done_at = time.time()
            if done_at is not None and time.time() - done_at > a.tail:
                break
    summary = summarize(samples, a.scenario)
    summary.update(args=args, scenario_title=scn['title'])
    with open(os.path.join(out, 'summary.json'), 'w') as f:
        json.dump(summary, f, indent=1)
    print(json.dumps(summary['on_station'], indent=1))
    if not a.keep:
        print(api('/api/stop', {}).get('message'))
    print(f'done: {out}')


if __name__ == '__main__':
    main()
