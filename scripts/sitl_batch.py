#!/usr/bin/python3
"""Seeded full-SITL batch runner (Paper 1, M6): runs every cell x seed of an experiment headless,
one simulation at a time, with the truth recorder on, and files the recordings.

    /usr/bin/python3 scripts/sitl_batch.py research/paper1/experiments/batch_E1.yaml [--seeds 1-3] [--only s1_straight] [--dry-run]

Config (YAML):
    name: E1
    seeds: 1-20
    stop_when: [on_station]   # budget events (from /drd/mission) that must all have happened
    tail: 30                  # s of sim time recorded after them
    max_sim: 420              # s of sim time per run at most
    max_wall: 1200            # s of wall time per run at most
    cells:
      s1_straight: {scenario: s1, target: straight}
      s2_fpv: {scenario: s2, target: fpv}

Per run: refuses to start if any simulation is running (anchored patterns, like run_sim.sh);
launches scripts/run_sim.sh <cell args> headless:=true record:=true seed:=<k>; watches the
recorder's mission.jsonl (rewritten every 10 s) for sim-time progress (real-time factor, stall)
and events; stops with SIGINT to the launch group, then scripts/stop_sim.sh if anything is left;
moves logs/sim/<run>/record to logs/batch/<name>/<cell>/seed_<k>/ with launch.log and status.json.
Finished runs (status.json present) are skipped, so the batch can be resumed; a failed run is
retried once. Data runs need RTF >= 0.9 (robotics-watchdog); slower runs are kept but flagged.
"""

import argparse
import json
import os
import shutil
import signal
import subprocess
import sys
import time

import yaml

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RUNNING = r'^\S*px4_sitl_default/bin/px4 |^gz sim |^MicroXRCEAgent udp4 -p 8888'
RTF_MIN = 0.9


def sim_running():
    return subprocess.run(['pgrep', '-f', RUNNING], capture_output=True).returncode == 0


def parse_seeds(s):
    out = []
    for part in str(s).split(','):
        a, _, b = part.partition('-')
        out += list(range(int(a), int(b or a) + 1))
    return out


def last_mission(record):
    """(sim time, budget dict) of the newest line of mission.jsonl, or None."""
    p = os.path.join(record, 'mission.jsonl')
    try:
        with open(p, 'rb') as f:
            f.seek(0, 2)
            f.seek(max(0, f.tell() - 20000))
            lines = f.read().decode(errors='ignore').strip().split('\n')
        d = json.loads(lines[-1])
        return d['t'], (d.get('mission') or {}).get('budget') or {}
    except (OSError, ValueError, KeyError, IndexError):
        return None


def stop(proc):
    try:
        os.killpg(proc.pid, signal.SIGINT)
    except ProcessLookupError:
        pass
    try:
        proc.wait(timeout=40)
    except subprocess.TimeoutExpired:
        pass
    if sim_running() or proc.poll() is None:
        subprocess.run([os.path.join(WS, 'scripts', 'stop_sim.sh')], capture_output=True)
        try:
            proc.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
    for _ in range(30):
        if not sim_running():
            return True
        time.sleep(1)
    return False


def run_one(cfg, cell, args, seed, dest):
    os.makedirs(dest, exist_ok=True)
    latest = os.path.join(WS, 'logs', 'sim', 'latest')
    before = os.path.realpath(latest) if os.path.islink(latest) else None
    argv = [os.path.join(WS, 'scripts', 'run_sim.sh')] + [f'{k}:={v}' for k, v in args.items()] + \
        ['headless:=true', 'gui:=false', 'rviz:=false', 'qgc:=false', 'record:=true', f'seed:={seed}']
    log = open(os.path.join(dest, 'launch.log'), 'w')
    t_wall0 = time.time()
    proc = subprocess.Popen(argv, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True)
    status = {'cell': cell, 'seed': seed, 'args': args, 'argv': argv, 'ok': False}
    run_dir = None
    for _ in range(60):   # the launch creates logs/sim/<time> and points latest at it
        if os.path.islink(latest) and os.path.realpath(latest) != before:
            run_dir = os.path.realpath(latest)
            break
        time.sleep(1)
    if run_dir is None:
        status['error'] = 'launch did not create a run directory'
        stop(proc)
        return status
    record = os.path.join(run_dir, 'record')
    status['run_dir'] = run_dir
    need = cfg.get('stop_when', ['on_station'])
    t_done = None
    samples = []          # (wall, sim)
    last_progress = time.time()
    while True:
        time.sleep(5)
        if proc.poll() is not None:
            status['error'] = f'launch exited with {proc.returncode}'
            break
        m = last_mission(record)
        now = time.time()
        if m is not None:
            if not samples or m[0] > samples[-1][1]:
                samples.append((now, m[0]))
                last_progress = now
            budget = m[1]
            status['events'] = {k: budget.get(k) for k in ('first_fix', 'on_station', 'arrival', 'fail')}
            status['budget'] = budget
            if t_done is None and all(budget.get(k) is not None for k in need):
                t_done = m[0]
            if t_done is not None and m[0] >= t_done + cfg.get('tail', 30):
                status['ok'] = True
                status['complete'] = True
                break
            if m[0] >= cfg.get('max_sim', 420):   # a valid recording, just without every event
                status['ok'] = True
                status['complete'] = False
                status['note'] = f'max_sim reached before {need}'
                break
        if now - last_progress > 90:
            status['error'] = 'stalled (no sim-time progress for 90 s)'
            break
        if now - t_wall0 > cfg.get('max_wall', 1200):
            status['error'] = 'max_wall reached'
            break
    status['stopped_clean'] = stop(proc)
    log.close()
    if len(samples) >= 2:
        status['rtf'] = (samples[-1][1] - samples[0][1]) / max(samples[-1][0] - samples[0][0], 1e-6)
        status['rtf_ok'] = status['rtf'] >= RTF_MIN
    status['wall_s'] = time.time() - t_wall0
    if os.path.isdir(record):
        shutil.move(record, os.path.join(dest, 'record'))
        status['record'] = os.path.join(dest, 'record')
    return status


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('config')
    ap.add_argument('--seeds')
    ap.add_argument('--only', action='append')
    ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args()
    cfg = yaml.safe_load(open(a.config))
    seeds = parse_seeds(a.seeds or cfg['seeds'])
    cells = {k: v for k, v in cfg['cells'].items() if not a.only or k in a.only}
    out = os.path.join(WS, 'logs', 'batch', cfg['name'])
    jobs = [(c, s) for c in cells for s in seeds]
    print(f'{cfg["name"]}: {len(cells)} cells x {len(seeds)} seeds = {len(jobs)} runs -> {out}', flush=True)
    if a.dry_run:
        for c, s in jobs:
            print(' ', c, s, cells[c])
        return 0
    if sim_running():
        sys.exit('a simulation is already running: stop it first (scripts/stop_sim.sh), nothing started')
    os.makedirs(out, exist_ok=True)
    summary = []
    for c, s in jobs:
        dest = os.path.join(out, c, f'seed_{s}')
        sp = os.path.join(dest, 'status.json')
        if os.path.exists(sp):
            summary.append(json.load(open(sp)))
            continue
        for attempt in (1, 2):
            if sim_running():
                sys.exit('a simulation appeared outside this batch: stopping the batch')
            st = run_one(cfg, c, cells[c], s, dest)
            st['attempt'] = attempt
            print(f'{time.strftime("%H:%M:%S")} {c} seed {s} attempt {attempt}: {"OK" if st["ok"] else st.get("error")} '
                  f'(RTF {st.get("rtf", float("nan")):.2f}, {st.get("wall_s", 0):.0f} s wall, events {st.get("events")})', flush=True)
            if st['ok'] or attempt == 2:
                json.dump(st, open(sp, 'w'), indent=1)
                summary.append(st)
                break
            shutil.rmtree(os.path.join(dest, 'record'), ignore_errors=True)
    json.dump(summary, open(os.path.join(out, 'summary.json'), 'w'), indent=1)
    ok = sum(s['ok'] for s in summary)
    print(f'done: {ok}/{len(summary)} runs OK, {sum(1 for s in summary if s.get("rtf_ok") is False)} below RTF {RTF_MIN}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
