#!/usr/bin/python3
"""Paper 1 replay experiments (E2, E3, E5-E9) on the batch_REC recordings.

For each experiment variant: replay_mc.py on both recordings of the cell (100 seeds each = 200),
then mc_analyze.py on the on-station window (cue + on_station .. end). Results are collected in
research/paper1/results/replay_results.json (one entry per experiment / cell / variant / recording).

    source scripts/env.sh && /usr/bin/python3 scripts/paper1_replays.py [--only E2,E5] [--seeds 1-100] [--jobs 30]
"""

import argparse
import glob
import json
import os
import subprocess
import sys

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REC = os.path.join(WS, 'logs', 'batch', 'REC')
MC = os.path.join(WS, 'logs', 'mc')
OUT = os.path.join(WS, 'research', 'paper1', 'results', 'replay_results.json')

# experiment -> list of (cell, variant name, replay args)
PLAN = {
    'E2': [(c, 'base', []) for c in ('hover_s60', 'hover_s75', 'hover_s120', 'straight_s60', 'straight_s75', 'straight_s120')],
    'E5': [(c, 'base', []) for c in ('hover_s30', 'colocated')],      # + E2 cells (fix vs bearing vs radar)
    'E6': [(c, 'base', []) for c in ('hover_n2', 'hover_n4')]         # + hover_s75 (n = 3)
          + [('hover_s75', 'drop1', ['--drop', '1@{on_station_plus30}'])],
    'E3': [(c, v, a) for c in ('hover_s75', 'straight_s75') for v, a in (
        ('heading_white', ['--set', 'errors.heading.tau=0']),
        ('heading_tau5', ['--set', 'errors.heading.tau=5']),
        ('heading_const', ['--set', 'errors.heading.tau=null']),
        ('boresight_white', ['--set', 'errors.boresight.tau=0']),
        ('sync_white', ['--set', 'errors.sync.tau=0']),
        ('all_white', ['--set', 'errors.heading.tau=0', '--set', 'errors.gimbal.tau=0', '--set', 'errors.boresight.tau=0',
                       '--set', 'errors.sync.tau=0', '--set', 'gnss.tau=0']))],
    'E8': [('hover_s75', v, ['--set', f'gnss.mode={v}']) for v in ('l1l5', 'l1')],
    # C8 (iteration 2): anisotropic bearing sigma, then the bias-aware track (Schmidt 'consider' / 'estimate')
    'E9': [(c, v, ['--set', 'camera.sigma_model=anisotropic'] + a) for c in ('hover_s60', 'hover_s75', 'hover_s120', 'straight_s60', 'straight_s75', 'straight_s120')
           for v, a in (('aniso', []), ('aniso_consider', ['--fusion', 'track_bias=consider']),
                        ('aniso_estimate', ['--fusion', 'track_bias=estimate']))],
    # E9 generality: the other geometries with the full C8 estimator
    'E9g': [(c, f'aniso_{m}', ['--set', 'camera.sigma_model=anisotropic'] + ['--fusion', f'track_bias={m}'] + x)
            for c, x in (('colocated', []), ('hover_s30', []), ('hover_n2', []), ('hover_n4', []),
                         ('hover_s75', ['--drop', '1@{on_station_plus30}']))
            for m in ('consider', 'estimate')],
    # E9 mismatch: the filter keeps the nominal budget while the true heading bias differs
    'E9m': [('hover_s75', f'{v}_{m}', ['--set', 'camera.sigma_model=anisotropic'] + a + ['--fusion', f'track_bias={m}', '--fusion', 'bias_budget=nominal'])
            for v, a in (('heading_tau5', ['--set', 'errors.heading.tau=5']),
                         ('heading_const', ['--set', 'errors.heading.tau=null']),
                         ('heading_x1.5', ['--set', 'errors.heading.sigma_deg=0.6']),
                         ('gnss_l1', ['--set', 'gnss.mode=l1']), ('gnss_l1l5', ['--set', 'gnss.mode=l1l5']))
            for m in ('consider', 'estimate')],
}
# Final model for the paper's headline tables (audit action 1, run with --seeds 1-200): anisotropic sigma,
# detection floor 3 px, Schmidt (consider) track
FINAL = ['--set', 'camera.sigma_model=anisotropic', '--set', 'camera.p_detect.min_px=3', '--fusion', 'track_bias=consider']
PLAN.update({
    'F2': [(c, 'final', FINAL) for c in ('hover_s60', 'hover_s75', 'hover_s120', 'straight_s60', 'straight_s75', 'straight_s120')],
    'F5': [(c, 'final', FINAL) for c in ('hover_s30', 'colocated')],
    'F6': [(c, 'final', FINAL) for c in ('hover_n2', 'hover_n4')] + [('hover_s75', 'final_drop1', FINAL + ['--drop', '1@{on_station_plus30}'])],
    'F8': [('hover_s75', f'final_{v}', FINAL + ['--set', f'gnss.mode={v}']) for v in ('l1l5', 'l1')],
})


def windows(record):
    """(cue time, on-station time, end) in sim time from the recording's mission log."""
    last = None
    first_cue = None
    with open(os.path.join(record, 'mission.jsonl')) as f:
        for line in f:
            d = json.loads(line)
            b = (d.get('mission') or {}).get('budget') or {}
            if b.get('elapsed') is not None:
                last = (d['t'], b)
                if first_cue is None:
                    first_cue = d['t'] - b['elapsed']
    t, b = last
    cue = t - b['elapsed']
    on = cue + b['on_station'] if b.get('on_station') is not None else None
    return cue, on, t


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--only')
    ap.add_argument('--seeds', default='1-100')
    ap.add_argument('--jobs', type=int, default=30)
    a = ap.parse_args()
    # E9 needs the C8 code (anisotropic sigma, bias-aware track); refuse to run it on older code
    import drd_fusion.core as fc
    if any(e.startswith('E9') for e in (a.only.split(',') if a.only else PLAN)) and 'track_bias' not in fc.DEFAULTS:
        sys.exit('E9 needs the C8 fusion code (drd_fusion.core with track_bias)')
    results = json.load(open(OUT)) if os.path.exists(OUT) else {}
    exps = a.only.split(',') if a.only else list(PLAN)
    for exp in exps:
        for cell, variant, extra in PLAN[exp]:
            for rec in sorted(glob.glob(os.path.join(REC, cell, 'seed_*', 'record'))):
                rk = rec.split(os.sep)[-2]
                key = f'{exp}/{cell}/{variant}/{rk}'
                if key in results:
                    continue
                cue, on, end = windows(rec)
                args = [x.format(on_station_plus30=(on or cue) + 30) for x in extra]
                out = os.path.join(MC, exp, cell, variant, rk)
                print(f'== {key}: cue {cue:.1f} s, on station {on}, end {end:.1f}', flush=True)
                subprocess.run([sys.executable, os.path.join(WS, 'scripts', 'replay_mc.py'), rec, '--seeds', a.seeds,
                                '--jobs', str(a.jobs), '--out', out] + args, check=True)
                frm = on if on is not None else cue
                subprocess.run([sys.executable, os.path.join(WS, 'scripts', 'mc_analyze.py'), out, '--from', str(frm),
                                '--plot'], check=True, stderr=subprocess.DEVNULL)
                summ = json.load(open(os.path.join(out, 'summary.json')))
                summ.update(cell=cell, variant=variant, recording=rec, cue=cue, on_station=on, end=end, args=args)
                results[key] = summ
                json.dump(results, open(OUT, 'w'), indent=1)
    print('wrote', OUT)


if __name__ == '__main__':
    main()
