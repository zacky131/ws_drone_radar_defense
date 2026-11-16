#!/usr/bin/python3
"""E4: engagement time budget per cell of a full-SITL batch (radar-cued vs radar-free).

From each run's final /drd/mission budget (status.json): cue source and range from the asset
(R_det), time from the cue to the first useful fix (>= 2 drones, r95 < 10 m), to arrival (estimate
within 30 m of the asset) and to on-station, the margin = arrival - first useful fix, and the deck's
analytic T_rem. Medians, IQR and the fraction of runs with a useful fix before arrival.
The arrival in the budget comes from the estimate (none if the track was lost); arrival_truth_s is the
target's true arrival (within 30 m of the asset, horizontally) from record.npz, and fix_before_truth_arrival
counts runs whose useful fix came before it (2026-11-16).

    /usr/bin/python3 scripts/e4_timing.py E1E4 [E4b ...]
"""

import glob
import json
import os
import sys

import numpy as np

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def q(x):
    x = np.array([v for v in x if v is not None], float)
    return None if len(x) == 0 else [float(np.percentile(x, 25)), float(np.median(x)), float(np.percentile(x, 75))]


def truth_arrival(run_dir, arrived=30.0):
    """(true arrival - cue) in s from the recording, or None."""
    rec = os.path.join(run_dir, 'record')
    try:
        rows = open(os.path.join(rec, 'mission.jsonl')).read().splitlines()
        z = np.load(os.path.join(rec, 'record.npz'))
    except OSError:
        return None
    t_cue = None
    for line in reversed(rows):
        m = json.loads(line)['mission']
        if 'elapsed' in (m.get('budget') or {}):
            t_cue = m['t'] - m['budget']['elapsed']
            break
    tg = z['target']
    inside = np.hypot(tg[:, 1], tg[:, 2]) < arrived
    if t_cue is None or not inside.any():
        return None
    return float(tg[np.argmax(inside), 0] - t_cue)


def main():
    out = {}
    if any(a.startswith('-') for a in sys.argv[1:]):
        sys.exit(__doc__)
    for batch in sys.argv[1:] or ['E1E4']:
        cells = sorted({os.path.basename(os.path.dirname(os.path.dirname(p)))
                        for p in glob.glob(os.path.join(WS, 'logs', 'batch', batch, '*', 'seed_*', 'status.json'))})
        for cell in cells:
            paths = sorted(glob.glob(os.path.join(WS, 'logs', 'batch', batch, cell, 'seed_*', 'status.json')))
            ss = [json.load(open(p)) for p in paths]
            at = [truth_arrival(os.path.dirname(p)) for p in paths]
            b = [s.get('budget') or {} for s in ss]
            cued = [x for x in b if x.get('source')]
            ff = [x.get('first_fix') for x in b]
            ar = [x.get('arrival') for x in b]
            margin = [a - f for a, f in zip(ar, ff) if a is not None and f is not None]
            res = {'runs': len(ss), 'cued': len(cued), 'cue_source': sorted({x.get('source') for x in cued}),
                   'R_det_m': q([x.get('R_det') for x in cued]), 'first_fix_s': q(ff), 'arrival_s': q(ar),
                   'on_station_s': q([x.get('on_station') for x in b]), 'margin_s': q(margin),
                   'fix_before_arrival': sum(1 for a, f in zip(ar, ff) if f is not None and (a is None or f < a)),
                   'T_rem_deck_s': q([x.get('T_rem') for x in cued]), 'v_e': q([x.get('v_e') for x in cued]),
                   'arrival_truth_s': q(at),
                   'margin_truth_s': q([a - f for a, f in zip(at, ff) if a is not None and f is not None]),
                   'fix_before_truth_arrival': sum(1 for a, f in zip(at, ff) if f is not None and (a is None or f < a))}
            out[f'{batch}/{cell}'] = res
            f = lambda v: '   -   ' if v is None else f'{v[1]:6.1f} [{v[0]:.1f}, {v[2]:.1f}]'  # noqa: E731
            print(f'{batch}/{cell:16s} cued {res["cued"]:2d}/{res["runs"]:2d} {",".join(map(str, res["cue_source"])):7s} '
                  f'R_det {f(res["R_det_m"])}  first fix {f(res["first_fix_s"])}  arrival {f(res["arrival_s"])}  '
                  f'margin {f(res["margin_s"])}  fix<arrival {res["fix_before_arrival"]:2d}  T_rem(deck) {f(res["T_rem_deck_s"])}  '
                  f'true arrival {f(res["arrival_truth_s"])}  fix<true arrival {res["fix_before_truth_arrival"]:2d}')
    path = os.path.join(WS, 'research', 'paper1', 'results', 'E4_timing.json')
    json.dump(out, open(path, 'w'), indent=1)
    print('wrote', path)


if __name__ == '__main__':
    main()
