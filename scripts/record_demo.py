#!/usr/bin/python3
"""Record one demo scenario to an MP4 overview video.

    scripts/record_demo.py s1                  # launch S1 via the web console, record, compose
    scripts/record_demo.py s2 --target-delay 30
    scripts/record_demo.py --compose logs/video/<run>   # re-cut an existing recording

Needs the web console (scripts/web.sh) and the desktop session: the scenario is launched through
the console API with the Gazebo GUI and RViz2 (no QGC); a dedicated X11 Chrome window shows the
console in ?record mode. ffmpeg grabs the three windows by X11 id (Xwayland, works while covered)
while the console stream is logged; the compose step lays them out side by side, speeds up the
quiet parts, captions each phase from the logged events and adds a title and a results card.
Raw captures and events: logs/video/<time>/; the video: videos/<scenario>_overview_<time>.mp4.
"""
import argparse
import json
import os
import re
import signal
import statistics
import subprocess
import sys
import threading
import time
import urllib.request

from PIL import Image, ImageDraw, ImageFont

DRD_WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONSOLE = 'http://localhost:8080'
CHROME_PROFILE = os.path.expanduser('~/.cache/drd_record_chrome')
FONT = '/usr/share/fonts/truetype/noto/NotoSans-{}.ttf'
SYMBOL_FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
SYMBOLS = set('→≈≥≤▶')
W, H, HEADER = 1920, 1080, 69
FPS = 30
# window layouts: inner X11 window size -> crop (w, h, x, y) of the 3D area, scaled into the panel
GZ_CROP = {(1000, 845): (582, 459, 0, 150)}        # left of the entity tree, below the toolbars
RVIZ_CROP = {(1600, 1000): (1104, 873, 480, 79)}   # right of the camera/display docks
PANEL = (640, 505)
BG, FG, MUTED, ACCENT = (13, 16, 21), (230, 234, 240), (140, 150, 165), (240, 180, 41)


def font(size, weight='Regular'):
    return ImageFont.truetype(FONT.format(weight), size)


def runs(text, fnt):
    """(part, font) runs: Noto Sans here lacks arrows and some math signs, DejaVu Sans has them."""
    sym = ImageFont.truetype(SYMBOL_FONT, fnt.size)
    out = []
    for ch in text:
        f = sym if ch in SYMBOLS else fnt
        if out and out[-1][1] is f:
            out[-1][0] += ch
        else:
            out.append([ch, f])
    return out


def textlength(d, text, fnt):
    return sum(d.textlength(part, font=f) for part, f in runs(text, fnt))


def draw(d, xy, text, fnt, fill):
    x, y = xy
    for part, f in runs(text, fnt):
        d.text((x, y), part, font=f, fill=fill)
        x += d.textlength(part, font=f)


def sh(cmd, check=True):
    return subprocess.run(['bash', '-c', cmd], check=check, capture_output=True, text=True).stdout


def api(path, body=None):
    req = urllib.request.Request(CONSOLE + path, method='GET' if body is None else 'POST',
                                 data=None if body is None else json.dumps(body).encode(),
                                 headers={'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=30) as r:
        return json.loads(r.read())


class Stream(threading.Thread):
    """Keeps the latest console state (SSE)."""

    def __init__(self):
        super().__init__(daemon=True)
        self.latest = None

    def run(self):
        while True:
            try:
                with urllib.request.urlopen(CONSOLE + '/api/stream', timeout=10) as r:
                    for line in r:
                        if line.startswith(b'data: '):
                            self.latest = json.loads(line[6:])
            except Exception:
                time.sleep(1)


def windows():
    """{'gz' | 'rviz' | 'console': (id, w, h)} of the X11 windows we record."""
    out = sh('DISPLAY=:0 xwininfo -root -tree', check=False)
    found = {}
    for line in out.splitlines():
        m = re.match(r'\s*(0x[0-9a-f]+) "(.*)": \((.*)\)\s+(\d+)x(\d+)', line)
        if not m:
            continue
        wid, title, cls, w, h = m.group(1), m.group(2), m.group(3), int(m.group(4)), int(m.group(5))
        if cls == '"gz-sim-gui" "Gazebo GUI"' and title == 'Gazebo Sim':
            found['gz'] = (wid, w, h)
        elif cls == '"rviz2" "rviz2"' and title.endswith('.rviz - RViz'):
            found['rviz'] = (wid, w, h)
        elif cls == '"localhost" "Google-chrome"' and title == 'Drone Radar Defense Console':
            found['console'] = (wid, w, h)
    return found


def wait_for(what, cond, timeout):
    t0 = time.time()
    while time.time() - t0 < timeout:
        v = cond()
        if v:
            return v
        time.sleep(1)
    sys.exit(f'timed out waiting for {what}')


def slim(s, t):
    """The part of a console state the compose step needs."""
    e, m, mt = s.get('estimate') or {}, s.get('mission') or {}, s.get('metrics') or {}
    return {'t': round(t, 2), 'sim': s.get('t'), 'mode': m.get('mode'), 'master': m.get('master'),
            'failed': m.get('failed'), 'patrol': m.get('patrol'), 'budget': m.get('budget'),
            'source': e.get('source'), 'n': e.get('n_observers'), 'r95': e.get('r95'),
            'r95_radar': e.get('r95_radar') or (s.get('radar') or {}).get('r95'),
            'r95_bearing': e.get('r95_bearing'), 'err': mt.get('error_fix'),
            'cov': mt.get('coverage_r95'), 'drones': len(s.get('drones') or [])}


def record(a):
    run = f'{DRD_WS}/logs/video/{time.strftime("%Y%m%d_%H%M%S")}_{a.scenario}'
    os.makedirs(run)
    stream = Stream()
    stream.start()
    wait_for('the web console (start scripts/web.sh)', lambda: stream.latest, 15)
    if stream.latest['sim']['state'] != 'stopped':
        sys.exit('a simulation is running: stop it first (console Stop or scripts/stop_sim.sh)')

    args = {'n': a.n, 'gnss': a.gnss, 'qgc': False, 'gui': True, 'rviz': True}
    if a.target_delay:
        args['target_delay'] = a.target_delay
    r = api('/api/launch', {'scenario': a.scenario, 'args': args})
    print('launch:', r['message'])
    if not r['ok']:
        sys.exit(1)
    meta = {'scenario': a.scenario, 'args': args, 'scenario_def': api('/api/config')['scenarios'][a.scenario]}
    chrome = ffmpeg = None
    try:
        wait_for('Gazebo GUI and RViz2 windows', lambda: {'gz', 'rviz'} <= windows().keys(), 180)
        wait_for(f'{a.n} drones in the stream', lambda: len(stream.latest.get('drones') or []) >= a.n, 180)
        chrome = subprocess.Popen(
            ['google-chrome', '--ozone-platform=x11', f'--user-data-dir={CHROME_PROFILE}',
             '--no-first-run', '--no-default-browser-check', '--disable-session-crashed-bubble',
             '--window-position=0,30', '--window-size=1280,1024', f'--app={CONSOLE}/?record=1'],
            env={**os.environ, 'DISPLAY': ':0'}, stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        win = wait_for('the console window', lambda: (w := windows()) and 'console' in w and w, 30)
        time.sleep(3)   # page load
        follow = ('source scripts/env.sh >/dev/null && source logs/sim/latest/gz_env.sh && '
                  'gz topic -t /gui/track -m gz.msgs.CameraTrack -p \'track_mode: FOLLOW_LOOK_AT, '
                  'follow_target: {name: "drd_x500_gimbal_0"}, track_target: {name: "drd_x500_gimbal_0"}, '
                  'follow_offset: {x: -5, y: 0, z: 1.6}, follow_pgain: 0.3, track_pgain: 0.3\'')
        sh(f'cd {DRD_WS} && {follow}', check=False)
        meta['windows'] = win
        cmd = ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-y']
        for k in ('console', 'gz', 'rviz'):
            cmd += ['-f', 'x11grab', '-window_id', win[k][0], '-framerate', str(FPS), '-draw_mouse', '0', '-i', ':0']
        for i, k in enumerate(('console', 'gz', 'rviz')):
            cmd += ['-map', f'{i}:v', '-c:v', 'libx264', '-preset', 'ultrafast', '-crf', '14', f'{run}/{k}.mkv']
        t0 = time.time()
        ffmpeg = subprocess.Popen(cmd, env={**os.environ, 'DISPLAY': ':0'}, stdin=subprocess.PIPE)
        print(f'recording into {run} (max {a.max_time:.0f} s)')
        with open(f'{run}/events.jsonl', 'w') as log:
            refollow, done_at, seen = 4.0, None, {}
            while True:
                time.sleep(0.5)
                t = time.time() - t0
                if refollow and t > refollow:   # the GUI may drop the first request while loading
                    sh(f'cd {DRD_WS} && {follow}', check=False)
                    refollow = refollow + 4 if refollow < 12 else None
                s = slim(stream.latest, t)
                log.write(json.dumps(s) + '\n')
                ev = events_of([s]) if s['budget'] else {}
                seen.update({k: t for k in ev if k not in seen})
                fail_wanted = bool(meta['scenario_def']['args'].get('fail_master_after'))
                complete = ('on_station' in seen and ('fail' in seen or not fail_wanted)
                            and ('arrival' in seen or t - seen['on_station'] > 40))
                if done_at is None and complete:
                    done_at = t + a.tail
                    print(f'events complete at {t:.0f} s, recording {a.tail:.0f} s more')
                if (done_at and t > done_at) or t > a.max_time or ffmpeg.poll() is not None:
                    break
    finally:
        if ffmpeg and ffmpeg.poll() is None:
            ffmpeg.communicate(b'q', timeout=30)
        if chrome:
            os.killpg(chrome.pid, signal.SIGTERM)
        with open(f'{run}/meta.json', 'w') as f:
            json.dump(meta, f, indent=1)
        if not a.keep:
            print('stopping the simulation:', api('/api/stop', {}).get('message'))
    return run


# -- compose ----------------------------------------------------------------------------------------

def fmt(v, d=1):
    return '–' if v is None else f'{v:.{d}f}'


def med(xs):
    xs = [x for x in xs if x is not None]
    return statistics.median(xs) if xs else None


def events_of(samples):
    """Wall times (s into the recording) at which the mission events first appear in the budget."""
    ev = {}
    for s in samples:
        b = s['budget'] or {}
        if b.get('elapsed') is None:
            continue
        ev.setdefault('cue', s['t'])
        for k in ('first_fix', 'on_station', 'arrival', 'fail'):
            if b.get(k) is not None:
                ev.setdefault(k, s['t'])
    return ev


def window(samples, a, b, fixes=False):
    """Samples between a and b; fixes=True: only those with a bearing fix (not radar alone)."""
    return [s for s in samples if a <= s['t'] <= b and not (fixes and s['source'] in (None, '', 'radar'))]


def captions(samples, ev, meta):
    """[(start, caption at the event, caption after it)], in time order."""
    sc = meta['scenario_def']['args']
    first = next((s for s in samples if s['budget'] and s['budget'].get('elapsed') is not None), None)
    b0 = (first or {}).get('budget') or {}
    spread = sc.get('spread_deg', 75)
    out = [(0.0, None, 'Radar-free: the master patrols 250 m out at 70 m, its camera sweeping the threat sector'
            if sc.get('patrol') else 'Standby: drones on their docks, the ground radar scans out to 2 km')]
    if 'cue' in ev:
        t = ev['cue']
        rr = med(s['r95_radar'] for s in window(samples, t, t + 6))
        if b0.get('source') == 'radar' or (b0.get('source') == 'fusion' and rr):   # 'fusion': older runs
            at = f'Radar cue at {fmt(b0.get("R_det"), 0)} m (radar alone r95 ≈ {fmt(rr, 0)} m) → the drones scramble from their docks'
        else:
            at = (f'The master\'s camera detects the target {fmt(b0.get("R_det"), 0)} m from the asset: '
                  'track from one bearing + target size → slaves dispatched')
        sep = 'co-located, only 5° apart' if spread < 20 else f'{spread}° apart'
        out.append((t, at, f'Drones climb and fly to stations 150 m from the target, {sep}, cameras on the cue'))
    if 'first_fix' in ev:
        t = ev['first_fix']
        w = window(samples, t, t + 10, fixes=True)
        rr = med(s['r95_radar'] for s in w)
        n = max((s['n'] or 0) for s in w) if w else 0
        at = (f'Cooperative fix: bearings of {n} drones triangulated → r95 {fmt(med(s["r95"] for s in w))} m'
              + (f' (radar alone {fmt(rr, 0)} m)' if rr else ''))
        out.append((t, at, 'Tracking: the fix (orange, r95 sphere) follows the target · rays = each drone\'s bearing'))
    if 'fail' in ev:
        t = ev['fail']
        w = window(samples, t + 5, t + 30, fixes=True)
        out.append((t, 'Master drone0 fails and lands → drone1 takes over the fusion from its mirrored track',
                    f'Two drones left: r95 {fmt(med(s["r95"] for s in w))} m, error {fmt(med(s["err"] for s in w))} m'))
    for k in ('on_station', 'arrival'):
        if k not in ev:
            continue
        t = ev[k]
        w = window(samples, t, t + 15, fixes=True)
        if k == 'on_station':
            at = (f'Formation on station: r95 {fmt(med(s["r95"] for s in w))} m, '
                  f'error vs truth {fmt(med(s["err"] for s in w))} m')
        else:
            dt = t - ev['first_fix'] if 'first_fix' in ev else None
            at = 'The target reaches the protected asset' + (f', {dt:.0f} s after the first cooperative fix' if dt and dt > 0 else '')
            if 'on_station' not in ev or ev['on_station'] > t:
                out.append((t, at, 'The drones close in on their stations 150 m around the target'))
                continue
        out.append((t, at, at))
    merged = []
    for c in sorted(out, key=lambda c: c[0]):   # events a few s apart share one readable caption
        if merged and merged[-1][1] and c[1] and c[0] - merged[-1][0] < 8:
            merged[-1] = (merged[-1][0], f'{merged[-1][1]} · {c[1]}', c[2])
        else:
            merged.append(c)
    return merged


def segments(samples, ev, caps, end):
    """[(a, b, speed, caption)]: 1x around events, faster in between."""
    pre, post = 3.0, 11.0
    marks = sorted({0.0, end, *(max(0.0, t - pre) for t in ev.values()), *(min(end, t + post) for t in ev.values())})
    out = []
    for a, b in zip(marks, marks[1:]):
        if b - a < 0.3:
            continue
        near = any(t - pre <= a + 0.01 and b <= t + post + 0.01 for t in ev.values())
        speed = 1 if near or b - a < 6 else (4 if a < ev.get('cue', end) else 3)
        cap = caps[0][2]
        for t, at, after in caps:
            if t - pre <= a + 0.01:
                cap = at if (at and a < t + post - 0.01) else after
        if out and out[-1][2] == speed and out[-1][3] == cap:
            out[-1] = (out[-1][0], b, speed, cap)
        else:
            out.append((a, b, speed, cap))
    return out


def wrap(d, text, fnt, width):
    lines, cur = [], ''
    for word in text.split():
        trial = f'{cur} {word}'.strip()
        if textlength(d, trial, fnt) > width and cur:
            lines.append(cur)
            cur = word
        else:
            cur = trial
    return lines + [cur]


def caption_png(path, text, speed):
    img = Image.new('RGBA', (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    f = font(25, 'Medium')
    lines = wrap(d, text, f, 800)
    h = 22 + 36 * len(lines)
    x0, x1, y1 = 40, 880, H - 62
    d.rounded_rectangle((x0, y1 - h, x1, y1), 10, fill=(13, 16, 21, 225), outline=ACCENT + (255,), width=2)
    for i, line in enumerate(lines):
        draw(d, (x0 + 18, y1 - h + 11 + 36 * i), line, f, FG)
    if speed != 1:
        tag = f'▶▶ ×{speed}'
        tw = textlength(d, tag, font(22, 'Bold'))
        d.rounded_rectangle((x1 - tw - 24, y1 - h - 40, x1, y1 - h - 6), 8, fill=ACCENT + (235,))
        draw(d, (x1 - tw - 12, y1 - h - 38), tag, font(22, 'Bold'), BG)
    img.save(path)


def frame_png(path, meta):
    """Header band and panel tags over the three captures (transparent elsewhere)."""
    sc = meta['scenario'].upper()
    img = Image.new('RGBA', (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    d.rectangle((0, 0, W, HEADER - 1), fill=BG + (255,))
    d.line((0, HEADER - 1, W, HEADER - 1), fill=(45, 52, 64), width=1)
    draw(d, (24, 9), 'Cooperative multi-drone 3D localization of a hostile drone', font(26, 'SemiBold'), FG)
    draw(d, (24, 41), f'{sc} · {meta["scenario_def"]["title"]}', font(18), ACCENT)
    right = f'Gazebo Harmonic · PX4 SITL v1.17 · ROS 2 Jazzy · {meta["args"]["n"]} drones · GNSS {meta["args"]["gnss"].upper()}'
    draw(d, (W - 24 - textlength(d, right, font(18)), 24), right, font(18), MUTED)
    d.line((1280, HEADER, 1280, H), fill=(45, 52, 64), width=2)
    d.line((1280, HEADER + PANEL[1], W, HEADER + PANEL[1]), fill=(45, 52, 64), width=2)
    for y, tag in ((HEADER + 8, 'Gazebo: PX4 SITL drone0 (master), chase camera'),
                   (HEADER + PANEL[1] + 8, 'RViz2: ROS 2 markers (rays, fix, radar, site)')):
        tw = textlength(d, tag, font(17, 'Medium'))
        d.rounded_rectangle((1290, y, 1290 + tw + 20, y + 28), 6, fill=(13, 16, 21, 210))
        draw(d, (1300, y + 3), tag, font(17, 'Medium'), FG)
    img.save(path)


def card_png(path, title, sub, lines, foot):
    img = Image.new('RGB', (W, H), BG)
    d = ImageDraw.Draw(img)
    d.ellipse((140, 150, 196, 206), outline=ACCENT, width=5)
    d.ellipse((160, 170, 176, 186), fill=(255, 140, 26))
    draw(d, (230, 140), title, font(52, 'SemiBold'), FG)
    y = 230
    for line in wrap(d, sub, font(30), 1500):
        draw(d, (232, y), line, font(30), ACCENT)
        y += 44
    y += 30
    for line in lines:
        for i, part in enumerate(wrap(d, line, font(28), 1420)):
            if i == 0:
                d.ellipse((236, y + 15, 246, y + 25), fill=MUTED)
            draw(d, (268, y), part, font(28), FG)
            y += 42
        y += 12
    draw(d, (232, H - 110), foot, font(22), MUTED)
    img.save(path)


def results(samples, ev):
    b = next((s['budget'] for s in reversed(samples) if s['budget'] and s['budget'].get('elapsed') is not None), {}) or {}
    t1 = ev.get('on_station', ev.get('first_fix', 0))
    w = [s for s in samples if s['t'] >= t1 and s['source'] not in (None, 'radar')]
    r95 = sorted(s['r95'] for s in w if s['r95'] is not None)
    err = [s['err'] for s in w]
    cov = next((s['cov'] for s in reversed(samples) if s['cov'] is not None), None)
    rr = med(s['r95_radar'] for s in window(samples, ev.get('cue', 0), ev.get('cue', 0) + 8))
    out = []
    if b.get('source'):
        radar_cue = b['source'] == 'radar' or (b['source'] == 'fusion' and rr)   # 'fusion': older runs
        out.append(f'Cue from the {"radar" if radar_cue else "master camera"} at {fmt(b.get("R_det"), 0)} m'
                   + (f' (radar alone: r95 ≈ {fmt(rr, 0)} m)' if rr else '')
                   + (f'; slide-7 time budget T_rem ≈ {fmt(b.get("T_rem"), 0)} s' if b.get('T_rem') is not None else ''))
    if b.get('first_fix') is not None:
        tail = (f', {fmt(b["arrival"] - b["first_fix"], 0)} s before the target reached the asset'
                if b.get('arrival') is not None and b['arrival'] > b['first_fix'] else '')
        out.append(f'First cooperative fix (≥ 2 drones, r95 < 10 m) {fmt(b["first_fix"], 0)} s after the cue{tail}')
    if r95:
        lo, hi = r95[int(0.05 * (len(r95) - 1))], r95[int(0.95 * (len(r95) - 1))]
        out.append(f'Cooperative fix{" on station" if "on_station" in ev else ""}: r95 {fmt(med(r95))} m '
                   f'(5–95 %: {fmt(lo)}–{fmt(hi)} m), error vs truth {fmt(med(err))} m (median)'
                   + (f', {cov * 100:.0f} % of fixes inside their r95' if cov is not None else ''))
    if 'fail' in ev:
        out.append('Master loss: drone1 took over the fusion; localization continued with two drones')
    out.append('Theory (deck): cooperative r95 ≈ 2.4 m with 3 observers at 150 m, RTK; radar only ≈ 54 m at 1 km')
    return out


def run_ff(args):
    subprocess.run(['ffmpeg', '-hide_banner', '-loglevel', 'error', '-y', *args], check=True)


def compose(run):
    meta = json.load(open(f'{run}/meta.json'))
    samples = [json.loads(line) for line in open(f'{run}/events.jsonl')]
    end = samples[-1]['t']
    ev = events_of(samples)
    caps = captions(samples, ev, meta)
    segs = segments(samples, ev, caps, end)
    work = f'{run}/compose'
    os.makedirs(work, exist_ok=True)
    print('events (s into the recording):', {k: round(v, 1) for k, v in ev.items()})

    # 1) the three captures side by side, real time
    win = meta['windows']
    def crop(k, table):
        wh = tuple(win[k][1:])
        c = table.get(wh)
        fit = f'scale={PANEL[0]}:{PANEL[1]}:force_original_aspect_ratio=decrease,pad={PANEL[0]}:{PANEL[1]}:-1:-1:color=0x0d1015'
        return (f'crop={c[0]}:{c[1]}:{c[2]}:{c[3]},scale={PANEL[0]}:{PANEL[1]}' if c else fit)
    frame_png(f'{work}/frame.png', meta)
    cw, ch = win['console'][1:]
    graph = (f'color=c=0x0d1015:s={W}x{H}:r={FPS}[bg];'
             f'[0:v]fps={FPS},setpts=PTS-STARTPTS,crop={min(cw, 1280)}:{min(ch, H - HEADER)}:0:0[c];'
             f'[1:v]fps={FPS},setpts=PTS-STARTPTS,{crop("gz", GZ_CROP)}[g];'
             f'[2:v]fps={FPS},setpts=PTS-STARTPTS,{crop("rviz", RVIZ_CROP)}[r];'
             f'[bg][c]overlay=0:{HEADER}:shortest=1[a];[a][g]overlay=1280:{HEADER}[b];'
             f'[b][r]overlay=1280:{HEADER + PANEL[1]}[d];[d][3:v]overlay=0:0:shortest=1,format=yuv420p')
    print('composing the side-by-side view…')
    run_ff(['-i', f'{run}/console.mkv', '-i', f'{run}/gz.mkv', '-i', f'{run}/rviz.mkv',
            '-loop', '1', '-i', f'{work}/frame.png', '-filter_complex', graph,
            '-c:v', 'libx264', '-preset', 'fast', '-crf', '15', '-r', str(FPS), f'{work}/base.mkv'])

    # 2) cut into segments with captions and speed-ups, 3) title and results cards
    enc = ['-c:v', 'libx264', '-preset', 'slow', '-crf', '20', '-pix_fmt', 'yuv420p', '-r', str(FPS),
           '-video_track_timescale', '30000']
    parts = []
    sc = meta['scenario_def']
    stamp = time.strftime('%Y-%m-%d', time.localtime(os.path.getmtime(f'{run}/events.jsonl')))
    card_png(f'{work}/title.png', 'Cooperative 3D localization of a hostile drone',
             f'Scenario {meta["scenario"].upper()}: {sc["title"]}',
             [sc['summary'],
              f'{meta["args"]["n"]} PX4 x500 drones with gimbal cameras (Gazebo Harmonic, PX4 SITL v1.17, ROS 2 Jazzy); '
              f'GNSS {meta["args"]["gnss"].upper()}, heading 0.4°, gimbal 0.2°, boresight 0.15°, 20 ms sync',
              'Left: web console (3D view + live metrics). Right: Gazebo chase camera on the master, RViz2.'],
             f'Simulation recorded {stamp} · quiet phases sped up (marked ×3 / ×4)')
    card_png(f'{work}/results.png', 'Results of this run', f'Scenario {meta["scenario"].upper()}: {sc["title"]}',
             results(samples, ev), 'One run: coverage of r95 is a many-run statistic (errors are slowly varying biases)')
    for name, secs in (('title', 7), ('results', 12)):
        run_ff(['-loop', '1', '-framerate', str(FPS), '-t', str(secs), '-i', f'{work}/{name}.png',
                '-vf', f'fade=in:0:15,fade=out:st={secs - 0.6}:d=0.6', *enc, f'{work}/{name}.mp4'])
    parts.append(f'{work}/title.mp4')
    for i, (a, b, speed, cap) in enumerate(segs):
        caption_png(f'{work}/cap{i}.png', cap, speed)
        print(f'  {a:6.1f}–{b:6.1f} s ×{speed}  {cap}')
        run_ff(['-ss', f'{a:.2f}', '-to', f'{b:.2f}', '-i', f'{work}/base.mkv', '-loop', '1', '-i', f'{work}/cap{i}.png',
                '-filter_complex', f'[0:v]setpts=(PTS-STARTPTS)/{speed},fps={FPS}[v];[v][1:v]overlay=0:0:shortest=1',
                *enc, f'{work}/seg{i:02d}.mp4'])
        parts.append(f'{work}/seg{i:02d}.mp4')
    parts.append(f'{work}/results.mp4')
    with open(f'{work}/parts.txt', 'w') as f:
        f.writelines(f"file '{p}'\n" for p in parts)
    os.makedirs(f'{DRD_WS}/videos', exist_ok=True)
    out = f'{DRD_WS}/videos/{meta["scenario"]}_overview_{os.path.basename(run).split("_" + meta["scenario"])[0]}.mp4'
    run_ff(['-f', 'concat', '-safe', '0', '-i', f'{work}/parts.txt', '-c', 'copy', '-movflags', '+faststart', out])
    dur = float(sh(f'ffprobe -v error -show_entries format=duration -of csv=p=0 {out}'))
    print(f'video: {out} ({dur:.0f} s, {os.path.getsize(out) / 1e6:.0f} MB)')
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('scenario', nargs='?', default='s1', help='s1..s5 (default s1)')
    p.add_argument('--n', type=int, default=3)
    p.add_argument('--gnss', default='rtk')
    p.add_argument('--target-delay', type=float, default=40.0,
                   help='s before the target trajectory starts (time to show the standby; 0 = scenario default)')
    p.add_argument('--tail', type=float, default=25.0, help='s recorded after the last event')
    p.add_argument('--max-time', type=float, default=420.0, help='recording limit, s')
    p.add_argument('--keep', action='store_true', help='leave the simulation running afterwards')
    p.add_argument('--compose', metavar='RUN', help='only compose an existing recording (logs/video/<run>)')
    a = p.parse_args()
    sys.stdout.reconfigure(line_buffering=True)
    compose(os.path.abspath(a.compose) if a.compose else record(a))


if __name__ == '__main__':
    main()
