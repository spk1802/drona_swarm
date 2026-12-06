#!/usr/bin/env python3
"""Turn sweep_results.csv into decisions.  Plain python, runs on the host or in the container.

    python3 analyse.py                       # all setups in sweep_results.csv
    python3 analyse.py --z 4.4 --margin 1.3  # marker-size advice for 4.4 m worst-case distance, 30 % margin

What it prints (and saves to sweep_report.txt)
 1. per setup: every setting, PASS/FAIL and why, best (lowest-latency passing) setting highlighted
 2. matrix: setting x setup, so you can see which settings work for ALL of your markers
 3. smallest reliably detectable marker in PIXELS (plain vs gear) and what diameter that means for each camera
    setting at --z metres  -> the marker size to put on the drone
 4. cost of the gear: extra WhyCon time, CPU, and extra marker size compared with plain

PASS = recall >= --min-recall (all markers found in nearly every frame), spurious detections <= --max-spurious,
identification >= --min-id (gear only), fps >= --fps-frac of requested, <= --max-drop % frames without a result.
Latency used for ranking = e2e mean (camera stamp -> result) + half the exposure when it is fixed (the stamp is
mid-exposure; with auto exposure the exposure is unknown and left out).
"""
import argparse
import csv
import math
import os
from collections import defaultdict

HERE = os.path.dirname(os.path.realpath(__file__))


def f(x, d=float('nan')):
    try:
        return float(x)
    except (TypeError, ValueError):
        return d


def load(path):
    with open(path) as fh:
        rows = [r for r in csv.DictReader(fh)]
    out = []
    for r in rows:
        if r['status'] != 'ok':
            r['_ok'] = False
            out.append(r)
            continue
        for k in ('gear', 'diameter_cm', 'distance_m', 'markers', 'width', 'height', 'req_fps', 'exposure', 'fps',
                  'recall', 'spurious', 'ids_ok', 'drop_pct', 'E_mean', 'E_p95', 'A_mean', 'B_mean', 'B_p95',
                  'size_px', 'jit_z_mm', 'jit_xy_mm', 'cpu_pct', 'fx', 'found', 'interval_p95'):
            r[k] = f(r.get(k))
        r['_ok'] = True
        out.append(r)
    return out


def exposure_ms(r):
    e = r['exposure']
    if e < 0:
        return 0.0
    return e / 1000 if r['stream'] == 'ir' else e / 10


def latency(r):
    return r['E_mean'] + exposure_ms(r) / 2


def judge(r, a):
    """(detect_ok, pass, reasons)"""
    why = []
    if not r['_ok']:
        return False, False, ['no frames']
    if r['recall'] < a.min_recall:
        why.append(f"recall {100 * r['recall']:.0f}%")
    if r['spurious'] > a.max_spurious:
        why.append(f"spurious {r['spurious']:.2f}/frame")
    if r['gear'] and not (r['ids_ok'] >= a.min_id):
        why.append(f"id {100 * (0 if math.isnan(r['ids_ok']) else r['ids_ok']):.0f}%")
    detect = not why
    if r['fps'] < a.fps_frac * r['req_fps']:
        why.append(f"fps {r['fps']:.0f}/{r['req_fps']:.0f}")
    if r['drop_pct'] > a.max_drop:
        why.append(f"drops {r['drop_pct']:.0f}%")
    return detect, not why, why


def idtxt(r):
    return '-' if math.isnan(r['ids_ok']) else f"{100 * r['ids_ok']:.0f}%"


def px_diam(r):
    return r['fx'] * r['diameter_cm'] / 100 / r['distance_m']


def min_px(rows, a):
    """Smallest marker pixel diameter above which at least 95 % of runs detect reliably."""
    pts = sorted((px_diam(r), r['_detect']) for r in rows if r['_ok'] and not math.isnan(px_diam(r)))
    if not pts:
        return None
    best = None
    for i in range(len(pts)):
        tail = pts[i:]
        if sum(1 for _, ok in tail if ok) / len(tail) >= 0.95 and tail[0][1]:
            best = pts[i][0]
            break
    return best


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--csv', default=os.path.join(HERE, 'sweep_results.csv'))
    p.add_argument('--min-recall', type=float, default=0.98)
    p.add_argument('--min-id', type=float, default=0.98)
    p.add_argument('--max-spurious', type=float, default=0.05)
    p.add_argument('--fps-frac', type=float, default=0.85)
    p.add_argument('--max-drop', type=float, default=5.0)
    p.add_argument('--z', type=float, default=4.4,
                   help='worst-case camera-to-drone distance (m): 12 ft = 3.66 m straight down, ~4.4 m at the corner of a 3.5 m arena')
    p.add_argument('--margin', type=float, default=1.25, help='safety factor on the minimum pixel size')
    a = p.parse_args()

    rows = load(a.csv)
    if not rows:
        raise SystemExit('No data.')
    for r in rows:
        r['_detect'], r['_pass'], r['_why'] = judge(r, a)
    out = []
    P = out.append
    setups = sorted({r['setup'] for r in rows})

    for s in setups:
        sr = [r for r in rows if r['setup'] == s]
        r0 = next(r for r in sr if r['_ok']) if any(r['_ok'] for r in sr) else sr[0]
        P(f"\n=== {s}: {'gear (identify)' if r0['gear'] else 'plain'}, {r0['diameter_cm']:.0f} cm, "
          f"{r0['distance_m']:.1f} m, {int(r0['markers'])} markers ===")
        P(f"{'setting':<30}{'fps':>5}{'recall':>8}{'id':>6}{'px dia':>7}{'e2e ms':>8}{'p95':>6}{'B ms':>6}{'cpu%':>6}  verdict")
        passing = sorted((r for r in sr if r['_pass']), key=latency)
        best = passing[0] if passing else None
        for r in sorted(sr, key=lambda r: (r['stream'], -r['width'], -r['req_fps'], r['exposure'])):
            if not r['_ok']:
                P(f"{r['name']:<30}  no frames (profile not supported?)")
                continue
            tag = 'PASS' if r['_pass'] else 'fail: ' + ', '.join(r['_why'])
            if r is best:
                tag = 'PASS  <== best'
            P(f"{r['name']:<30}{r['fps']:>5.0f}{100 * r['recall']:>7.0f}%"
              f"{(idtxt(r) if r['gear'] else '-'):>6}"
              f"{px_diam(r):>7.1f}{latency(r):>8.1f}{r['E_p95']:>6.0f}{r['B_mean']:>6.1f}{r['cpu_pct']:>6.0f}  {tag}")
        if best:
            P(f"-> best: {best['name']}  latency {latency(best):.1f} ms (p95 {best['E_p95']:.0f}), "
              f"{best['fps']:.0f} fps, WhyCon {best['B_mean']:.1f} ms, {best['cpu_pct']:.0f}% of one core")
            ok = len(passing)
            P(f"   {ok} of {len(sr)} settings pass; the next best: " +
              ', '.join(f"{r['name']} ({latency(r):.0f} ms)" for r in passing[1:4]))
        else:
            detect = sorted((r for r in sr if r['_detect']), key=latency)
            P('-> NO setting passes for this setup. ' +
              (f"Detection alone works at {detect[0]['name']} but fps/drops fail." if detect
               else 'Markers too small/far for every setting: use a bigger marker or a higher resolution.'))

    if len(setups) > 1:
        P('\n=== which settings work for every setup (recall%, [id%]; * = PASS) ===')
        names = sorted({r['name'] for r in rows}, key=lambda n: (n.split('_')[0], n))
        P(f"{'setting':<30}" + ''.join(f'{s:>16}' for s in setups) + '   all pass  latency')
        for n in names:
            cells, allp, lats = [], True, []
            for s in setups:
                m = [r for r in rows if r['setup'] == s and r['name'] == n]
                if not m or not m[0]['_ok']:
                    cells.append('-')
                    allp = False
                    continue
                r = m[0]
                c = f"{100 * r['recall']:.0f}" + (f"/{100 * r['ids_ok']:.0f}" if r['gear'] else '') + ('*' if r['_pass'] else '')
                cells.append(c)
                allp &= r['_pass']
                lats.append(latency(r))
            P(f'{n:<30}' + ''.join(f'{c:>16}' for c in cells) + f"   {'YES' if allp else '':<8}"
              + (f' {max(lats):.0f} ms' if lats else ''))
        both = [n for n in names if all(any(r['setup'] == s and r['name'] == n and r['_pass'] for r in rows) for s in setups)]
        if both:
            best = min(both, key=lambda n: max(latency(r) for r in rows if r['name'] == n))
            P(f'-> lowest-latency setting that passes ALL setups: {best}')
        else:
            P('-> no single setting passes all setups; choose by the marker you will actually use (section 1).')

    P(f'\n=== smallest marker that is detected reliably (pixel diameter of the black ring) ===')
    thr = {}
    for gear, label in ((0, 'plain'), (1, 'gear')):
        g = [r for r in rows if r['gear'] == gear and r['exposure'] < 0]
        if not g:
            continue
        m = min_px(g, a)
        thr[gear] = m
        sizes = sorted({f"{r['diameter_cm']:.0f} cm" for r in g})
        P(f"{label:<6} tested {', '.join(sizes)} at {g[0]['distance_m']:.1f} m: "
          + (f'reliable from about {m:.1f} px; with margin {a.margin:.2f}: design for >= {m * a.margin:.1f} px'
             if m else 'never reliable in these tests (all failed or no camera_info)'))
    if thr:
        P(f"\nMarker diameter needed at {a.z:.1f} m  (= px * Z / fx; fx = focal length in pixels of that setting)")
        P(f"{'setting':<30}{'fx px':>7}" + ''.join(f"{l + ' cm':>12}" for l, g in (('plain', 0), ('gear', 1)) if g in thr)
          + '   best latency seen')
        seen = {}
        for r in rows:
            if r['_ok'] and not math.isnan(r['fx']):
                seen.setdefault(f"{r['stream']}_{int(r['width'])}x{int(r['height'])}@{int(r['req_fps'])}", r)
        for n, r in sorted(seen.items()):
            cells = ''
            for gear in (0, 1):
                if gear in thr and thr[gear]:
                    cells += f"{100 * thr[gear] * a.margin * a.z / r['fx']:>12.1f}"
                elif gear in thr:
                    cells += f"{'n/a':>12}"
            lat = [latency(x) for x in rows if x['_ok'] and x['_pass'] and x['name'].startswith(n)]
            P(f"{n:<30}{r['fx']:>7.0f}{cells}   " + (f'{min(lat):.0f} ms' if lat else '(no passing run)'))

    P('\n=== cost of identification (gear) vs plain ===')
    pairs = []
    for r in rows:
        if r['_ok'] and r['gear'] and r['_pass'] and r['exposure'] < 0:
            m = [q for q in rows if q['_ok'] and q['_pass'] and not q['gear'] and q['name'] == r['name']
                 and q['diameter_cm'] == r['diameter_cm']]
            if m:
                pairs.append((r, m[0]))
    if pairs:
        d = lambda fn: sum(fn(g) - fn(pl) for g, pl in pairs) / len(pairs)
        P(f'over {len(pairs)} matched (setting, diameter) pairs:')
        P(f"  WhyCon time B      {d(lambda r: r['B_mean']):+6.2f} ms   (decoding the gear every frame)")
        P(f"  e2e latency        {d(lambda r: r['E_mean']):+6.2f} ms")
        P(f"  CPU                {d(lambda r: r['cpu_pct']):+6.1f} % of one core")
        P(f"  recall             {100 * d(lambda r: r['recall']):+6.1f} points")
    else:
        P('no matched plain/gear pairs yet (same setting and diameter in both).')
    bp = min((latency(r) for r in rows if r['_pass'] and not r['gear']), default=None)
    bg = min((latency(r) for r in rows if r['_pass'] and r['gear']), default=None)
    P(f"best passing latency: plain {'-' if bp is None else f'{bp:.1f} ms'}, gear {'-' if bg is None else f'{bg:.1f} ms'}")
    if 0 in thr and 1 in thr and thr[0] and thr[1]:
        P(f"minimum marker: plain {thr[0]:.1f} px vs gear {thr[1]:.1f} px  ->  gear needs a "
          f"{thr[1] / thr[0]:.2f}x larger marker for the same camera setting")
    P('Plain markers also need your own identification step later: add its latency to the plain figures.')

    text = '\n'.join(out)
    print(text)
    with open(os.path.join(HERE, 'sweep_report.txt'), 'w') as fh:
        fh.write(text + '\n')


if __name__ == '__main__':
    main()
