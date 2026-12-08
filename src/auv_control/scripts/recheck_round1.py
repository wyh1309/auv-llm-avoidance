#!/usr/bin/env python3
"""Re-score logs/t10_responses_round1 with the textbook overshoot definition.

The round-1 run scored pitch as 31.76% overshoot and FAIL.  That number is an
artifact of normalising the peak excursion against the *commanded amplitude*
while measuring it from the *pre-step mean*:

    bad  = (peak - initial_mean - amplitude) / amplitude

That only equals overshoot when the axis is at equilibrium when the step
arrives, i.e. initial_mean == baseline_target.  Pitch was still winding its
integral out at t=5 (initial_mean = -0.034 rad, not 0), so the travel from
-0.034 to +0.0975 is 0.1318 and "exceeds" the 0.1 command by 32% even though
the response never crosses the setpoint at all.

Overshoot has to be measured as excursion *past the setpoint*, normalised by
the step the system actually saw:

    overshoot = max(0, dir*(peak - target)) / |target - initial_mean|

This matches the repo's own original `peak_overshoot_beyond_command` column,
which measured peak relative to the command value.
"""
import csv
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
RUNS = {'baseline': ROOT / 'logs' / 't10_responses',
        'round1': ROOT / 'logs' / 't10_responses_round1'}

# axis -> (column, amplitude, baseline_target, ss band, overshoot lim, settle lim)
CASES = {
    'depth': ('z', 0.2, -40.0, 0.05, 0.10, 8.0),
    'roll': ('roll', 0.1, 0.0, math.radians(1), 0.15, 6.0),
    'pitch': ('pitch', 0.1, 0.0, math.radians(1), 0.15, 6.0),
    'yaw': ('yaw', 0.1, 0.0, math.radians(2), 0.20, 8.0),
}
STEP_T = 5.0


def load(run, axis):
    d = RUNS[run] / axis
    for name in (f'{axis}_step.odom.csv', f'{axis}_step.csv'):
        p = d / name
        if p.exists():
            rows = list(csv.DictReader(p.open()))
            if rows and 't' in rows[0]:
                return rows, p
    raise FileNotFoundError(d)


def score(run, axis):
    col, amp, base, band, over_lim, settle_lim = CASES[axis]
    rows, path = load(run, axis)
    data = [(float(r['t']), float(r[col])) for r in rows]
    target = base + amp
    direction = 1.0 if amp > 0 else -1.0

    pre = [v for t, v in data if 0.5 <= t < 4.8]
    post = [v for t, v in data if 10.0 <= t <= 12.0]
    initial, final = sum(pre) / len(pre), sum(post) / len(post)
    travel = abs(target - initial)

    peak = max((direction * v, t) for t, v in data if t >= STEP_T)
    peak_v, peak_t = direction * peak[0], peak[1]
    overshoot = max(0.0, direction * (peak_v - target)) / travel

    settle = None
    for t, v in reversed(data):
        if t < STEP_T:
            break
        if abs(v - target) > band:
            settle = t - STEP_T
            break

    ok_ss = abs(final - target) < band
    ok_over = overshoot < over_lim
    ok_settle = settle is not None and settle < settle_lim
    return {'initial': initial, 'final': final, 'err': final - target,
            'travel': travel, 'peak': peak_v, 'peak_t': peak_t - STEP_T,
            'overshoot': overshoot, 'settle': settle,
            'ok': ok_ss and ok_over and ok_settle,
            'ok_ss': ok_ss, 'ok_over': ok_over, 'ok_settle': ok_settle,
            'band': band, 'over_lim': over_lim, 'settle_lim': settle_lim}


def main():
    for run in ('baseline', 'round1'):
        print(f"=== {run} ===")
        print(f"{'axis':<7}{'initial':>11}{'final':>11}{'ss err':>10}{'band':>9} ok"
              f"{'peak':>10}{'@t':>7}{'over':>8}{'lim':>6} ok"
              f"{'settle':>8}{'lim':>5} ok  verdict")
        for axis in CASES:
            try:
                r = score(run, axis)
            except FileNotFoundError:
                print(f"{axis:<7}  (no data)")
                continue
            s = ' never' if r['settle'] is None else f"{r['settle']:5.2f}s"
            print(f"{axis:<7}{r['initial']:>11.5f}{r['final']:>11.5f}"
                  f"{r['err']:>+10.5f}{r['band']:>9.5f} "
                  f"{'OK' if r['ok_ss'] else 'NG'}"
                  f"{r['peak']:>10.5f}{r['peak_t']:>7.2f}"
                  f"{r['overshoot'] * 100:>+7.2f}%{r['over_lim'] * 100:>5.0f}% "
                  f"{'OK' if r['ok_over'] else 'NG'}"
                  f"{s:>8}{r['settle_lim']:>4.0f}s "
                  f"{'OK' if r['ok_settle'] else 'NG'}  "
                  f"{'PASS' if r['ok'] else 'FAIL'}")
        print()


if __name__ == '__main__':
    main()
