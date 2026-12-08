#!/usr/bin/env python3
"""Independent re-score of logs/t10_responses_round2, and a check on the
pre-step baseline window.

round2 lengthened the pre-step wait to 12 s so each axis reaches equilibrium
before the step.  But the "initial value" is still a mean over 0.5 s ->
step_after-0.2 s, i.e. the WHOLE pre-step period, which averages in the spawn
transient instead of reporting the equilibrium the step departs from.  Pitch
converges -0.074 -> -0.00042 rad over those 12 s, so the long-window mean reads
-0.0178 rad (-1.02 deg) while the actual state at the step is -0.024 deg.

That inflates `travel = |target - initial|` and therefore deflates the
overshoot denominator.  This script recomputes every axis both ways to show
whether any verdict depends on the choice.
"""
import csv
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
RUN = ROOT / 'logs' / 't10_responses_round2'
STEP_T = 12.0
T_END = 32.0

# axis -> (column, amplitude, baseline_target, ss band, overshoot lim, settle lim)
CASES = {
    'depth': ('z', 0.2, -40.0, 0.05, 0.10, 8.0),
    'roll': ('roll', 0.1, 0.0, math.radians(1), 0.15, 6.0),
    'pitch': ('pitch', 0.1, 0.0, math.radians(1), 0.15, 6.0),
    'yaw': ('yaw', 0.1, 0.0, math.radians(2), 0.20, 8.0),
}


def score(axis, pre_mode):
    col, amp, base, band, over_lim, settle_lim = CASES[axis]
    rows = list(csv.DictReader((RUN / axis / f'{axis}_step.odom.csv').open()))
    data = [(float(r['t']), float(r[col])) for r in rows]
    target = base + amp
    direction = 1.0 if amp > 0 else -1.0

    if pre_mode == 'long':          # what round2 reports: whole pre-step period
        pre = [v for t, v in data if 0.5 <= t < STEP_T - 0.2]
    else:                           # equilibrium: last 2 s before the step
        pre = [v for t, v in data if STEP_T - 2.0 <= t < STEP_T - 0.02]
    initial = sum(pre) / len(pre)
    final = sum(v for t, v in data if t >= T_END - 2.0) / \
        len([v for t, v in data if t >= T_END - 2.0])
    travel = abs(target - initial)

    pk = max(((direction * v, t) for t, v in data if t >= STEP_T))
    peak, peak_t = direction * pk[0], pk[1] - STEP_T
    overshoot = max(0.0, direction * (peak - target)) / travel

    settle = None
    for t, v in reversed(data):
        if t < STEP_T:
            break
        if abs(v - target) > band:
            settle = t - STEP_T
            break

    ok = (abs(final - target) < band and overshoot < over_lim
          and settle is not None and settle < settle_lim)
    return {'initial': initial, 'final': final, 'err': final - target,
            'travel': travel, 'peak': peak, 'peak_t': peak_t,
            'overshoot': overshoot, 'settle': settle, 'ok': ok,
            'band': band, 'over_lim': over_lim, 'settle_lim': settle_lim}


def main():
    for mode, label in (('long', 'pre-step mean over 0.5..11.8 s (as round2 reports)'),
                        ('eq', 'pre-step mean over 10.0..12.0 s (equilibrium)')):
        print(f"=== {label} ===")
        print(f"{'axis':<7}{'initial':>11}{'travel':>9}{'final':>11}{'ss err':>10}"
              f" ok{'peak':>11}{'@t':>7}{'over':>8}{'lim':>6} ok{'settle':>8}{'lim':>5} ok  verdict")
        for axis in CASES:
            r = score(axis, mode)
            s = ' never' if r['settle'] is None else f"{r['settle']:5.2f}s"
            print(f"{axis:<7}{r['initial']:>11.5f}{r['travel']:>9.5f}{r['final']:>11.5f}"
                  f"{r['err']:>+10.5f} "
                  f"{'OK' if abs(r['err']) < r['band'] else 'NG'}"
                  f"{r['peak']:>11.5f}{r['peak_t']:>7.2f}"
                  f"{r['overshoot'] * 100:>+7.3f}%{r['over_lim'] * 100:>5.0f}% "
                  f"{'OK' if r['overshoot'] < r['over_lim'] else 'NG'}"
                  f"{s:>8}{r['settle_lim']:>4.0f}s "
                  f"{'OK' if r['settle'] is not None and r['settle'] < r['settle_lim'] else 'NG'}  "
                  f"{'PASS' if r['ok'] else 'FAIL'}")
        print()


if __name__ == '__main__':
    main()
