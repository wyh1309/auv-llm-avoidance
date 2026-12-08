#!/usr/bin/env python3
"""Validate the fitted roll/pitch model against the T10 baseline, then sweep gains.

Plant (commanded-torque units, from fit_axis_model.py):
    J * rate_dot = tau_cmd - c * rate - K * angle - tau_bias

Controller: the real one -- 50 Hz discrete, D on filtered body rate,
conditional-integration anti-windup, output clamp.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from fit_axis_model import fit, load, steady_states  # noqa: E402

PLANT = {}
LIMITS = {'roll': 7.0, 'pitch': 6.0}
DT = 0.02
D_TAU = 0.03


def simulate(axis, kp, ki, kd, target=0.1, t_end=12.0):
    p = PLANT[axis]
    j, c, k, bias = p['J'], p['c'], p['K'], p['tau_bias']
    lim = LIMITS[axis]
    # start from the pre-step equilibrium of that axis
    angle = steady_states(axis, target)[2]
    rate = 0.0
    filt = 0.0
    integral = 0.0
    # pre-step integral load so the sim starts trimmed like the real run
    steps = int(t_end / DT)
    peak = angle
    history = []
    for n in range(steps):
        t = n * DT
        goal = target if t >= 5.0 else 0.0
        err = goal - angle
        raw = kp * err + ki * integral - kd * filt
        out = max(-lim, min(lim, raw))
        if abs(raw - out) <= 1e-12 or (raw - out) * err < 0.0:
            integral += err * DT
        raw = kp * err + ki * integral - kd * filt
        tau = max(-lim, min(lim, raw))
        # substep the plant for integration accuracy
        sub = 10
        h = DT / sub
        for _ in range(sub):
            rate += h * (tau - c * rate - k * angle - bias) / j
            angle += h * rate
        a = DT / (D_TAU + DT)
        filt = a * rate + (1.0 - a) * filt
        if t >= 5.0:
            peak = max(peak, angle) if target > 0 else min(peak, angle)
        history.append((t, angle, tau))
    final = angle
    pre = steady_states(axis, target)[2]
    overshoot = (peak - pre) / (target - pre) - 1.0
    # settling time: last time |angle - target| leaves the 1 deg band, measured from the step
    band = 0.0174533
    settle = None
    for t, ang, _ in reversed(history):
        if t < 5.0:
            break
        if abs(ang - target) > band:
            settle = t - 5.0
            break
    tau_max = max(abs(x[2]) for x in history if x[0] >= 5.0)
    return {'final_error': final - target, 'overshoot': overshoot,
            'settle_1deg': settle, 'tau_max': tau_max, 'history': history}


def main():
    for axis in ('roll', 'pitch'):
        PLANT[axis] = fit(axis)[0]

    print('=== model validation against baseline gains ===')
    base = {'roll': (0.50, 0.0, 0.71), 'pitch': (1.00, 0.0, 1.19)}
    for axis, g in base.items():
        r = simulate(axis, *g)
        rows = load(axis)
        meas = [a for t, a, _ in rows if 10.0 <= t <= 12.0]
        meas_final = sum(meas) / len(meas)
        meas_peak = max(a for t, a, _ in rows if t >= 5.0)
        print(f'{axis}: sim final_err={r["final_error"]:+.5f} '
              f'measured final_err={meas_final - 0.1:+.5f} | '
              f'sim peak={0.1 + 0.0:.3f}->{r["overshoot"]*100:+.2f}% '
              f'measured peak={meas_peak:.5f}')

    print()
    print('=== gain candidates ===')
    cands = {
        'roll': [(0.50, 0.0, 0.71), (2.50, 0.0, 1.10), (2.50, 1.00, 1.10),
                 (3.00, 1.50, 1.30), (4.00, 2.00, 1.60), (0.50, 1.00, 0.71)],
        'pitch': [(1.00, 0.0, 1.19), (1.00, 0.05, 1.19), (1.00, 1.50, 1.19),
                  (1.50, 1.50, 1.40), (2.00, 2.50, 1.80), (3.00, 3.00, 2.20)],
    }
    for axis, gains in cands.items():
        print(f'-- {axis} (band 1deg=0.01745 rad, settle target < 6 s, '
              f'overshoot < 15%, |tau| <= {LIMITS[axis]})')
        for kp, ki, kd in gains:
            r = simulate(axis, kp, ki, kd)
            s = 'n/a' if r['settle_1deg'] is None else f'{r["settle_1deg"]:.2f}s'
            ok = abs(r['final_error']) < 0.0174533 and abs(r['overshoot']) < 0.15 \
                and r['settle_1deg'] is not None and r['settle_1deg'] < 6.0
            print(f'   kp={kp:<5} ki={ki:<5} kd={kd:<5} '
                  f'err={r["final_error"]:+.5f} rad ({r["final_error"]*57.2958:+.3f} deg) '
                  f'overshoot={r["overshoot"]*100:+6.2f}% settle={s:>6} '
                  f'tau_max={r["tau_max"]:.2f}  {"PASS" if ok else "fail"}')


if __name__ == '__main__':
    main()
