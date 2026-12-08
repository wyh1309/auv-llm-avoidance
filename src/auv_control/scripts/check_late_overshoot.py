#!/usr/bin/env python3
"""Does any axis overshoot AFTER the 12 s measurement window closes?

Round-1 roll and pitch both peaked at t=12.0 s -- the last logged sample --
still approaching the setpoint from below.  That satisfies GATE-1 as measured,
but a 12 s window cannot rule out a later excursion past the setpoint: with
ki=1.5 the integral pole is ~0.39 1/s, so 7 s after the step is only ~2.7
time constants.  Run the fitted plant out to 60 s with the round-1 gains and
report the true peak.
"""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import predict_axis_gains as pa  # noqa: E402
import predict_depth_gains as pd  # noqa: E402
from fit_axis_model import fit as fit_axis  # noqa: E402
from fit_depth_model import AMPLITUDE, BASELINE_TARGET, fit as fit_depth  # noqa: E402

ROUND1 = {'roll': (3.00, 1.50, 1.30), 'pitch': (1.50, 1.50, 1.40)}
BANDS = {'roll': (0.0174533, 0.15), 'pitch': (0.0174533, 0.15)}


def main():
    print('=== roll / pitch, fitted plant, round-1 gains, 60 s ===')
    for axis, (kp, ki, kd) in ROUND1.items():
        pa.PLANT[axis] = fit_axis(axis)[0]
        hist = pa.simulate(axis, kp, ki, kd, t_end=60.0)['history']
        target = 0.1
        band, over_lim = BANDS[axis]
        after = [(t, a) for t, a, _ in hist if t >= 5.0]
        peak_t, peak = max(((t, a) for t, a in after), key=lambda x: x[1])
        pre = pa.steady_states(axis, target)[2]
        travel = target - pre
        overshoot = max(0.0, peak - target) / travel
        at12 = [a for t, a in after if t <= 12.0][-1]
        final = after[-1][1]
        print(f"  {axis:<6} peak={peak:.5f} at t={peak_t - 5.0:5.2f}s after step  "
              f"overshoot={overshoot * 100:+6.2f}% (lim {over_lim * 100:.0f}%)  "
              f"angle@12s={at12:.5f}  angle@60s={final:.5f}  "
              f"ss err={final - target:+.5f}")

    print('\n=== depth, fitted plant, round-1 gains, 60 s ===')
    pd.PLANT.update(fit_depth(c_q_fixed=30.4, free_c_l=False))
    hist = pd.simulate(13.20, 0.20, 26.00, 13.0, t_post=55.0)
    target = BASELINE_TARGET + AMPLITUDE
    after = [(t, z) for t, z, *_ in hist if t >= 0.0]
    pre = [z for t, z, *_ in hist if -4.3 <= t < -0.2]
    initial = sum(pre) / len(pre)
    peak_t, peak = max(after, key=lambda x: x[1])
    overshoot = max(0.0, peak - target) / (target - initial)
    at7 = [z for t, z in after if t <= 7.0][-1]
    print(f"  depth  peak={peak:.5f} at t={peak_t:5.2f}s after step  "
          f"overshoot={overshoot * 100:+6.2f}% (lim 10%)  "
          f"z@7s={at7:.5f}  z@55s={after[-1][1]:.5f}  "
          f"ss err={after[-1][1] - target:+.5f}")


if __name__ == '__main__':
    main()
