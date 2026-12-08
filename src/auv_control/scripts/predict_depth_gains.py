#!/usr/bin/env python3
"""Validate the fitted depth plant against the T10 baseline, then sweep gains.

Plant (from fit_depth_model.py, in commanded-force units):
    m * zddot = u - c_q*zdot*|zdot| - c_l*zdot + F_bias

Controller: the real one -- 50 Hz discrete, D on odom zdot, conditional
integration anti-windup, output clamp.  The buoyancy feedforward is already
folded into F_bias, so `u` here is the PID output only.

Initial condition.  The integral pole of the depth loop is ki/kp = 0.038 1/s
(tau = 26 s), so at the step instant the integral is NOWHERE NEAR equilibrium
-- it is still winding out the F_bias offset.  Seeding it at force trim
therefore understates both the residual error and the overshoot.  Instead every
run starts from the spawn condition (z = spawn_z, zdot = 0, integral = 0) and
runs T_PRE seconds before the step, which reproduces the windup from physics
with no free parameters.  T_PRE is calibrated once against the baseline log.
"""
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
if not (ROOT / 'src' / 'auv_control').is_dir():
    ROOT = Path(os.environ.get('AUV_WS_ROOT', '/home/yihan/auv_ws'))
sys.path.insert(0, str(ROOT / 'src' / 'auv_control' / 'scripts'))

from fit_depth_model import (AMPLITUDE, BASELINE_TARGET, F_BIAS, KD, KI, KP,  # noqa: E402
                             OUT_LIM, STEP_T, fit, load)

DT = 0.02
BAND = 0.05          # depth steady-state criterion, m
OVER_LIM = 0.10      # depth overshoot criterion
SETTLE_LIM = 8.0     # depth settling criterion, s
SPAWN_Z = -40.0      # measure_t10_responses.py passes spawn_z:=-40.0
PRE_WINDOW = 4.3     # seconds before the step used for the "initial value"
PLANT = {}


def step_plant(z, v, u):
    m, c_q, c_l = PLANT['m'], PLANT['c_q'], PLANT['c_l']
    h = DT / 10
    for _ in range(10):
        v += h * (u - c_q * v * abs(v) - c_l * v + F_BIAS) / m
        z += h * v
    return z, v


def simulate(kp, ki, kd, t_pre, out_lim=OUT_LIM, t_post=7.0, z0=SPAWN_Z, v0=0.0,
             integral0=0.0):
    z, v, integral = z0, v0, integral0
    history = []
    for n in range(int((t_pre + t_post) / DT)):
        t = n * DT
        goal = BASELINE_TARGET + (AMPLITUDE if t >= t_pre else 0.0)
        err = goal - z
        raw = kp * err + ki * integral - kd * v
        out = max(-out_lim, min(out_lim, raw))
        if abs(raw - out) <= 1e-12 or (raw - out) * err < 0.0:
            integral += err * DT
        u = max(-out_lim, min(out_lim, kp * err + ki * integral - kd * v))
        z, v = step_plant(z, v, u)
        history.append((t - t_pre, z, v, u, integral))
    return history


def metrics(history):
    target = BASELINE_TARGET + AMPLITUDE
    pre = [z for t, z, *_ in history if -PRE_WINDOW <= t < -0.2]
    post = [z for t, z, *_ in history if t >= 5.0]
    initial, final = sum(pre) / len(pre), sum(post) / len(post)
    peak_t, peak_z = max(((t, z) for t, z, *_ in history if t >= 0.0),
                         key=lambda tz: tz[1])
    peak = peak_z - initial
    settle = None
    for t, z, *_ in reversed(history):
        if t < 0.0:
            break
        if abs(z - target) > BAND:
            settle = t
            break
    return {'initial': initial, 'final': final, 'err': final - target,
            'overshoot': (peak - AMPLITUDE) / AMPLITUDE, 'settle': settle,
            'peak_t': peak_t,
            'u_max': max(abs(u) for t, _, _, u, _ in history if t >= 0.0)}


def measured():
    data = load()
    pre = [z for t, z, _ in data if 0.5 <= t < 4.8]
    post = [z for t, z, _ in data if 10.0 <= t <= 12.0]
    initial, final = sum(pre) / len(pre), sum(post) / len(post)
    peak_t, peak_z = max(((t, z) for t, z, _ in data if t >= STEP_T),
                         key=lambda tz: tz[1])
    return {'initial': initial, 'final': final,
            'err': final - (BASELINE_TARGET + AMPLITUDE),
            'overshoot': (peak_z - initial - AMPLITUDE) / AMPLITUDE,
            'peak_t': peak_t - STEP_T,
            'v_pre': sum(v for t, _, v in data if 0.5 <= t < 4.8) / len(pre)}


def calibrate_t_pre(meas):
    """Find how long the controller had been running when the logger stepped.

    Matches the pre-step mean depth, which rises monotonically toward the
    setpoint as the integral unwinds F_bias.
    """
    best = None
    t = 5.0
    while t <= 90.0:
        r = metrics(simulate(KP, KI, KD, t))
        gap = abs(r['initial'] - meas['initial'])
        if best is None or gap < best[1]:
            best = (t, gap, r)
        t += 0.5
    return best


def main():
    PLANT.update(fit(c_q_fixed=30.4, free_c_l=False))
    p, meas = PLANT, measured()
    wn = (KP / p['m']) ** 0.5
    print(f"plant: m={p['m']:.4f} kg c_q={p['c_q']:.3f} c_l={p['c_l']:+.3f} "
          f"F_bias={F_BIAS:+.4f} N  (fit resid rms {p['rms_N']:.4f} N over a "
          f"{p['rhs_span_N']:.2f} N command span)")
    print(f"current gains: wn={wn:.3f} rad/s  zeta={(p['c_l'] + KD) / (2 * p['m'] * wn):.3f}"
          f"  integral pole ki/kp = {KI / KP:.4f} 1/s (tau {KP / KI:.0f} s)")
    print(f"quadratic drag at the measured peak |v_z|={p['v_peak']:.4f} m/s is only "
          f"{p['c_q'] * p['v_peak'] ** 2:.3f} N against kd*v_z = {KD * p['v_peak']:.2f} N:"
          "\n  the loop's damping is almost entirely kd, so the weakly identified "
          "drag split barely affects any prediction.")

    t_pre, gap, sim = calibrate_t_pre(meas)
    print(f"\n=== validation against the baseline run (T_PRE = {t_pre:.1f} s) ===")
    print(f"              {'sim':>12} {'measured':>12}")
    print(f"initial z     {sim['initial']:12.5f} {meas['initial']:12.5f}  m")
    print(f"final z       {sim['final']:12.5f} {meas['final']:12.5f}  m")
    print(f"ss error      {sim['err']:+12.5f} {meas['err']:+12.5f}  m")
    print(f"overshoot     {sim['overshoot'] * 100:+11.2f}% {meas['overshoot'] * 100:+11.2f}%")
    print(f"peak at       {sim['peak_t']:12.2f} {meas['peak_t']:12.2f}  s after the step")

    print('\n=== gain candidates (need |err|<0.05 m, overshoot<10%, settle<8 s) ===')
    print(f"  Routh stability limit: ki < (c_l+kd)*kp/m = "
          f"{(p['c_l'] + KD) * KP / p['m']:.1f} at kp={KP}, kd={KD}")
    cands = [
        (13.20, 0.50, 23.76),
        (13.20, 0.40, 23.76),
        (13.20, 0.30, 26.00),
        (13.20, 0.20, 26.00),
        (13.20, 0.20, 30.00),
        (13.20, 0.10, 26.00),
        (13.20, 0.00, 26.00),
        (13.20, 0.00, 23.76),
        (16.00, 0.20, 28.00),
        (13.20, 3.00, 26.00),
        (13.20, 8.00, 28.00),
    ]
    scale = meas['overshoot'] / metrics(simulate(KP, KI, KD, t_pre))['overshoot']
    print(f"  `x{scale:.2f}` column = overshoot derated by the baseline "
          "sim-vs-measured ratio (the model underpredicts the slow integral drift)")
    for kp, ki, kd in cands:
        r = metrics(simulate(kp, ki, kd, t_pre))
        s = 'never' if r['settle'] is None else f"{r['settle']:.2f}s"
        ok = (abs(r['err']) < BAND and r['overshoot'] < OVER_LIM
              and r['settle'] is not None and r['settle'] < SETTLE_LIM)
        print(f"  kp={kp:<6} ki={ki:<5} kd={kd:<6} "
              f"err={r['err']:+.5f} m  overshoot={r['overshoot'] * 100:+7.2f}%  "
              f"x{scale:.2f}={r['overshoot'] * scale * 100:+7.2f}%  "
              f"settle={s:>6}  u_max={r['u_max']:5.2f}/{OUT_LIM:.0f}  "
              f"{'PASS' if ok else 'fail'}")


if __name__ == '__main__':
    main()
