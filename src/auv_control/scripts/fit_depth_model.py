#!/usr/bin/env python3
"""Fit the depth (heave) plant from the T10 baseline step response.

Plant, in units of the controller's *commanded* force (so the fit absorbs any
constant gain in the thrust allocation):

    m * zddot + c_q * zdot*|zdot| + c_l * zdot = u(t) + C

    u(t) = kp*e + ki*(I0 + integral e dt) - kd*zdot          (clamped to +-50 N)
    e    = desired_z - z
    C    = ki*I0 + F_bias

`force.z` published by the controller is `-net_buoyancy + u`, so the feedforward
cancels the modelled buoyancy and `F_bias` is only the residual the feedforward
misses.  model_parameters.md gives real net buoyancy 2.4525 N against a
feedforward of 2.3544 N, i.e. F_bias = +0.0981 N upward -- used to split C and
recover I0, which is unobservable on its own because the logger starts ~5 s
after the controller does.

`u` never saturates here: kp*0.2 = 2.64 N against a +-50 N limit.

The depth feedback is the simulated pressure sensor, which is odom z plus
zero bias and 0.01 m noise low-passed at 5 Hz (scripts/depth_sensor_sim.py,
bias_m defaults to 0), so the logged odom z is used as the error signal.
"""
import csv
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
if not (ROOT / 'src' / 'auv_control').is_dir():
    ROOT = Path(os.environ.get('AUV_WS_ROOT', '/home/yihan/auv_ws'))
CSV = ROOT / 'logs' / 't10_responses' / 'depth' / 'depth_step.csv'

KP, KI, KD = 13.20, 0.5, 23.76
OUT_LIM = 50.0
NET_BUOYANCY_FF = 2.3544       # controller.yaml
NET_BUOYANCY_REAL = 2.4525     # model_parameters.md full-immersion accounting
F_BIAS = NET_BUOYANCY_REAL - NET_BUOYANCY_FF
BASELINE_TARGET = -40.0
AMPLITUDE = 0.2
STEP_T = 5.0


def load():
    rows = list(csv.DictReader(CSV.open()))
    return [(float(r['t']), float(r['z']), float(r['v_z'])) for r in rows]


def solve(ata, atb):
    n = len(atb)
    for col in range(n):
        piv = max(range(col, n), key=lambda k: abs(ata[k][col]))
        ata[col], ata[piv] = ata[piv], ata[col]
        atb[col], atb[piv] = atb[piv], atb[col]
        for k in range(col + 1, n):
            f = ata[k][col] / ata[col][col]
            for j in range(col, n):
                ata[k][j] -= f * ata[col][j]
            atb[k] -= f * atb[col]
    x = [0.0] * n
    for col in reversed(range(n)):
        x[col] = (atb[col] - sum(ata[col][j] * x[j]
                                 for j in range(col + 1, n))) / ata[col][col]
    return x


def fit(t0=0.5, t1=12.0, free_c_l=True, c_q_fixed=None):
    data = load()
    # reconstruct the integral the controller accumulated over the logged window
    integral = [0.0]
    for i in range(1, len(data)):
        t_prev, z_prev, _ = data[i - 1]
        t, z, _ = data[i]
        goal = BASELINE_TARGET + (AMPLITUDE if t >= STEP_T else 0.0)
        integral.append(integral[-1] + (goal - z) * (t - t_prev))

    rows, rhs = [], []
    for i in range(1, len(data) - 1):
        t, z, v = data[i]
        if not (t0 <= t <= t1):
            continue
        accel = (data[i + 1][2] - data[i - 1][2]) / (data[i + 1][0] - data[i - 1][0])
        goal = BASELINE_TARGET + (AMPLITUDE if t >= STEP_T else 0.0)
        u_known = KP * (goal - z) + KI * integral[i] - KD * v
        # m*accel + c_q*v|v| + c_l*v - C = u_known
        basis = [accel]
        if c_q_fixed is None:
            basis.append(v * abs(v))
        else:
            u_known -= c_q_fixed * v * abs(v)
        if free_c_l:
            basis.append(v)
        basis.append(-1.0)
        rows.append(basis)
        rhs.append(u_known)

    n = len(rows[0])
    ata = [[sum(r[i] * r[j] for r in rows) for j in range(n)] for i in range(n)]
    atb = [sum(r[i] * b for r, b in zip(rows, rhs)) for i in range(n)]
    x = solve([row[:] for row in ata], atb[:])

    resid = [sum(a * b for a, b in zip(r, x)) - y for r, y in zip(rows, rhs)]
    rms = (sum(v * v for v in resid) / len(resid)) ** 0.5

    it = iter(x)
    m = next(it)
    c_q = c_q_fixed if c_q_fixed is not None else next(it)
    c_l = next(it) if free_c_l else 0.0
    c_const = next(it)
    return {'m': m, 'c_q': c_q, 'c_l': c_l, 'C': c_const,
            'I0': (c_const - F_BIAS) / KI, 'rows': len(rows),
            'rms_N': rms, 'rhs_span_N': max(rhs) - min(rhs),
            'v_peak': max(abs(v) for t, _, v in data if t >= STEP_T)}


def report(label, p):
    print(f"-- {label}")
    print(f"   m={p['m']:7.4f} kg  c_q={p['c_q']:7.4f}  c_l={p['c_l']:+7.4f}  "
          f"C={p['C']:+.4f} N  I0={p['I0']:+.4f} m*s  "
          f"resid_rms={p['rms_N']:.4f} N")


if __name__ == '__main__':
    base = fit()
    print(f"rows={base['rows']}  command span {base['rhs_span_N']:.3f} N  "
          f"peak |v_z| after step = {base['v_peak']:.4f} m/s")
    print("model reference: m = 11.990 + 1.2 added = 13.19 kg, "
          "c_q = zWabsW = 30.4, c_l = zW = 0 (not enabled), F_bias = +0.0981 N")
    report('all free', base)
    report('c_l = 0 (as configured)', fit(free_c_l=False))
    report('c_q = 30.4 fixed', fit(c_q_fixed=30.4))
    report('c_q = 30.4 fixed, c_l = 0', fit(c_q_fixed=30.4, free_c_l=False))
