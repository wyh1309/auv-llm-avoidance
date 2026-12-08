#!/usr/bin/env python3
"""Fit a second-order model to the T10 baseline roll/pitch step responses.

Model, in units of *commanded* torque (so the fit absorbs any constant gain in
the thrust allocation):

    J * rate_dot + c * rate + K * angle + tau_bias = tau_cmd
    tau_cmd = kp * (target - angle) - kd * rate_filtered

Least squares on [J, c, K, tau_bias] over the post-step window.
"""
import csv
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
if not (ROOT / 'src' / 'auv_control').is_dir():
    ROOT = Path(os.environ.get('AUV_WS_ROOT', '/home/yihan/auv_ws'))
HERE = ROOT / 'logs' / 't10_responses'
GAINS = {'roll': (0.50, 0.71), 'pitch': (1.00, 1.19)}
RATE_COL = {'roll': 'r_x', 'pitch': 'r_y'}
D_TAU = 0.03


def load(axis):
    rows = list(csv.DictReader((HERE / axis / f'{axis}_step.csv').open()))
    return [(float(r['t']), float(r[axis]), float(r[RATE_COL[axis]])) for r in rows]


def steady_states(axis, target=0.1):
    """Solve K and tau_bias exactly from the pre-step and post-step equilibria.

    tau_cmd = K * angle + tau_bias  (rate = 0 at both equilibria)
    """
    kp, _ = GAINS[axis]
    data = load(axis)
    pre = [a for t, a, _ in data if 0.5 <= t < 4.8]
    post = [a for t, a, _ in data if 10.0 <= t <= 12.0]
    a1, a2 = sum(pre) / len(pre), sum(post) / len(post)
    tau1, tau2 = kp * (0.0 - a1), kp * (target - a2)
    k = (tau2 - tau1) / (a2 - a1)
    return k, tau1 - k * a1, a1, a2


def fit(axis, t0=5.0, t1=6.6, target=0.1):
    kp, kd = GAINS[axis]
    k_fixed, bias_fixed, _, _ = steady_states(axis, target)
    data = load(axis)
    # replicate the controller's first-order rate filter
    filt = []
    f = data[0][2]
    for i, (t, ang, rate) in enumerate(data):
        dt = data[i][0] - data[i - 1][0] if i else 0.02
        a = dt / (D_TAU + dt)
        f = a * rate + (1.0 - a) * f
        filt.append(f)

    rows, rhs = [], []
    for i in range(1, len(data) - 1):
        t, ang, rate = data[i]
        if not (t0 <= t <= t1):
            continue
        dt = data[i + 1][0] - data[i - 1][0]
        rate_dot = (data[i + 1][2] - data[i - 1][2]) / dt
        tau = kp * (target - ang) - kd * filt[i] - k_fixed * ang - bias_fixed
        rows.append([rate_dot, rate])
        rhs.append(tau)

    n = len(rows[0])
    ata = [[sum(r[i] * r[j] for r in rows) for j in range(n)] for i in range(n)]
    atb = [sum(r[i] * b for r, b in zip(rows, rhs)) for i in range(n)]
    # Gaussian elimination
    for col in range(n):
        piv = max(range(col, n), key=lambda k: abs(ata[k][col]))
        ata[col], ata[piv] = ata[piv], ata[col]
        atb[col], atb[piv] = atb[piv], atb[col]
        for k in range(col + 1, n):
            fac = ata[k][col] / ata[col][col]
            for j in range(col, n):
                ata[k][j] -= fac * ata[col][j]
            atb[k] -= fac * atb[col]
    x = [0.0] * n
    for col in reversed(range(n)):
        x[col] = (atb[col] - sum(ata[col][j] * x[j] for j in range(col + 1, n))) / ata[col][col]
    return {'J': x[0], 'c': x[1], 'K': k_fixed, 'tau_bias': bias_fixed}, len(rows)


if __name__ == '__main__':
    for axis in ('roll', 'pitch'):
        p, n = fit(axis)
        kp, kd = GAINS[axis]
        _, _, a1, a2 = steady_states(axis)
        c_tot = p['c'] + kd
        wn = ((p['K'] + kp) / p['J']) ** 0.5
        zeta = c_tot / (2.0 * p['J'] * wn)
        print(f"{axis}: transient rows={n} angle_pre={a1:+.6f} angle_post={a2:+.6f}")
        print(f"  K={p['K']:.4f} N.m/rad  tau_bias={p['tau_bias']:+.5f} N.m  "
              f"J={p['J']:.5f} kg.m^2  c_hydro={p['c']:.4f}")
        print(f"  current gains: c_total={c_tot:.3f} wn={wn:.2f} rad/s zeta={zeta:.3f}")
        print(f"  pure-P kp for 1deg error at 0.1 rad step: "
              f"{(p['K'] * (0.1 - 0.0174533) - p['tau_bias'] * 0) / 0.0174533:.1f} "
              f"(ignoring bias) / "
              f"{(p['K'] * (0.1 - 0.0174533) + p['tau_bias']) / 0.0174533:.1f} (with bias)")
        print(f"  routh limit ki < c_total*(K+kp)/J = {c_tot * (p['K'] + kp) / p['J']:.2f}")
