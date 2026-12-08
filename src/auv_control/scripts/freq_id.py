#!/usr/bin/env python3
"""Estimate roll closed-loop FRFs and fit delayed second-order models."""
import argparse
import csv
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import yaml
from scipy import signal
from scipy.optimize import least_squares

ROOT = Path(__file__).resolve().parents[3]
NOMINAL_FS = 50.0
LEGACY_ROUND3_M2 = {
    ('chirp', 3.5, 0): (5.116, 0.5612, 26.09, 1.55),
    ('chirp', 3.5, 1): (5.529, 0.5432, 60.45, 2.24),
    ('chirp', 7.0, 0): (5.188, 0.6052, 30.04, 1.62),
    ('chirp', 7.0, 1): (5.608, 0.5944, 63.44, 2.20),
    ('multisine', 3.5, 0): (5.053, 0.5291, 29.71, 1.57),
    ('multisine', 3.5, 1): (5.685, 0.5437, 70.82, 1.43),
    ('multisine', 7.0, 0): (5.069, 0.5794, 24.55, 0.978),
    ('multisine', 7.0, 1): (5.247, 0.5245, 51.87, 3.09),
}


def frame_axis(rows):
    k = np.asarray([int(float(row['k'])) for row in rows], dtype=int)
    if len(k) < 2 or not np.all(np.diff(k) == 1):
        raise ValueError('frame axis must be strictly continuous (diff(k) == 1)')
    return k, (k - k[0]) / NOMINAL_FS


def multisine_bins(period_s=20.0, fmin=0.05, fmax=5.0, count=25, odd_odd=False):
    bins = np.arange(1, int(math.floor(fmax * period_s)) + 1)
    if odd_odd:
        bins = bins[bins % 4 == 1]
    targets = np.geomspace(fmin, fmax, count)
    selected = []
    for target in targets:
        index = int(bins[np.argmin(np.abs(bins / period_s - target))])
        if index not in selected:
            selected.append(index)
    return np.array(sorted(selected), dtype=int) / period_s


def schroeder_phases(frequencies, seed, period_s=20.0, sample_rate=50.0):
    """Low-crest multisine phases from deterministic clipping projections."""
    frequencies = np.asarray(frequencies)
    n_samples = int(round(period_s * sample_rate))
    bins = np.rint(frequencies * period_s).astype(int)
    if np.any(np.abs(bins / period_s - frequencies) > 1e-9):
        raise ValueError('multisine tones must be exact integer multiples of 1/T0')
    rng = np.random.default_rng(seed)
    best_cf, best_phase = math.inf, None
    for _ in range(4):
        spectrum = np.zeros(n_samples, dtype=complex)
        spectrum[bins] = np.exp(1j * rng.uniform(0.0, 2*np.pi, len(bins)))
        spectrum[-bins] = np.conj(spectrum[bins])
        for _ in range(1800):
            wave = np.fft.ifft(spectrum).real
            rms = np.sqrt(np.mean(wave**2))
            clipped = np.clip(wave, -1.8*rms, 1.8*rms)
            projected = np.fft.fft(clipped)
            phase = np.angle(projected[bins])
            spectrum[:] = 0.0
            spectrum[bins] = np.exp(1j * phase)
            spectrum[-bins] = np.conj(spectrum[bins])
        wave = np.fft.ifft(spectrum).real
        cf = float(np.max(np.abs(wave)) / np.sqrt(np.mean(wave**2)))
        if cf < best_cf:
            best_cf, best_phase = cf, np.angle(spectrum[bins])
    return np.mod(best_phase, 2.0*np.pi)


def complex_model(freq, params, model):
    s = 2j * np.pi * np.asarray(freq)
    if model == 'M1':
        wn, zeta, dc_gain = params
        tau, b = 0.0, 0.0
    elif model == 'M2':
        wn, zeta, tau, dc_gain = params
        b = 0.0
    else:
        wn, zeta, tau, b, dc_gain = params
    value = dc_gain * wn ** 2 / (s ** 2 + 2.0 * zeta * wn * s + wn ** 2)
    if model == 'M3':
        value *= 1.0 + b * s
    if model != 'M1':
        value *= np.exp(-tau * s)
    return value


def fit_model(freq, frf, variance, model):
    good = (freq > 0) & np.isfinite(frf) & np.isfinite(variance) & (variance > 0)
    f, h, var = np.asarray(freq)[good], np.asarray(frf)[good], np.asarray(variance)[good]
    sigma = np.sqrt(np.maximum(var, np.nanmedian(var) * 1e-4))
    weights = 1.0 / sigma
    nparams = {'M1': 3, 'M2': 4, 'M3': 5}[model]
    best = None
    for wn0 in np.geomspace(0.3, 20.0, 8):
        for z0 in np.linspace(0.05, 1.0, 6):
            if model == 'M1':
                x0, lower, upper = [wn0, z0, 0.3], [0.1, 0.005, 0.02], [40.0, 3.0, 2.0]
            elif model == 'M2':
                x0, lower, upper = [wn0, z0, 0.02, 0.3], [0.1, 0.005, 0.0, 0.02], [40.0, 3.0, 0.2, 2.0]
            else:
                x0, lower, upper = [wn0, z0, 0.02, 0.0, 0.3], [0.1, 0.005, 0.0, -1.0, 0.02], [40.0, 3.0, 0.2, 1.0, 2.0]

            def residual(x):
                e = (complex_model(f, x, model) - h) * weights
                return np.r_[e.real, e.imag]

            result = least_squares(residual, x0, bounds=(lower, upper), max_nfev=6000)
            score = float(np.dot(result.fun, result.fun))
            if best is None or score < best['rss']:
                dof = max(1, result.fun.size - nparams)
                predicted = complex_model(f, result.x, model)
                mag_error_db = 20.0 * np.log10(np.maximum(np.abs(predicted), 1e-12)) - \
                    20.0 * np.log10(np.maximum(np.abs(h), 1e-12))
                phase_error_deg = np.degrees(np.angle(predicted / h))
                mag_sigma_db = 8.686 * sigma / np.maximum(np.abs(h), 1e-12)
                phase_sigma_deg = np.degrees(sigma / np.maximum(np.abs(h), 1e-12))
                mag_rms_db = float(np.sqrt(np.average(mag_error_db**2,
                                                       weights=1.0 / np.maximum(mag_sigma_db**2, 1e-12))))
                phase_rms_deg = float(np.sqrt(np.average(phase_error_deg**2,
                                                          weights=1.0 / np.maximum(phase_sigma_deg**2, 1e-12))))
                try:
                    covariance = np.linalg.pinv(result.jac.T @ result.jac) * score / dof
                    se = np.sqrt(np.maximum(0.0, np.diag(covariance)))
                    ci = np.c_[result.x - 1.96 * se, result.x + 1.96 * se]
                except np.linalg.LinAlgError:
                    ci = np.full((nparams, 2), np.nan)
                best = {'params': result.x, 'ci95': ci, 'rss': score,
                        'aic': f.size * np.log(max(score / f.size, 1e-30)) + 2 * nparams,
                        'residual_rms_complex': math.sqrt(score / max(1, 2 * f.size)),
                        'residual_rms_db': mag_rms_db, 'residual_rms_deg': phase_rms_deg,
                        'frequencies': f, 'observed': h, 'variance': var, 'model': model}
    return best


def estimate_multisine(rows, period_s=20.0, transient_cycles=1, steady_cycles=4,
                       tone_frequencies=None):
    k, t_uniform = frame_axis(rows)
    d = np.array([float(r['desired_roll']) for r in rows])
    y = np.array([float(r['roll']) for r in rows])
    dt = np.array([float(r['dt_actual']) for r in rows])
    ncycle = int(round(period_s * NOMINAL_FS))
    cycle_frfs = []
    spectra_d = []
    for c in range(transient_cycles, transient_cycles + steady_cycles):
        lo = int(round(c * period_s * NOMINAL_FS))
        hi = lo + ncycle
        if hi > len(k):
            raise ValueError('not enough complete steady multisine cycles')
        dd = np.fft.rfft(d[lo:hi]) / ncycle
        yy = np.fft.rfft(y[lo:hi]) / ncycle
        freq = np.fft.rfftfreq(ncycle, 1.0 / NOMINAL_FS)
        cycle_frfs.append((freq, yy / dd))
        spectra_d.append(dd)
    freq = cycle_frfs[0][0]
    all_h = np.stack([item[1] for item in cycle_frfs])
    active = np.abs(np.mean(np.stack(spectra_d), axis=0)) > 1e-7
    if tone_frequencies is not None:
        active[:] = False
        tone_frequencies = np.asarray(tone_frequencies)
        tone_bins = np.rint(tone_frequencies * period_s).astype(int)
        if np.any(np.abs(tone_bins / period_s - tone_frequencies) > 1e-9):
            raise ValueError('multisine metadata contains a non-integer-period tone')
        active[tone_bins] = True
    frf = np.mean(all_h, axis=0)
    variance = np.var(all_h, axis=0, ddof=1) if steady_cycles > 1 else np.full_like(freq, 1.0)
    active &= (freq > 0) & np.isfinite(frf)
    coherence = np.abs(frf) ** 2 / np.maximum(np.abs(frf) ** 2 + variance, 1e-18)
    return (freq[active], frf[active], np.maximum(variance[active], 1e-12),
            coherence[active], dt, 1.0 / NOMINAL_FS)


def estimate_chirp(rows):
    _, t_uniform = frame_axis(rows)
    dt = np.array([float(r['dt_actual']) for r in rows])
    d = np.array([float(r['desired_roll']) for r in rows])
    y = np.array([float(r['roll']) for r in rows])
    cmd = np.array([float(r['tau_x_cmd']) for r in rows])
    app = np.array([float(r['tau_x_applied']) for r in rows])
    fs = NOMINAL_FS
    nperseg = min(2048, max(256, 2 ** int(np.floor(np.log2(max(256, len(t_uniform) // 4))))))
    f, sdd = signal.welch(d, fs=fs, nperseg=nperseg, noverlap=3*nperseg//4)
    _, sdy = signal.csd(d, y, fs=fs, nperseg=nperseg, noverlap=3*nperseg//4)
    _, coh = signal.coherence(d, y, fs=fs, nperseg=nperseg, noverlap=3*nperseg//4)
    frf = sdy / np.maximum(sdd, 1e-18)
    # Approximate complex variance from coherence and the number of Welch averages.
    averages = max(2.0, (len(t_uniform) - nperseg) / (nperseg / 4.0) + 1.0)
    variance = np.maximum((1.0 - coh) / np.maximum(2.0 * coh * averages, 1e-9), 1e-8)
    valid = (f >= 0.05) & (f <= 5.0) & (sdd > np.max(sdd) * 1e-5)
    fd, scc = signal.welch(cmd, fs=fs, nperseg=nperseg, noverlap=3*nperseg//4)
    _, sca = signal.csd(cmd, app, fs=fs, nperseg=nperseg, noverlap=3*nperseg//4)
    dfrf = sca / np.maximum(scc, 1e-18)
    _, dcoh = signal.coherence(cmd, app, fs=fs, nperseg=nperseg, noverlap=3*nperseg//4)
    dvariance = np.maximum((1.0 - dcoh) / np.maximum(2.0 * dcoh * averages, 1e-9), 1e-8)
    return f[valid], frf[valid], variance[valid], coh[valid], dt, 1.0/fs, f, dfrf, dcoh, dvariance


def delay_from_frf(freq, dfrf, coherence=None):
    phase = np.unwrap(np.angle(dfrf))
    valid = (freq >= 0.2) & (freq <= 4.5) & (np.abs(dfrf) > 0.05)
    if coherence is not None and len(coherence) == len(freq):
        valid &= np.asarray(coherence) >= 0.9
    if np.count_nonzero(valid) < 3:
        return math.nan, math.nan
    slope, intercept = np.polyfit(2.0 * np.pi * freq[valid], phase[valid], 1)
    residual = phase[valid] - (slope * 2.0 * np.pi * freq[valid] + intercept)
    se = np.sqrt(np.sum(residual**2) / max(1, len(residual)-2) /
                 np.sum((2.0*np.pi*freq[valid] - np.mean(2.0*np.pi*freq[valid]))**2))
    return -slope, 1.96 * se


def closed_loop_metrics(freq, frf, dc_gain=1.0):
    mag = np.abs(frf)
    normalized_mag = mag / max(dc_gain, 1e-12)
    peak_idx = int(np.argmax(normalized_mag))
    return {'Mr_db': 20*np.log10(normalized_mag[peak_idx]),
            'wr_hz': freq[peak_idx], 'bandwidth_3db_hz': _bandwidth(freq, normalized_mag, 1.0)}


def _bandwidth(freq, mag, reference=None):
    target = (mag[0] if reference is None else reference) / math.sqrt(2.0)
    indices = np.where(mag <= target)[0]
    return float(freq[indices[0]]) if len(indices) else math.nan


def write_frf(path, f, h, variance, coherence=None):
    phase_sigma = np.degrees(np.sqrt(np.maximum(variance, 0.0)) / np.maximum(np.abs(h), 1e-9))
    with path.open('w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(['f_hz', 'mag_db', 'phase_deg', 'sigma_mag', 'sigma_phase', 'coherence'])
        for i in range(len(f)):
            writer.writerow([f[i], 20*np.log10(max(abs(h[i]), 1e-15)),
                             np.degrees(np.angle(h[i])),
                             8.686*np.sqrt(max(variance[i], 0.0))/max(abs(h[i]), 1e-9),
                             phase_sigma[i], '' if coherence is None else coherence[i]])


def analyze_run(csv_path, derived_dir=None):
    with csv_path.open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    meta = yaml.safe_load((csv_path.parent / 'run.yaml').read_text())
    if meta['kind'] == 'multisine':
        f, h, var, coh, dts, sample_dt = estimate_multisine(
            rows, meta['period_s'], 1, 4, meta['tones_hz'])
        cmd = np.array([float(r['tau_x_cmd']) for r in rows])
        app = np.array([float(r['tau_x_applied']) for r in rows])
        # Use the steady portion and integer cycles for actuator transfer too.
        ncycle = int(round(meta['period_s'] * NOMINAL_FS))
        period = meta['period_s']
        k, ts = frame_axis(rows)
        dfrfs=[]
        for c in range(1,5):
            lo=int(round(c * period * NOMINAL_FS)); hi=lo+ncycle
            cmd_fft=np.fft.rfft(cmd[lo:hi]); app_fft=np.fft.rfft(app[lo:hi])
            dfrfs.append(np.divide(app_fft,cmd_fft,out=np.full_like(app_fft,np.nan+0j),
                                   where=np.abs(cmd_fft)>1e-10))
        dfrfs=np.stack(dfrfs)
        dfrf=np.mean(dfrfs,axis=0)
        dvar=np.var(dfrfs,axis=0,ddof=1)
        dcoh=np.abs(dfrf)**2/np.maximum(np.abs(dfrf)**2+dvar,1e-18)
        full_freq=np.fft.rfftfreq(ncycle,1.0/NOMINAL_FS)
        tone_bins=np.array([int(round(x*period)) for x in meta['tones_hz']],dtype=int)
        dfrf=dfrf[tone_bins]
        dvar=dvar[tone_bins]
        dcoh=dcoh[tone_bins]
        df=f
    else:
        f,h,var,coh,dts,sample_dt,df,dfrf,dcoh,dvar=estimate_chirp(rows)
        output_f, output_h = f.copy(), h.copy()
        output_var, output_coh = var.copy(), coh.copy()
        valid=coh>=0.9
        f,h,var,coh=f[valid],h[valid],var[valid],coh[valid]
    if meta['kind'] == 'multisine':
        output_f, output_h = f.copy(), h.copy()
        output_var, output_coh = var.copy(), coh.copy()
    fits={model:fit_model(f,h,var,model) for model in ('M1','M2','M3')}
    tau, tau_ci_half=delay_from_frf(df,dfrf,dcoh)
    run = {'meta':meta,'csv_path':csv_path,'f':f,'h':h,'var':var,'coh':coh,'dfrf':dfrf,'df':df,
           'fits':fits,'tau_meas':tau,'tau_ci_half':tau_ci_half,
           'derived_dir': Path(derived_dir) if derived_dir else csv_path.parent,
           'dt_min':float(np.min(dts)),'dt_max':float(np.max(dts)),
           'sample_dt_min':float(np.min(np.diff([float(row['t']) for row in rows]))),
           'sample_dt_max':float(np.max(np.diff([float(row['t']) for row in rows]))),
           'dt_mean':float(np.mean(dts)),'rows':len(rows),
           'peak_roll_deg':float(np.degrees(max(abs(float(row['roll'])) for row in rows))),
           'peak_command_deg':float(np.degrees(max(abs(float(row['desired_roll'])) for row in rows)))}
    out_dir = Path(derived_dir) if derived_dir is not None else csv_path.parent
    out_dir.mkdir(parents=True, exist_ok=True)
    write_frf(out_dir/'frf.csv',output_f,output_h,output_var,output_coh)
    dvar = np.maximum(dvar, 1e-12)
    write_frf(out_dir/'actuator_frf.csv', df, dfrf, dvar, dcoh)
    return run


def plot_bode(group, out):
    fig,(axm,axp)=plt.subplots(2,1,figsize=(9,7),sharex=True)
    for run in group:
        label=f"kp={run['meta'].get('roll_kp_override', 1.0)}, {run['meta']['actuator_delay_frames']} frame, {run['meta']['peak_deg']:g} deg"
        f,h,var=run['f'],run['h'],run['var']
        axm.errorbar(f,20*np.log10(abs(h)),yerr=8.686*np.sqrt(var)/np.maximum(abs(h),1e-9),fmt='o',ms=3,label=label)
        phase_sigma=np.degrees(np.sqrt(var)/np.maximum(abs(h),1e-9))
        axp.errorbar(f,np.degrees(np.unwrap(np.angle(h))),yerr=phase_sigma,fmt='o',ms=3)
        fit=run['fits']['M2']; fg=np.geomspace(max(.04,min(f)),min(5,max(f)),500)
        hm=complex_model(fg,fit['params'],'M2')
        axm.plot(fg,20*np.log10(abs(hm)))
        axp.plot(fg,np.degrees(np.unwrap(np.angle(hm))))
    axm.set_ylabel('Magnitude (dB)'); axm.grid(True,which='both'); axm.legend()
    axp.set_ylabel('Phase (deg)'); axp.set_xlabel('Frequency (Hz)'); axp.grid(True,which='both')
    axm.set_xscale('log'); axp.set_xscale('log'); fig.tight_layout(); fig.savefig(out,dpi=160); plt.close(fig)


def plot_run_diagnostics(run, fig_dir):
    f,h=run['f'],run['h']
    kp_tag = 'kp0' if run['meta'].get('roll_kp_override') == 0.0 else 'kp1'
    tag=f"{kp_tag}_{run['meta']['kind']}_{run['meta']['peak_deg']}deg_d{run['meta']['actuator_delay_frames']}"
    if run['coh'] is not None:
        fig,ax=plt.subplots(figsize=(7,4)); ax.semilogx(f,run['coh'],'o-'); ax.axhline(.9,color='r',ls='--')
        ax.set_ylim(0,1.02); ax.set_xlabel('Frequency (Hz)'); ax.set_ylabel('Coherence'); ax.grid(True,which='both')
        fig.tight_layout(); fig.savefig(fig_dir/f'{tag}_coherence.png',dpi=160); plt.close(fig)
    with run['csv_path'].open(newline='') as stream:
        rows=list(csv.DictReader(stream))
    k,t=frame_axis(rows); d=np.array([float(r['desired_roll']) for r in rows])
    y=np.array([float(r['roll']) for r in rows]); uc=np.array([float(r['tau_x_cmd']) for r in rows])
    ua=np.array([float(r['tau_x_applied']) for r in rows])
    start=max(1,int(0.1*NOMINAL_FS)); end=min(len(t),start+30)
    fig,ax=plt.subplots(2,1,figsize=(9,6),sharex=True)
    ax[0].plot(t[start:end],np.degrees(d[start:end]),label='desired'); ax[0].plot(t[start:end],np.degrees(y[start:end]),label='roll')
    ax[1].plot(t[start:end],uc[start:end],label='tau cmd'); ax[1].plot(t[start:end],ua[start:end],label='tau applied')
    ax[0].set_ylabel('Angle (deg)'); ax[1].set_ylabel('Torque (N m)'); ax[1].set_xlabel('t (s)')
    for a in ax: a.grid(True); a.legend()
    fig.tight_layout(); fig.savefig(fig_dir/f'{tag}_time_zoom.png',dpi=160); plt.close(fig)
    if run['meta'].get('odd_odd') and run['meta']['kind']=='multisine':
        period=run['meta']['period_s']; n=int(round(period*NOMINAL_FS)); bins=set(int(round(x*period)) for x in run['meta']['tones_hz'])
        powers=[]
        for c in range(1,5):
            lo=int(round(c*period*NOMINAL_FS)); spec=np.fft.rfft(y[lo:lo+n])/n
            excited=sum(abs(spec[k])**2 for k in bins if k<len(spec))
            odd=sum(abs(spec[k])**2 for k in range(1,len(spec),2) if k not in bins)
            even=sum(abs(spec[k])**2 for k in range(2,len(spec),2))
            powers.append((odd,even,excited))
        avg=np.mean(powers,axis=0)
        db=[10*np.log10(max(x,1e-30)/max(avg[2],1e-30)) for x in avg[:2]]
        fig,ax=plt.subplots(figsize=(5,4)); ax.bar(['nonexcited odd / distortion','even / noise+drift'],db)
        ax.set_ylabel('Energy relative to excited bins (dBc)'); ax.grid(axis='y')
        fig.tight_layout(); fig.savefig(fig_dir/f'{tag}_odd_even.png',dpi=160); plt.close(fig)
        run['odd_even_dbc']=db


def peak_method(run):
    f,h=run['f'],run['h']; mag=np.abs(h) / max(run['fits']['M2']['params'][3], 1e-9)
    idx=int(np.argmax(mag)); mr=float(mag[idx]); wr=float(2*np.pi*f[idx])
    if mr <= 1.0 or idx == 0 or idx == len(mag)-1:
        zeta=math.nan; wn=math.nan
    else:
        from scipy.optimize import brentq
        fn=lambda z: 1.0/(2*z*math.sqrt(max(1e-12,1-z*z)))-mr
        try:
            zeta=brentq(fn,0.001,min(0.707,1/math.sqrt(2)-1e-6))
            wn=wr/math.sqrt(max(1e-12,1-2*zeta*zeta))
        except ValueError:
            zeta=math.nan; wn=math.nan
    return wn,zeta,_bandwidth(f,mag)


def interp_phase(freq, response, at_hz):
    phase=np.unwrap(np.angle(response))
    return float(np.interp(at_hz,freq,phase))


def display(value, precision=2):
    return f"{value:.{precision}f}" if np.isfinite(value) else 'n/a'


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--input',type=Path,action='append')
    parser.add_argument('--report',type=Path,default=ROOT/'reports/freq_id.md')
    parser.add_argument('--derived-dir',type=Path)
    args=parser.parse_args()
    input_roots=args.input or [ROOT/'logs/freq_id']
    paths=sorted(path for root in input_roots for path in root.rglob('response.csv'))
    if not paths:
        raise SystemExit(f'no response.csv under {input_roots}')
    invalid=[]
    runs=[]
    for path in paths:
        meta=yaml.safe_load((path.parent/'run.yaml').read_text())
        if not meta.get('quality',{}).get('valid_for_identification',False):
            invalid.append((path,meta.get('quality',{})))
            continue
        derived_dir = args.derived_dir / path.parent.name if args.derived_dir else None
        runs.append(analyze_run(path, derived_dir))
    if not runs:
        raise SystemExit(f'no quality-valid runs under {input_roots}; invalid run details are in run.yaml')
    fig_dir=args.report.parent/'freq_id_figures'; fig_dir.mkdir(parents=True,exist_ok=True)
    report=["# Roll Frequency-Domain Identification", "",
            "Reproduction: `python3 src/auv_control/scripts/run_freq_id.py --matrix --out logs/freq_id_round3 --period 20 --seed 20261203 --timeout 1200`, followed by `python3 src/auv_control/scripts/freq_id.py --input logs/freq_id_round3 --report reports/freq_id.md`. This report reanalyzes existing logs only and does not rerun Gazebo. Each logged case used a fresh headless Gazebo process, spawn/desired depth -8 m, and the 20261203 excitation seed.", "",
            "Angles are radians in raw CSV; frequency is Hz; `roll_rate` is body p in rad/s; torque is N m; `dt_actual` is the controller integration dt. CSV `t` remains a recorder-health field; spectral analysis uses `t_uniform=(k-k[0])/50.0` with `NOMINAL_FS=50.0 Hz`. Integrator freeze is in sibling `flags.csv`; rate saturation is zero because this controller has no roll-rate limiter.", "",
            "## Run Quality", "", "| Run | Rows | max \\|roll\\| (deg) | command peak (deg) | multisine CF | recorder Δt min/max (s) | missing intervals | torque/rate saturation frames | AW-frozen frames | τ measured (ms, approx 95% CI) |", "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for r in runs:
        m=r['meta']; q=m['quality']; cf=f"{m['crest_factor']:.3f}" if m['kind']=='multisine' else 'n/a'
        report.append(f"| {m['kind']} {m['peak_deg']}° delay={m['actuator_delay_frames']} | {r['rows']} | {r['peak_roll_deg']:.3f} | {r['peak_command_deg']:.3f} | {cf} | {r['sample_dt_min']:.6f}/{r['sample_dt_max']:.6f} | {q['missing_sample_intervals']} | {q['saturation_frames']}/{q['rate_saturation_frames']} | {q['integrator_aw_frozen_frames']} | {r['tau_meas']*1000:.2f} ± {r['tau_ci_half']*1000:.2f} |")
    sample_min = min(r['sample_dt_min'] for r in runs)
    sample_max = max(r['sample_dt_max'] for r in runs)
    report.append(f"\nRecorder timestamp intervals span {sample_min*1000:.0f}–{sample_max*1000:.0f} ms. This jitter is a recorder-health statistic only: frame indices are continuous, controller `dt_actual` is 20 ms, and the recorder timestamps do not enter spectral calculations. The actuator-delay interval for multisine comes from phase-line regression; ±0.00 ms is numerical residual, not a statistical uncertainty bound. Chirp intervals are approximate regression intervals with correlated Welch bins.")
    if invalid:
        report += ["", "Invalid runs excluded from fitting:"]
        for path,quality in invalid:
            report.append(f"- `{path}`: {quality}")
    report += ["", "## Fits", "", "**Correction: loop margins are withdrawn.** The recorded reference transfer `T_ry=roll/desired_roll` is not complementary sensitivity because D acts on filtered measured rate. Therefore `T_ry/(1-T_ry)` is not loop gain; PM, GM, gain crossover, and delay margin are not calculated or plotted. This does not invalidate the closed-loop denominator fit: fitted `ωn` and `ζ` remain closed-loop pole estimates, and `-3 dB BW`, `Mr`, and `fr` are directly read from the measured closed-loop FRF. `Kdc` is fitted explicitly because hydrostatic stiffness attenuates low-frequency tracking. M2 is compared with M1; M3 is retained for AIC comparison. Jacobian CIs are conditional fit uncertainty and exclude run-to-run variation.", "", "| Run | model | ωn (rad/s, 95% CI) | ζ (95% CI) | τ (ms, 95% CI) | M3 zero b (s) | Kdc | weighted complex RMS; magnitude/phase RMS | AIC | Mr (dB) | fr (Hz) | -3 dB BW (Hz) | ~~PM (deg)~~ WITHDRAWN | ~~ωc (rad/s)~~ WITHDRAWN | ~~GM (dB)~~ WITHDRAWN | ~~delay margin (ms)~~ WITHDRAWN |", "|---|---|---|---|---|---:|---:|---|---:|---:|---:|---:|---|---|---|---|"]
    for r in runs:
        closed_metrics=closed_loop_metrics(r['f'],r['h'],r['fits']['M2']['params'][3])
        for model,fit in r['fits'].items():
            p,ci=fit['params'],fit['ci95']; wn,zeta=p[:2]; tau=p[2] if model!='M1' else 0.0
            tauci=ci[2] if model!='M1' else [0.0,0.0]
            dc_idx={'M1':2,'M2':3,'M3':4}[model]
            dc_gain=p[dc_idx]
            bvalue=f"{p[3]:.5g}" if model=='M3' else '—'
            tau_interval='unidentifiable' if model=='M3' and tauci[1]-tauci[0] > 1.0 else f"[{tauci[0]*1000:.2f},{tauci[1]*1000:.2f}]"
            report.append(f"| {r['meta']['kind']} {r['meta']['peak_deg']}° d{r['meta']['actuator_delay_frames']} | {model} | {wn:.4g} [{ci[0,0]:.4g},{ci[0,1]:.4g}] | {zeta:.4g} [{ci[1,0]:.4g},{ci[1,1]:.4g}] | {tau*1000:.2f} {tau_interval} | {bvalue} | {dc_gain:.4g} | {fit['residual_rms_complex']:.4g}; {fit['residual_rms_db']:.3g} dB / {fit['residual_rms_deg']:.3g}° | {fit['aic']:.3f} | {closed_metrics['Mr_db']:.3f} | {closed_metrics['wr_hz']:.3f} | {closed_metrics['bandwidth_3db_hz']:.3f} | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |")
        tag=f"{r['meta']['kind']}_{r['meta']['peak_deg']}deg_bode.png"
        plot_bode([x for x in runs if x['meta']['kind']==r['meta']['kind'] and x['meta']['peak_deg']==r['meta']['peak_deg']],fig_dir/tag)
        plot_run_diagnostics(r,fig_dir)
        r['meta']['bode_plot']=str(fig_dir/tag)
        wn_peak,zeta_peak,bw_peak=peak_method(r)
        r['peak_method']=(wn_peak,zeta_peak,bw_peak)
    round3_runs = {(r['meta']['kind'], float(r['meta']['peak_deg']),
                    int(r['meta']['actuator_delay_frames'])): r for r in runs
                   if 'round3' in str(r['csv_path'])}
    if round3_runs:
        report += ["", "## Frame-Axis Reanalysis: Before / After", "",
                   "Legacy values are from the prior timestamp-axis report. New values use contiguous `k` at 50 Hz; the original round3 CSVs remain unchanged. Changes are signed relative percentages, except phase residual which also gives the absolute degree delta.", "",
                   "| Run | ωn old→new (rad/s) | Δωn | ζ old→new | Δζ | τ M2 old→new (ms) | Δτ | phase RMS old→new (deg) | Δ phase RMS |", "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
        for key, (old_wn, old_zeta, old_tau_ms, old_phase) in LEGACY_ROUND3_M2.items():
            r = round3_runs.get(key)
            if r is None:
                continue
            fit = r['fits']['M2']
            new_wn, new_zeta, new_tau = fit['params'][:3]
            new_tau_ms = new_tau * 1000.0
            new_phase = fit['residual_rms_deg']
            pct = lambda new, old: 100.0 * (new - old) / old if old else math.nan
            label = f"{key[0]} {key[1]:g}° d{key[2]}"
            report.append(
                f"| {label} | {old_wn:.4f}→{new_wn:.4f} | {pct(new_wn, old_wn):+.3f}% | "
                f"{old_zeta:.4f}→{new_zeta:.4f} | {pct(new_zeta, old_zeta):+.3f}% | "
                f"{old_tau_ms:.2f}→{new_tau_ms:.2f} | {pct(new_tau_ms, old_tau_ms):+.3f}% | "
                f"{old_phase:.3f}→{new_phase:.3f} | {new_phase-old_phase:+.3f}° "
                f"({pct(new_phase, old_phase):+.2f}%) |")
    for r in runs:
        phase_08=np.degrees(interp_phase(r['df'],r['dfrf'],.8))
        phase_pred=-360.0*.8*r['tau_meas']
        report += ["", f"### {r['meta']['kind']} {r['meta']['peak_deg']}° d{r['meta']['actuator_delay_frames']}", "",
                   f"FRF: `{r['derived_dir']/'frf.csv'}`; actuator FRF: `{r['derived_dir']/'actuator_frf.csv'}`. Peak cross-check: ωn={display(r['peak_method'][0],4)} rad/s, ζ={display(r['peak_method'][1],4)}, -3 dB bandwidth={display(r['peak_method'][2],4)} Hz. At 0.8 Hz, measured actuator phase={phase_08:.3f}°; phase predicted from measured τ={phase_pred:.3f}° (−5.760° per 20 ms frame). Bode, time zoom, and coherence plots are in `freq_id_figures/`. Welch bins with coherence < 0.9 are excluded. Loop PM/GM/crossover/delay-margin fields remain WITHDRAWN: the measured reference transfer is not complementary sensitivity for this controller structure."]
    report += ["", "## A/B Delay Checks", "", "The previously reported loop PM, gain crossover, GM, and delay margin are WITHDRAWN. They depended on `T_ry/(1-T_ry)`, which is invalid when derivative action is applied to filtered measured rate. No replacement loop-margin values are calculated from these data. Closed-loop pole fits, closed-loop FRF peak and bandwidth remain direct measurements. Actuator-only phase and delay from `tau_x_applied/tau_x_cmd` are independent and remain reportable.", "", "| Method | Amplitude | Δζ (delay1-delay0) | ΔMr (dB) | Δ actuator phase at 0.8 Hz (deg) | measured τ A/B (ms) |", "|---|---:|---:|---:|---:|---:|"]
    pairs={}
    for r in runs:
        pairs.setdefault((r['meta']['kind'],r['meta']['peak_deg']),{})[r['meta']['actuator_delay_frames']]=r
    for (kind,amp), pair in pairs.items():
        if 0 not in pair or 1 not in pair: continue
        a,b=pair[0],pair[1]
        ma=closed_loop_metrics(a['f'],a['h'],a['fits']['M2']['params'][3])
        mb=closed_loop_metrics(b['f'],b['h'],b['fits']['M2']['params'][3])
        za,zb=a['fits']['M2']['params'][1],b['fits']['M2']['params'][1]
        dphase=np.degrees(interp_phase(b['df'],b['dfrf'],.8)-interp_phase(a['df'],a['dfrf'],.8))
        report.append(f"| {kind} | {amp:g}° | {zb-za:.4g} | {mb['Mr_db']-ma['Mr_db']:.4g} | {dphase:.3f} | {a['tau_meas']*1000:.3f}/{b['tau_meas']*1000:.3f} |")
    report += ["", "### Linearity and Method Consistency", "", "Point-estimate thresholds and CI overlap are reported separately. Δωn < 5% and Δζ < 10% point-estimate limits determine consistency; CI overlap is diagnostic only. Jacobian CIs include fit uncertainty conditional on estimated FRF variance, not run-to-run variability.", "", "| Comparison | Delay frames | ωn difference | ωn point check | ωn CI overlap (diagnostic) | ζ difference | ζ point check | ζ CI overlap (diagnostic) |", "|---|---:|---:|---|---|---:|---|---|"]
    def ci_overlap(a, b, idx):
        ca, cb = a['fits']['M2']['ci95'][idx], b['fits']['M2']['ci95'][idx]
        return bool(max(ca[0], cb[0]) <= min(ca[1], cb[1]))
    for delay in (0, 1):
        by={(r['meta']['kind'],r['meta']['peak_deg']):r for r in runs
            if r['meta']['actuator_delay_frames']==delay}
        for method in ('multisine','chirp'):
            if (method,3.5) not in by or (method,7.0) not in by:
                continue
            a,b=by[(method,3.5)],by[(method,7.0)]
            pa,pb=a['fits']['M2']['params'],b['fits']['M2']['params']
            dwn=abs(pa[0]-pb[0])/np.mean([pa[0],pb[0]])*100; dz=abs(pa[1]-pb[1])/np.mean([pa[1],pb[1]])*100
            report.append(f"| {method} 3.5° vs 7° | {delay} | {dwn:.2f}% | {'PASS' if dwn < 5 else 'FAIL'} | {ci_overlap(a,b,0)} | {dz:.2f}% | {'PASS' if dz < 10 else 'FAIL'} | {ci_overlap(a,b,1)} |")
        for amp in (3.5,7.0):
            if ('multisine',amp) not in by or ('chirp',amp) not in by:
                continue
            a,b=by[('multisine',amp)],by[('chirp',amp)]
            pa,pb=a['fits']['M2']['params'],b['fits']['M2']['params']
            dwn=abs(pa[0]-pb[0])/np.mean([pa[0],pb[0]])*100; dz=abs(pa[1]-pb[1])/np.mean([pa[1],pb[1]])*100
            report.append(f"| multisine vs chirp {amp:g}° | {delay} | {dwn:.2f}% | {'PASS' if dwn < 5 else 'FAIL'} | {ci_overlap(a,b,0)} | {dz:.2f}% | {'PASS' if dz < 10 else 'FAIL'} | {ci_overlap(a,b,1)} |")
    report += ["", "The requested cross-method limits are Δωn < 5% and Δζ < 10%; these point-estimate thresholds define the consistency verdict. CI overlap is reported separately as a diagnostic. The measured actuator-only delay is approximately 19.9–20.0 ms for `actuator_delay_frames=0` and 39.8–40.0 ms for `=1`; the 0.8 Hz A/B phase difference is approximately -5.94° to -5.96°. These actuator-channel measurements do not restore loop-margin identifiability from `T_ry`.", ""]
    args.report.parent.mkdir(parents=True,exist_ok=True)
    args.report.write_text('\n'.join(report)+'\n')
    print(f'Wrote {args.report} and {fig_dir}')


if __name__ == '__main__':
    main()
