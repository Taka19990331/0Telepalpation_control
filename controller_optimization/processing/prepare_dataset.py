#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Build a minimal multirate dataset for offline external-torque estimation.

Place this file in controller_optimization/processing/.
Run: python processing/prepare_dataset.py  # process new/incomplete experiments
     python processing/prepare_dataset.py --experiment <experiment_id>
     python processing/prepare_dataset.py --force  # rebuild all experiments
Dependencies: numpy pandas scipy

Motor inputs are untouched, at 2 kHz. Noncausal acceleration is used only
internally to construct the Leptrino labels, and is never saved in the NPZ.
"""
from __future__ import annotations

import argparse
import json
import re
import tempfile
import zipfile
from pathlib import Path

import numpy as np
import pandas as pd
from scipy import signal

EXPERIMENT_PATTERN = re.compile(r'[0-9]{8}_[0-9]{6}_[0-9]{6}')
DATASET_KEYS = {'t_motor', 'q', 'dq', 'tau_cmd', 'tau_fb', 't_lep', 'tau_true', 'tau_true_filt'}
FS_MOTOR = 2000.0
FS_LEP_NOMINAL = 1200.0
ACC_ORDER = 4
LEP_ORDER = 4
MOTOR_COLUMNS = ['sample_index', 'timestamp_us', 'position_rad', 'speed_rad_s',
                 'input_torque_nm', 'ak_output_torque_estimate_nm']
LEP_COLUMNS = ['sample_index', 'time_pc_ns', 'Mz_Nm_tare']


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def load_columns(path, columns, int_columns):
    frame = pd.read_csv(path, usecols=columns, dtype={c: 'int64' for c in int_columns})
    if len(frame) < 100 or not np.isfinite(frame.to_numpy(dtype=np.float64)).all():
        raise ValueError(f'Too few samples or invalid values: {path}')
    if np.any(np.diff(frame['sample_index'].to_numpy()) != 1):
        raise ValueError(f'Nonconsecutive sample indices: {path}; do not silently bridge gaps.')
    return frame


def load_inertia(path, override):
    """Read the identified inertia, never uncertainty/statistics fields."""
    if override is not None:
        j, source = override, 'explicit --j-lep override'
    else:
        info = read_json(path)
        try:
            j = info['model']['J_kg_m2']
        except (KeyError, TypeError) as exc:
            raise ValueError(f'Missing model.J_kg_m2 in {path}; specify --j-lep explicitly.') from exc
        source = f'{path.name}:model.J_kg_m2'
    if isinstance(j, bool) or not isinstance(j, (int, float)) or not np.isfinite(j) or j <= 0:
        raise ValueError('J_lep must be a positive finite number [kg m^2].')
    return float(j), source


def offline_acceleration(q, fs, cutoff):
    """Same main estimator as acceleration.py: 4th-order LPF + two gradients."""
    sos = signal.butter(ACC_ORDER, cutoff, fs=fs, btype='lowpass', output='sos')
    q_smooth = signal.sosfiltfilt(sos, q)
    return np.gradient(np.gradient(q_smooth, 1.0/fs, edge_order=2), 1.0/fs, edge_order=2)


def sync_motor(stamp, info):
    """Teensy microseconds -> relative PC-clock seconds (pre/post affine map)."""
    try:
        pre, post = info['sync_pre'], info['sync_post']
        pc0, pc1 = int(pre['representative_pc_ns']), int(post['representative_pc_ns'])
        us0, us1 = int(pre['representative_teensy_us']), int(post['representative_teensy_us'])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError('Valid pre/post synchronization anchors required in sync_info.json.') from exc
    if pc1 <= pc0 or us1 <= us0:
        raise ValueError('Invalid synchronization anchor order.')
    scale = (pc1-pc0)/(us1-us0)  # ns/us
    if not 990 < scale < 1010:
        raise ValueError(f'Implausible Teensy clock slope: {scale} ns/us.')
    t_motor_pc = (stamp-us0).astype(np.float64)*(scale*1e-9)
    return t_motor_pc, pc0, scale, us0


def estimate_lep_time(idx, pc_ns, pc_anchor_ns, block_s):
    """Estimate sample times from PC arrival times without resampling torque.

    Local median residual knots suppress USB/batch timing jitter and allow
    slow changes in the sample-index/PC-time relationship over the long run.
    The inferred times are still arrival-based, not hardware sample timestamps.
    """
    n = (idx-idx[0]).astype(np.float64)
    # Subtract the int64 anchor BEFORE conversion to float64.
    arrival = (pc_ns-pc_anchor_ns).astype(np.float64)*1e-9
    if np.any(np.diff(arrival) < 0):
        raise ValueError('Nonmonotonic Leptrino PC timestamps.')
    a, b = np.polyfit(n, arrival, 1)
    if not 0.95*FS_LEP_NOMINAL < 1/a < 1.05*FS_LEP_NOMINAL:
        raise ValueError(f'Implausible Leptrino sample rate: {1/a} Hz.')
    line = a*n+b
    residual = arrival-line
    block = max(100, round(block_s*FS_LEP_NOMINAL))
    # Avoid tiny final blocks by using approximately equal length blocks.
    chunks = np.array_split(np.arange(len(n)), max(1, round(len(n)/block)))
    centers = np.array([np.median(n[c]) for c in chunks])
    offsets = np.array([np.median(residual[c]) for c in chunks])
    # Constant residual outside first/last center, affine nominal clock there.
    fitted = line+np.interp(n, centers, offsets)
    intervals = np.diff(fitted)
    if np.any(intervals <= 0) or np.max(np.abs(intervals/a-1)) > 0.05:
        raise ValueError('Estimated Leptrino timing is irregular; inspect clock fit.')
    return fitted, {
        'global_fit_fs_hz_pc': float(1/a),
        'global_fit_residual_std_ms': float(np.std(residual)*1000),
        'local_fit_residual_std_ms': float(np.std(arrival-fitted)*1000),
        'local_fit_block_s': block_s,
        'local_fit_max_interval_deviation_fraction': float(np.max(np.abs(intervals/a-1))),
    }


def prepare(args):
    root = (args.root or Path(__file__).resolve().parent.parent).resolve()
    raw = root/'dataset'/'raw'/args.experiment
    output = root/'dataset'/'processed'
    info = read_json(raw/'sync_info.json')
    j, j_source = load_inertia(root/'dataset'/'models'/'leptrino_inertia.json', args.j_lep)
    m = load_columns(raw/'teensy_raw.csv', MOTOR_COLUMNS, ('sample_index', 'timestamp_us'))
    lep = load_columns(raw/'leptrino_raw.csv', LEP_COLUMNS, ('sample_index', 'time_pc_ns'))
    stamp = m['timestamp_us'].to_numpy(np.int64)
    intervals = np.diff(stamp)
    if np.any(intervals <= 0) or np.any(np.abs(intervals-500) > 10):
        raise ValueError('Teensy timestamps must be monotonic and within 2% of 500 us.')
    fs_motor = 1e6/float(np.median(intervals))
    if not np.isclose(fs_motor, FS_MOTOR, rtol=0.002):
        raise ValueError(f'Motor median sampling rate differs from 2 kHz: {fs_motor}')
    # Keep actual native Teensy timestamp axis, with origin at first motor sample.
    t_motor = (stamp-stamp[0]).astype(np.float64)*1e-6
    motor_pc, pc_anchor, ns_per_us, us_anchor = sync_motor(stamp, info)
    lep_pc, timing = estimate_lep_time(lep['sample_index'].to_numpy(np.int64),
                                       lep['time_pc_ns'].to_numpy(np.int64), pc_anchor,
                                       args.clock_block_s)
    # Positive --lep-delay-ms moves inferred Leptrino measurement time earlier.
    # Default 0: identified delay is NOT automatically transferable to this setup.
    lep_pc -= args.lep_delay_ms*1e-3
    # Convert to native Teensy seconds so its controller time base remains 2 kHz.
    t_lep_all = (lep_pc-motor_pc[0])/(ns_per_us/1000.0)
    fs_lep = float(1.0/np.median(np.diff(t_lep_all)))
    if not (0 < args.acc_cutoff_hz < fs_motor/2 and 0 < args.lep_cutoff_hz < fs_lep/2):
        raise ValueError('Cutoffs must be positive and below the corresponding Nyquist frequency.')
    q = m['position_rad'].to_numpy(np.float64)
    dq = m['speed_rad_s'].to_numpy(np.float64)
    # Reject a likely wrap rather than differentiate an artificial discontinuity.
    if np.any(np.abs(np.diff(q)) > np.pi):
        raise ValueError('Possible encoder position wrap/jump; inspect before differentiation.')
    alpha = offline_acceleration(q, fs_motor, args.acc_cutoff_hz)
    # Only use overlap. Never extrapolate acceleration to a sensor-only interval.
    overlap = (t_lep_all >= t_motor[0]) & (t_lep_all <= t_motor[-1])
    t_lep = t_lep_all[overlap]
    mz = lep['Mz_Nm_tare'].to_numpy(np.float64)[overlap]
    if len(t_lep) < 100:
        raise ValueError('Insufficient synchronized overlap.')
    alpha_at_lep = np.interp(t_lep, t_motor, alpha)
    # Correct inertia in Leptrino's reaction convention, then convert to applied torque.
    tau_corrected = mz + j*alpha_at_lep
    tau_true = -tau_corrected
    sos = signal.butter(LEP_ORDER, args.lep_cutoff_hz, fs=fs_lep, btype='lowpass', output='sos')
    tau_true_filt = signal.sosfiltfilt(sos, tau_true)
    # Retain ALL motor samples for causal model warmup. Trim label boundaries only,
    # where either noncausal smoothing or numerical differentiation is unreliable.
    guard_acc = max(0.25, 3.0/args.acc_cutoff_hz)
    guard_lep = max(0.05, 3.0/args.lep_cutoff_hz)
    valid = ((t_lep >= t_motor[0]+guard_acc) & (t_lep <= t_motor[-1]-guard_acc)
             & (t_lep >= t_lep[0]+guard_lep) & (t_lep <= t_lep[-1]-guard_lep))
    if not valid.any():
        raise ValueError('No labels remain after filter edge guards.')
    # Explicit allowlist: no acceleration, smoothed q/dq, inertia term, or future
    # data in the motor inputs. Both targets share exactly the same label times.
    fields = dict(t_motor=t_motor, q=q, dq=dq,
                  tau_cmd=m['input_torque_nm'].to_numpy(np.float64),
                  tau_fb=m['ak_output_torque_estimate_nm'].to_numpy(np.float64),
                  t_lep=t_lep[valid], tau_true=tau_true[valid],
                  tau_true_filt=tau_true_filt[valid])
    if any(not np.isfinite(v).all() for v in fields.values()):
        raise ValueError('Nonfinite output values.')
    output.mkdir(parents=True, exist_ok=True)
    stem = f'backdrive_{args.experiment}'
    npz_path = output/f'{stem}.npz'
    json_path = output/f'{stem}_metadata.json'
    status = {key: info.get(key) for key in ('sync_status', 'data_integrity_status', 'integrity_status', 'data_integrity') if key in info}
    metadata = {
        'schema_version': '2.1', 'experiment_id': args.experiment,
        'purpose': 'external torque estimator identification; no feedback controller optimization',
        'input_keys': ['q', 'dq', 'tau_cmd', 'tau_fb'],
        'default_target_key': 'tau_true_filt', 'alternative_target_key': 'tau_true',
        'units': {'t_motor':'s','t_lep':'s','q':'rad','dq':'rad/s','tau_cmd':'Nm',
                  'tau_fb':'Nm','tau_true':'Nm','tau_true_filt':'Nm'},
        'fs_motor_hz': fs_motor, 'fs_lep_hz': fs_lep, 'fs_lep_nominal_hz': FS_LEP_NOMINAL,
        'motor_samples': len(t_motor), 'lep_samples_raw': len(lep), 'lep_samples_output': int(valid.sum()),
        'lep_samples_outside_overlap': int((~overlap).sum()), 'lep_samples_edge_trimmed': int((~valid).sum()),
        'motor_duration_s': float(t_motor[-1]),
        'label_time_range_s': [float(fields['t_lep'][0]), float(fields['t_lep'][-1])],
        'motor_source_columns': dict(zip(['q','dq','tau_cmd','tau_fb'], MOTOR_COLUMNS[2:])),
        'tau_fb_note': 'AK output torque estimate, not an independent torque sensor',
        'tau_cmd_note': 'requested torque before MIT encoding; unchanged',
        'motor_preprocessing': 'none', 'segmentation': False, 'extra_offset_correction': False,
        'acceleration': {'method':'position -> Butterworth -> sosfiltfilt -> np.gradient twice',
                         'order':ACC_ORDER,'cutoff_hz':args.acc_cutoff_hz,'saved_in_npz':False},
        'leptrino': {'source_column':'Mz_Nm_tare','J_kg_m2':j,'J_source':j_source,
                     'inertia_correction_sign':1,'external_torque_sign':-1,
                     'viscous_correction':False,
                     'tau_true_formula':'-(Mz_Nm_tare + J * offline_acceleration_at_lep)',
                     'tau_true':'-(Mz_Nm_tare + J * offline_acceleration_at_lep)',
                     'tau_true_filt':'zero-phase LPF of tau_true',
                     'lpf_order_single_pass':LEP_ORDER,'lpf_cutoff_hz_single_pass':args.lep_cutoff_hz,
                     'acc_edge_guard_s':guard_acc,'lep_edge_guard_s':guard_lep},
        'sync': {'method':'pre/post affine Teensy-PC mapping + local median Leptrino index-PC fit',
                 'pc_anchor_ns':pc_anchor,'teensy_anchor_us':us_anchor,'pc_ns_per_teensy_us':ns_per_us,
                 'lep_delay_ms_applied':args.lep_delay_ms,'sensor_internal_delay_verified':False,
                 'source_status':status,'raw_binary_crc_verified':False,'sync_verified':False, **timing},
        'split_policy':'use same complete chronological sequence for train and validation; not held-out evaluation',
        'warning':'Targets are noncausal estimates; never use as online model inputs. Raw CRC and physical timing are not verified.'
    }
    # Stage both outputs before replacing final files. An interrupted write
    # must not leave a partially written final NPZ. Publish metadata last.
    with tempfile.TemporaryDirectory(prefix='.prepare-', dir=output) as tmp:
        tmp_npz = Path(tmp)/npz_path.name
        tmp_json = Path(tmp)/json_path.name
        np.savez_compressed(tmp_npz, **fields)
        tmp_json.write_text(json.dumps(metadata, indent=2, ensure_ascii=False, allow_nan=False)+'\n', encoding='utf-8')
        tmp_npz.replace(npz_path)
        tmp_json.replace(json_path)
    print(f'Output: {npz_path}\nMetadata: {json_path}')
    print(f'Motor: {len(t_motor):,} samples at {fs_motor:.3f} Hz (all retained)')
    print(f'Leptrino: {valid.sum():,}/{len(lep):,} labels at {fs_lep:.3f} Hz')
    print(f'J_lep={j:.10g} kg m^2 ({j_source})')
    print(f'Default target: tau_true_filt; cutoff={args.lep_cutoff_hz:g} Hz')
    print(f'Clock fit residual std: {timing["global_fit_residual_std_ms"]:.3f} -> {timing["local_fit_residual_std_ms"]:.3f} ms (arrival times only)')
    print('WARNING: Raw binary CRC and physical synchronization have not been verified.')
    return npz_path


def experiment_ids(raw_root):
    """Discover only immediate YYYYMMDD_HHMMSS_microseconds directories."""
    return sorted(p.name for p in raw_root.iterdir()
                  if p.is_dir() and EXPERIMENT_PATTERN.fullmatch(p.name))


def completed_dataset(output, experiment):
    """Lightweight completion check; does not load arrays or verify full CRC."""
    stem = f'backdrive_{experiment}'
    npz_path = output/f'{stem}.npz'
    json_path = output/f'{stem}_metadata.json'
    if not npz_path.is_file() or not json_path.is_file():
        return False
    try:
        meta = read_json(json_path)
        if (meta.get('experiment_id') != experiment
                or meta.get('schema_version') != '2.1'
                or meta.get('leptrino', {}).get('external_torque_sign') != -1
                or meta.get('default_target_key') != 'tau_true_filt'):
            return False
        with zipfile.ZipFile(npz_path) as z:
            return set(z.namelist()) == {f'{key}.npy' for key in DATASET_KEYS}
    except (OSError, ValueError, AttributeError, TypeError, zipfile.BadZipFile):
        return False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--experiment', default=None,
                        help='Process/rebuild a single experiment ID; default: discover new experiments')
    parser.add_argument('--force', action='store_true',
                        help='Rebuild all discovered experiments, including existing datasets')
    parser.add_argument('--root', type=Path, default=None)
    parser.add_argument('--acc-cutoff-hz', type=float, default=10.0)
    parser.add_argument('--lep-cutoff-hz', type=float, default=50.0)
    parser.add_argument('--j-lep', type=float, default=None, help='Explicit inertia override [kg m^2]')
    parser.add_argument('--clock-block-s', type=float, default=2.0)
    parser.add_argument('--lep-delay-ms', type=float, default=0.0)
    args = parser.parse_args()
    if not np.isfinite(args.clock_block_s) or args.clock_block_s <= 0 or not np.isfinite(args.lep_delay_ms):
        parser.error('Invalid clock block or delay.')
    if not all(np.isfinite(fc) and fc > 0 for fc in (args.acc_cutoff_hz, args.lep_cutoff_hz)):
        parser.error('Cutoffs must be positive and finite.')
    args.root = (args.root or Path(__file__).resolve().parent.parent).resolve()
    raw_root = args.root/'dataset'/'raw'
    output = args.root/'dataset'/'processed'
    if not raw_root.is_dir():
        parser.exit(1, f'ERROR: Raw directory not found: {raw_root}\n')
    explicit = args.experiment is not None
    if explicit:
        if not EXPERIMENT_PATTERN.fullmatch(args.experiment):
            parser.error('Experiment must match YYYYMMDD_HHMMSS_microseconds.')
        ids = [args.experiment]
    else:
        try:
            ids = experiment_ids(raw_root)
        except OSError as exc:
            parser.exit(1, f'ERROR: {exc}\n')
    if not ids:
        print(f'No experiment directories found in {raw_root}.')
        return
    print(f'Found {len(ids)} experiment(s) in {raw_root}')
    processed, skipped, failed = [], [], []
    for experiment in ids:
        if not (explicit or args.force) and completed_dataset(output, experiment):
            print(f'[SKIP] {experiment}: dataset and metadata already exist.')
            skipped.append(experiment)
            continue
        args.experiment = experiment
        print(f'\n[PROCESS] {experiment}', flush=True)
        try:
            missing = [name for name in ('teensy_raw.csv', 'leptrino_raw.csv', 'sync_info.json')
                       if not (raw_root/experiment/name).is_file()]
            if missing:
                raise ValueError('Missing required files: ' + ', '.join(missing))
            prepare(args)
        except (ValueError, OSError, KeyError, TypeError) as exc:
            print(f'[ERROR] {experiment}: {exc}')
            failed.append(experiment)
        else:
            processed.append(experiment)
            print(f'[DONE] {experiment}')
    print(f'\nSummary: processed={len(processed)}, skipped={len(skipped)}, failed={len(failed)}')
    if failed:
        print('Failed experiments: ' + ', '.join(failed))
        parser.exit(1)


if __name__ == '__main__':
    main()
