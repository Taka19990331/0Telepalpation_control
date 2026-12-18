"""Fixed v3/v4 evaluation supplements; never fit or select parameters."""
import csv
import inspect
import json
import sys
from pathlib import Path

import numpy as np
from numba import njit
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from estimation import estimator
from estimation.dataset import ROOT, load_split, at_lep, digest
from estimation.evaluate import evaluate_fixed, metrics
from estimation.parameters import specs


def write(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + '\n', encoding='utf-8')


def table(path, rows):
    with path.open('w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def traced_estimate(d, p):
    # Instrument an in-memory copy of the existing kernel. No estimator file changes.
    source = inspect.getsource(estimator.estimate_kernel.py_func)
    source = source[source.index('def estimate_kernel('):]
    source = source.replace('out = np.empty(n, dtype=np.float64)',
                            'out = np.empty(n, dtype=np.float64)\n    velocity = np.empty(n, dtype=np.float64)')
    source = source.replace('v = dz(vf, delta_vhat)', 'v = dz(vf, delta_vhat)\n        velocity[k] = v')
    source = source.replace('return out', 'return out, velocity')
    namespace = dict(np=np, dz=estimator.dz)
    exec(source, namespace)
    kernel = njit(namespace['estimate_kernel'])
    A, B, direct, g = estimator.q_matrices(p['J'], p['f_q'], p['zeta'], 2)
    torque, velocity = kernel(d['q'], d['dq'], d['tau_fb'], .0005,
        p['J'], p['tc'], p['tc']+p['delta_ts'], p['vs'], p['sigma0'], p['sigma1'], p['sigma2'],
        p['delta_q'], p['delta_v'], p['delta_vhat'], p['delta_tau'], p['f_mix'], p['w0'], p['f_v'],
        p['zeta'], 2, A, B, direct, g)
    reference = estimator.estimate(d['q'], d['dq'], d['tau_fb'], p, 2)
    np.testing.assert_array_equal(torque, reference)
    return torque, velocity


def main():
    split, datasets = load_split('train_v4')
    base = ROOT/'results/estimation/train_v4'
    folder = base/'comparison'
    folder.mkdir(exist_ok=True)
    models = {v: json.loads((ROOT/f'results/estimation/train_{v}/q2/best_params.json').read_text())
              for v in ('v3', 'v4')}
    assert models['v4']['n_trials'] == 10000
    configs = {v: json.loads((ROOT/f'results/estimation/train_{v}/q2/run_config.json').read_text()) for v in models}
    excluded = {'dataset_id', 'split', 'dataset_fingerprints'}
    assert {k: v for k, v in configs['v3'].items() if k not in excluded} == {
        k: v for k, v in configs['v4'].items() if k not in excluded}
    rows, bins = [], []
    traces = {}
    edges = [0., .1, .5, 1., 2., 5., np.inf]
    for role in ('train', 'validation', 'test'):
        for dataset_id in split[role]:
            d = datasets[dataset_id]
            # Common measured native dq bins; identical membership for both models.
            speed = np.abs(at_lep(d, d['dq']))
            for version, model in models.items():
                p = model['parameters']
                dest = (base/'comparison/v3'/dataset_id/'q2' if version == 'v3'
                        else base/'evaluation'/dataset_id/'q2')
                if version == 'v3':
                    evaluate_fixed(d, dest, 2, p, performance='fixed-parameter evaluation',
                        provenance=dict(source_split_id='train_v3', dataset_role_v4=role,
                            fixed_parameters=p, source_best_params_sha256=digest(ROOT/'results/estimation/train_v3/q2/best_params.json')))
                torque, velocity = traced_estimate(d, p)
                prediction = at_lep(d, torque)
                score = metrics(d['tau_true_filt'], prediction)
                rows.append(dict(dataset_id=dataset_id, role=role, version=version, **score))
                np.savez_compressed(dest/'velocity.npz', t_motor=d['t_motor'], velocity_estimate=velocity,
                                    velocity_measured=d['dq'], t_lep=d['t_lep'], common_bin_speed=speed)
                fig, ax = plt.subplots(figsize=(12, 4))
                ax.plot(d['t_motor'], d['dq'], lw=.6, label='Measured dq')
                ax.plot(d['t_motor'], velocity, lw=.6, label=f'{version} fused velocity after dead zone')
                ax.set(xlabel='Time [s]', ylabel='Velocity [rad/s]')
                ax.legend(); ax.grid(alpha=.25); fig.tight_layout()
                fig.savefig(dest/'figures/velocity_full.png', dpi=200); plt.close(fig)
                local = []
                for lo, hi in zip(edges[:-1], edges[1:]):
                    mask = (speed >= lo) & (speed < hi)
                    record = dict(dataset_id=dataset_id, role=role, version=version,
                        speed_range_rad_s=f'[{lo}, {hi})', n=int(mask.sum()))
                    record.update(metrics(d['tau_true_filt'][mask], prediction[mask]) if mask.any()
                                  else {k: None for k in score})
                    local.append(record)
                bins.extend(local)
                table(dest/'speed_error.csv', local)
                fig, ax = plt.subplots(figsize=(8, 4))
                ax.bar([r['speed_range_rad_s'] for r in local], [r['RMSE'] or 0 for r in local])
                ax.set(xlabel='Absolute measured velocity [rad/s]', ylabel='Torque RMSE [Nm]')
                fig.tight_layout(); fig.savefig(dest/'figures/speed_error.png', dpi=200); plt.close(fig)
                if role == 'test': traces[version] = (prediction, velocity)
    table(folder/'v3_v4_metrics.csv', rows)
    table(folder/'v3_v4_speed_error.csv', bins)
    parameters = [dict(parameter=k, unit=models['v4']['parameter_units'][k],
                       v3=models['v3']['parameters'][k], v4=models['v4']['parameters'][k],
                       difference=models['v4']['parameters'][k]-models['v3']['parameters'][k])
                  for k in models['v4']['parameters']]
    table(folder/'v3_v4_parameters.csv', parameters)
    d = datasets[split['test'][0]]
    t, target = d['t_lep'], d['tau_true_filt']
    center = t[np.argmax(np.abs(np.diff(target)))+1]
    for name, mask in [('full', np.ones(len(t), dtype=bool)), ('zoom', np.abs(t-center)<=1)]:
        fig, ax = plt.subplots(figsize=(12, 4))
        ax.plot(t[mask], target[mask], label='Target', lw=.8)
        for version, (y, _) in traces.items(): ax.plot(t[mask], y[mask], label=version, lw=.8)
        ax.set(xlabel='Time [s]', ylabel='Torque [Nm]'); ax.legend(); ax.grid(alpha=.25)
        fig.tight_layout(); fig.savefig(folder/f'unknown_torque_{name}.png', dpi=250); plt.close(fig)
    before = json.loads((base/'protected_before.json').read_text())
    changed = [p for p, h in before.items() if digest(ROOT/p) != h]
    assert not changed, changed
    write(base/'verification.json', dict(protected_files=len(before), modified_protected_files=changed,
        same_v3_optimizer_configuration=True, velocity_trace_torque_bitwise_equal=True,
        test_not_in_objective=True, test_parameter_retuning=False,
        speed_bins='absolute measured dq interpolated to label times; same membership for v3/v4',
        v4_trials=models['v4']['n_trials']))
    write(folder/'v3_v4_metrics.json', rows)
    lines = ['# LuGre-RFOB v4 Q2 evaluation', '', '10,000 trials; fixed parameters for all evaluations.',
        'Training objective: mean per-experiment MSE (equal dataset weight).',
        'v3 optimizer, bounds, estimator hash and warm start verified identical.', '',
        '| Dataset | Role | v3 RMSE [Nm] | v4 RMSE [Nm] |', '|---|---|---:|---:|']
    for dataset_id in datasets:
        pair = {r['version']: r for r in rows if r['dataset_id']==dataset_id}
        lines.append(f"| {dataset_id} | {pair['v4']['role']} | {pair['v3']['RMSE']:.9f} | {pair['v4']['RMSE']:.9f} |")
    lines += ['', 'Velocity is the actual fused, filtered, dead-zone velocity consumed by LuGre/RFOB.',
        'Velocity traced from an in-memory instrumented kernel; torque verified bitwise equal to original.',
        'Speed bins use common measured dq, never model-dependent bin membership.',
        'Empty bins are null in CSV; their bar height is zero.',
        'Existing evaluate_split version_comparison_q2.* uses legacy v2 labels for the current split;',
        'use comparison/v3_v4_* for the explicitly identified v3/v4 comparison.',
        'Teacher uses offline noncausal filtering; raw CRC and physical synchronization are not independently verified.',
        f'Protected existing files unchanged: {len(before)}.', '',
        'Added files: dataset/splits/train_v4.json; six processed NPZ/metadata files;',
        'processing/evaluate_v4_comparison.py; results/estimation/train_v4/**.']
    (base/'REPORT.md').write_text('\n'.join(lines)+'\n', encoding='utf-8')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
