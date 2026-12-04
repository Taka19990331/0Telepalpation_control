"""In-sample and fixed-parameter out-of-sample metrics and figures."""
import csv
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy.signal import welch
from .dataset import load, load_split, at_lep, output_dir, DT, ROOT, DEFAULT_ID
from .estimator import estimate, q_matrices
from .parameters import initial, specs, boundary_warnings
from .optimize import parser, write_json, config

def metrics(target, prediction):
    e = prediction - target
    variance = float(np.sum((target - target.mean()) ** 2))
    corr = (float(np.corrcoef(target, prediction)[0, 1])
            if np.std(target) > 0 and np.std(prediction) > 0 else None)
    return dict(MSE=float(np.mean(e**2)), RMSE=float(np.sqrt(np.mean(e**2))),
        MAE=float(np.mean(np.abs(e))), mean_error=float(e.mean()),
        maximum_absolute_error=float(np.max(np.abs(e))),
        R2=float(1 - np.sum(e**2) / variance) if variance > 0 else None,
        correlation_coefficient=corr)

def discrete_response(A, B, direct, frequencies):
    """Responses from v and r; first column is J*sQ, second is Q."""
    C = np.array([1., 0.])
    D = np.array([direct, 0.])
    return np.array([C @ np.linalg.solve(np.exp(2j*np.pi*f*DT)*np.eye(2)-A, B) + D
                     for f in frequencies])

def evaluation_dir(dataset_id, order, smoke=False, source_dataset_id=None):
    if source_dataset_id is None:
        return output_dir(dataset_id, order, smoke)
    if smoke:
        raise ValueError('--smoke cannot be combined with --source-dataset-id')
    return ROOT / 'results' / 'validation' / source_dataset_id / dataset_id / f'q{order}'

def evaluate(d, dataset_id, order, smoke=False, compare_raw=False,
             source_dataset_id=None, source_data=None):
    validation = source_dataset_id is not None
    source_id = source_dataset_id if validation else dataset_id
    source = (source_data if source_data is not None else load(source_id)) if validation else d
    source_folder = output_dir(source_id, order, smoke)
    cfg = json.loads((source_folder / 'run_config.json').read_text())
    current_cfg = json.loads(json.dumps(config(source, source_id, order, smoke)))
    provenance = {}
    if validation:
        # Binary identity and numerical reproducibility are checked separately.
        if {k: v for k, v in cfg.items() if k != 'fingerprint'} != {
                k: v for k, v in current_cfg.items() if k != 'fingerprint'}:
            raise ValueError('Source model configuration differs from study')
        for data in (source, d):
            lep = data['metadata']['leptrino']
            if (lep.get('external_torque_sign') != -1 or
                    lep.get('inertia_correction_sign') != 1 or
                    lep.get('tau_true_formula') != '-(Mz_Nm_tare + J * offline_acceleration_at_lep)'):
                raise ValueError('Missing or incompatible applied-external-torque convention')
    elif cfg != current_cfg:
        raise ValueError('Evaluation configuration differs from study')
    best = json.loads((source_folder / 'best_params.json').read_text())
    if best['dataset_id'] != source_id or best['q_order'] != order or best['target_key'] != 'tau_true_filt':
        raise ValueError('Source parameter identity mismatch')
    p = best['parameters']
    if validation:
        source_y = estimate(source['q'], source['dq'], source['tau_fb'], p, order)
        source_yp = at_lep(source, source_y)
        differences = {}
        with np.load(source_folder / 'predictions.npz', allow_pickle=False) as saved:
            for key, values in [('t_motor', source['t_motor']), ('t_lep', source['t_lep']),
                                ('tau_true_filt', source['tau_true_filt']), ('tau_hat', source_y),
                                ('tau_hat_at_lep', source_yp)]:
                if saved[key].shape != values.shape or not np.allclose(saved[key], values, atol=1e-10, rtol=1e-10):
                    raise ValueError(f'Source numerical reproduction failed: {key}')
                differences[key] = float(np.max(np.abs(saved[key] - values)))
        reproduced = metrics(source['tau_true_filt'], source_yp)
        saved_metrics = json.loads((source_folder / 'metrics.json').read_text())['best']
        if not np.isclose(reproduced['RMSE'], saved_metrics['RMSE'], atol=1e-10, rtol=1e-10):
            raise ValueError('Source RMSE reproduction failed')
        provenance = dict(source_dataset_id=source_id, evaluation_dataset_id=dataset_id,
            source_best_trial_number=best['best_trial_number'], source_n_trials=best['n_trials'],
            fixed_parameters=p, source_reproduction_metrics=reproduced,
            source_identity_check=dict(binary_fingerprint_matches=cfg['fingerprint'] == source['fingerprint'],
                study_fingerprint=cfg['fingerprint'], regenerated_fingerprint=source['fingerprint'],
                max_absolute_differences=differences, atol=1e-10, rtol=1e-10),
            evaluation_fingerprint=d['fingerprint'],
            torque_convention=d['metadata']['leptrino']['tau_true_formula'])
    folder = evaluation_dir(dataset_id, order, smoke, source_dataset_id)
    return evaluate_fixed(d, folder, order, p,
        performance='out-of-sample evaluation' if validation else 'in-sample fitting performance',
        provenance=provenance,
        timing={} if validation else json.loads((folder / 'timing.json').read_text()),
        compare_raw=compare_raw, convergence_folder=None if validation else folder)

def evaluate_fixed(d, folder, order, p, *, performance, provenance=None, timing=None,
                   compare_raw=False, convergence_folder=None):
    """Shared evaluation and figures for a fixed parameter set and one experiment."""
    folder.mkdir(parents=True, exist_ok=True)
    y = estimate(d['q'], d['dq'], d['tau_fb'], p, order)
    yp = at_lep(d, y)
    if not np.isfinite(y).all():
        raise ValueError('Nonfinite best prediction')
    target, t = d['tau_true_filt'], d['t_lep']
    error = yp - target
    baseline = at_lep(d, estimate(d['q'], d['dq'], d['tau_fb'], initial(order), order))
    result = dict(performance=performance, torque_unit='Nm', **(provenance or {}),
        best=metrics(target, yp), initial=metrics(target, baseline),
        zero_output=metrics(target, np.zeros_like(target)), **(timing or {}),
        boundary_warnings=boundary_warnings(p, order),
        data_warnings=d['metadata'].get('warning'),
        undefined_statistics='R2 or correlation is null for zero variance')
    predictions = dict(t_motor=d['t_motor'], tau_hat=y, t_lep=t,
        tau_hat_at_lep=yp, tau_true_filt=target, error=error)
    if compare_raw:
        result['raw_target_comparison'] = metrics(d['tau_true'], yp)
        predictions.update(tau_true=d['tau_true'], error_raw=yp-d['tau_true'])
    np.savez_compressed(folder / 'predictions.npz', **predictions)
    figures = folder / 'figures'
    figures.mkdir(exist_ok=True)
    def save(name, xlabel, ylabel):
        plt.xlabel(xlabel)
        plt.ylabel(ylabel)
        plt.title(f'Q{order}: {performance}')
        plt.grid(alpha=.25)
        plt.tight_layout()
        plt.savefig(figures / (name + '.png'), dpi=300)
        plt.close()
    plt.figure(figsize=(12, 4))
    plt.plot(t, target, label='Target', lw=.7)
    plt.plot(t, yp, label='Estimate', color='tab:orange', linestyle='--', lw=.7)
    plt.legend()
    save('torque_full', 'Time [s]', 'Torque [Nm]')
    plt.figure(figsize=(12, 4))
    plt.plot(t, error, lw=.6)
    save('error_full', 'Time [s]', 'Estimate - target [Nm]')
    # Fixed 2-second window centered on the largest target increment.
    center = t[np.argmax(np.abs(np.diff(target))) + 1]
    mask = (t >= center - 1) & (t <= center + 1)
    plt.figure(figsize=(10, 4))
    plt.plot(t[mask], target[mask], label='Target')
    plt.plot(t[mask], yp[mask], label='Estimate', color='tab:orange', linestyle='--')
    plt.legend()
    save('torque_zoom', 'Time [s]', 'Torque [Nm]')
    plt.figure(figsize=(5, 5))
    plt.scatter(target, yp, s=.3, alpha=.15, rasterized=True)
    limits = [min(target.min(), yp.min()), max(target.max(), yp.max())]
    plt.plot(limits, limits, 'k--')
    save('scatter', 'Target [Nm]', 'Estimate [Nm]')
    plt.figure()
    plt.hist(error, bins=100)
    save('error_histogram', 'Estimate - target [Nm]', 'Count')
    if convergence_folder is not None:
        plot_convergence(convergence_folder, order, performance)
    intervals = np.diff(t)
    fs = (len(t)-1)/(t[-1]-t[0])
    jitter = float(np.max(np.abs(intervals / intervals.mean() - 1)))
    # More than 0.1% maximum interval deviation is treated as nonuniform.
    uniformize = jitter > .001
    tp = np.linspace(t[0], t[-1], len(t)) if uniformize else t
    result['PSD'] = dict(fs_hz=fs, max_relative_interval_deviation=jitter,
        uniformized=uniformize, threshold=.001,
        method='Welch; linear interpolation only for PSD when nonuniform')
    plt.figure()
    for label, values in [('Target', target), ('Estimate', yp), ('Error', error)]:
        values = np.interp(tp, t, values) if uniformize else values
        freq, power = welch(values, fs=fs, nperseg=min(8192, len(t)))
        plt.loglog(freq[1:], power[1:], label=label,
                   linestyle='--' if label == 'Estimate' else '-')
    plt.legend()
    save('psd', 'Frequency [Hz]', 'PSD [Nm^2/Hz]')
    names = list(specs(order))
    normalized = []
    for name, (lo, hi, _, scale, _) in specs(order).items():
        normalized.append(np.log(p[name]/lo)/np.log(hi/lo) if scale == 'log'
                          else (p[name]-lo)/(hi-lo))
    plt.figure(figsize=(10, 4))
    plt.bar(names, normalized)
    plt.axhline(1., color='k', ls='--')
    plt.xticks(rotation=55, ha='right')
    save('parameter_bounds', 'Parameter (log scale where specified)', 'Fraction of search range')
    f = np.geomspace(.1, 999., 1000)
    A, B, direct, _ = q_matrices(p['J'], p['f_q'], p.get('zeta', 1.), order)
    response = discrete_response(A, B, direct, f)
    fig, axes = plt.subplots(2, 1, figsize=(8, 7), sharex=True)
    for label, h in [('Q', response[:, 1]), ('sQ', response[:, 0]/p['J'])]:
        axes[0].semilogx(f, 20*np.log10(np.maximum(np.abs(h), 1e-30)), label=label)
        axes[1].semilogx(f, np.unwrap(np.angle(h))*180/np.pi, label=label)
    axes[0].set_ylabel('Magnitude [dB]')
    axes[0].legend()
    axes[0].grid(alpha=.25)
    plt.sca(axes[1])
    save('q_frequency_response', 'Frequency [Hz]', 'Phase [deg]')
    write_json(folder / 'metrics.json', result)
    print(f'Q{order}: MSE={result["best"]["MSE"]:.9g}, RMSE={result["best"]["RMSE"]:.9g}', flush=True)
    return result

def plot_convergence(folder, order, performance):
    with (folder / 'trials.csv').open(newline='') as f:
        rows = [r for r in csv.DictReader(f) if r['state'] == 'COMPLETE']
    nums = [int(r['number']) for r in rows]
    losses = np.array([float(r['loss']) for r in rows])
    plt.figure()
    plt.semilogy(nums, losses, '.', label='Trial MSE')
    plt.semilogy(nums, np.minimum.accumulate(losses), label='Best so far')
    plt.legend()
    plt.title(f'Q{order}: {performance}')
    plt.xlabel('Trial number')
    plt.ylabel('MSE [Nm^2]')
    plt.grid(alpha=.25)
    plt.tight_layout()
    (folder / 'figures').mkdir(exist_ok=True)
    plt.savefig(folder / 'figures' / 'convergence.png', dpi=300)
    plt.close()

def evaluate_split(split, datasets, order, smoke=False):
    """Evaluate every split member independently; only train metrics are aggregated."""
    from .optimize import split_config
    split_id = split['split_id']
    folder = output_dir(split_id, order, smoke)
    cfg = json.loads((folder / 'run_config.json').read_text())
    if cfg != json.loads(json.dumps(split_config(split, datasets, order, smoke))):
        raise ValueError('Split evaluation configuration differs from study')
    best = json.loads((folder / 'best_params.json').read_text())
    p = best['parameters']
    results, version_rows = {}, []
    warm = cfg['warm_start']
    for role in ('train', 'validation', 'test'):
        for dataset_id in split[role]:
            data = datasets[dataset_id]
            print(f'{split_id} Q{order}: {role} {dataset_id}', flush=True)
            results[dataset_id] = evaluate_fixed(data,
                folder.parent / 'evaluation' / dataset_id / f'q{order}', order, p,
                performance='in-sample fitting performance' if role == 'train' else 'out-of-sample evaluation',
                provenance=dict(source_split_id=split_id, evaluation_dataset_id=dataset_id,
                    dataset_role=role, source_best_trial_number=best['best_trial_number'],
                    source_n_trials=best['n_trials'], fixed_parameters=p,
                    evaluation_fingerprint=data['fingerprint']))
            v1 = at_lep(data, estimate(data['q'], data['dq'], data['tau_fb'], warm['parameters'], order))
            for version, scores, performance in [
                    ('v1', metrics(data['tau_true_filt'], v1),
                     'in-sample fitting performance' if dataset_id == DEFAULT_ID else 'out-of-sample evaluation'),
                    ('v2_smoke' if smoke else 'v2', results[dataset_id]['best'], results[dataset_id]['performance'])]:
                version_rows.append(dict(dataset_id=dataset_id, dataset_role_v2=role,
                    q_order=order, version=version, performance=performance,
                    n_trials=10000 if version == 'v1' else best['n_trials'], **scores))
    train_metrics = [results[k]['best'] for k in split['train']]
    def aggregate(name):
        values = [m[name] for m in train_metrics]
        return float(np.mean(values)) if all(v is not None for v in values) else None
    summary = {name: aggregate(name) for name in train_metrics[0]}
    summary['RMSE'] = float(np.sqrt(summary['MSE']))
    summary['maximum_absolute_error'] = max(m['maximum_absolute_error'] for m in train_metrics)
    if not np.isclose(summary['MSE'], best['best_loss'], atol=1e-12, rtol=1e-10):
        raise ValueError('Recomputed training mean MSE differs from best objective')
    result = dict(performance='in-sample fitting performance', split=split,
        aggregation='equal_dataset_weight',
        aggregate_statistics='MSE/MAE/mean error/R2/correlation: dataset means; RMSE: sqrt(mean MSE); maximum error: maximum across datasets',
        best=summary, dataset_mse={k: results[k]['best']['MSE'] for k in datasets},
        dataset_metrics={k: r['best'] for k, r in results.items()}, fixed_parameters=p,
        **json.loads((folder / 'timing.json').read_text()),
        boundary_warnings=boundary_warnings(p, order))
    write_json(folder / 'metrics.json', result)
    plot_convergence(folder, order, 'equal-dataset-weight training MSE')
    compare_folder = folder.parent / 'comparison'
    compare_folder.mkdir(exist_ok=True)
    write_json(compare_folder / f'version_comparison_q{order}.json', version_rows)
    with (compare_folder / f'version_comparison_q{order}.csv').open('w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=list(version_rows[0]))
        writer.writeheader()
        writer.writerows(version_rows)
    # Reuse Q1/Q2 comparison for experiments once both evaluations exist.
    for dataset_id in datasets:
        base = folder.parent / 'evaluation' / dataset_id
        if all((base / f'q{o}' / 'metrics.json').exists() for o in (1, 2)):
            comparison(dataset_id, base=base)
    return result

def comparison(dataset_id, smoke=False, source_dataset_id=None, *, base=None):
    if base is None:
        base = evaluation_dir(dataset_id, 1, smoke, source_dataset_id).parent
    folder = base / 'comparison'
    (folder / 'figures').mkdir(parents=True, exist_ok=True)
    results = {f'q{o}': json.loads((base / f'q{o}' / 'metrics.json').read_text()) for o in (1, 2)}
    write_json(folder / 'summary.json', results)
    with (folder / 'summary.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=['model'] + list(results['q1']['best']))
        writer.writeheader()
        for model, r in results.items():
            writer.writerow(dict(model=model, **r['best']))
    fig, axes = plt.subplots(1, 3, figsize=(10, 4))
    for ax, key in zip(axes, ['MSE', 'RMSE', 'MAE']):
        ax.bar(list(results), [r['best'][key] for r in results.values()])
        ax.set_title(key)
        ax.set_ylabel('Nm^2' if key == 'MSE' else 'Nm')
    fig.suptitle(results['q1']['performance'].capitalize())
    fig.tight_layout()
    fig.savefig(folder / 'figures' / 'q_comparison.png', dpi=300)
    plt.close(fig)

def main():
    p = parser()
    p.add_argument('--compare-raw', action='store_true')
    p.add_argument('--source-dataset-id', help='Dataset containing fixed optimized parameters')
    p.add_argument('--split', help='Evaluate an optimized multi-dataset split')
    args = p.parse_args()
    if args.split is not None:
        if args.source_dataset_id is not None or args.dataset_id != DEFAULT_ID or args.compare_raw:
            p.error('--split cannot be combined with --source-dataset-id, --dataset-id, or --compare-raw')
        split, datasets = load_split(args.split)
        orders = [1, 2] if args.order == 'both' else [int(args.order)]
        for order in orders:
            evaluate_split(split, datasets, order, args.smoke)
        if len(orders) == 2:
            comparison(args.split, args.smoke)
        return
    d = load(args.dataset_id)
    if args.source_dataset_id is not None and args.smoke:
        p.error('--source-dataset-id cannot be combined with --smoke')
    if args.source_dataset_id == args.dataset_id:
        p.error('Out-of-sample evaluation requires a different evaluation dataset')
    source = load(args.source_dataset_id) if args.source_dataset_id is not None else None
    orders = [1, 2] if args.order == 'both' else [int(args.order)]
    for order in orders:
        evaluate(d, args.dataset_id, order, args.smoke, args.compare_raw,
                 args.source_dataset_id, source)
    if len(orders) == 2:
        comparison(args.dataset_id, args.smoke, args.source_dataset_id)

if __name__ == '__main__':
    main()
