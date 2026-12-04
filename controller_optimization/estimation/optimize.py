"""Independent, resumable Optuna CMA-ES studies (serial only)."""
import argparse
import csv
import hashlib
import json
import time
from pathlib import Path
import numpy as np
import optuna
from . import estimator
from .dataset import DEFAULT_ID, DT, load, load_split, at_lep, output_dir
from .parameters import MODEL_VERSION, specs, initial, suggest

def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False), encoding='utf-8')

def config(d, dataset_id, order, smoke):
    return dict(schema_version=1, dataset_id=dataset_id, fingerprint=d['fingerprint'],
                model_version=MODEL_VERSION,
                estimator_sha256=hashlib.sha256(Path(estimator.__file__).read_bytes()).hexdigest(),
                parameter_specs=specs(order), q_order=order, dt_s=DT,
                fs_motor_hz=2000., target_key='tau_true_filt', loss='MSE',
                optimizer='Optuna CmaEsSampler', seed=42, n_startup_trials=20,
                n_jobs=1, smoke=smoke, performance='in-sample fitting performance')

def dataset_losses(datasets, p, order):
    """One fresh estimator call per experiment; never concatenate sequences."""
    losses = {}
    for dataset_id, d in datasets.items():
        y = estimator.estimate(d['q'], d['dq'], d['tau_fb'], p, order)
        with np.errstate(over='ignore', invalid='ignore'):
            mse = float(np.mean((at_lep(d, y) - d['tau_true_filt']) ** 2))
        losses[dataset_id] = mse if np.isfinite(y).all() and np.isfinite(mse) else None
    return losses

def split_config(split, datasets, order, smoke):
    cfg = config(next(iter(datasets.values())), split['split_id'], order, smoke)
    cfg.pop('fingerprint')
    source = output_dir(DEFAULT_ID, order) / 'best_params.json'
    warm = json.loads(source.read_text())
    if (warm['n_trials'] != 10000 or warm['q_order'] != order or warm['dataset_id'] != DEFAULT_ID
            or warm['model_version'] != MODEL_VERSION or warm['target_key'] != 'tau_true_filt'):
        raise ValueError('Warm start must be the version-1 10000-trial result')
    if warm['parameter_bounds'] != {k: list(v[:2]) for k, v in specs(order).items()}:
        raise ValueError('Warm-start search bounds differ')
    cfg.update(split=split, dataset_fingerprints={k: v['fingerprint'] for k, v in datasets.items()},
        loss='mean of per-dataset MSE', aggregation='equal_dataset_weight',
        warm_start=dict(dataset_id=DEFAULT_ID, n_trials=warm['n_trials'],
            best_trial_number=warm['best_trial_number'],
            best_params_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
            parameters={k: warm['parameters'][k] for k in specs(order)}))
    return cfg

def run(d, dataset_id, order, trials, smoke, split=None, datasets=None):
    folder = output_dir(dataset_id, order, smoke)
    folder.mkdir(parents=True, exist_ok=True)
    cfg = json.loads(json.dumps(split_config(split, datasets, order, smoke) if split is not None
                                else config(d, dataset_id, order, smoke)))
    cp = folder / 'run_config.json'
    if cp.exists():
        if json.loads(cp.read_text()) != cfg:
            raise ValueError(f'Study configuration mismatch: {cp}')
    elif (folder / 'study.db').exists():
        raise ValueError('Existing study has no configuration; refusing to mix runs')
    else:
        write_json(cp, cfg)
    sampler = optuna.samplers.CmaEsSampler(seed=42, n_startup_trials=20)
    convention = ('_applied_external' if d['metadata'].get('leptrino', {}).get('external_torque_sign') == -1 else '')
    study = optuna.create_study(direction='minimize', sampler=sampler,
        storage='sqlite:///' + (folder / 'study.db').resolve().as_posix(),
        study_name=f'{dataset_id}_q{order}{convention}', load_if_exists=True)
    if not study.trials:
        p = initial(order)
        study.enqueue_trial(p)
        study.enqueue_trial({k: (0. if k.startswith('delta_') and k != 'delta_ts' else v)
                             for k, v in p.items()})
        if split is not None:
            study.enqueue_trial(cfg['warm_start']['parameters'])
    train_data = ({k: datasets[k] for k in split['train']} if split is not None
                  else {dataset_id: d})
    def compute(p):
        losses = dataset_losses(train_data, p, order)
        loss = float(np.mean(list(losses.values()))) if all(v is not None for v in losses.values()) else None
        if loss is not None and not np.isfinite(loss):
            loss = None
        return loss, losses
    compute(initial(order))  # JIT warmup, excluded from timing
    start = time.perf_counter()
    compute(initial(order))
    trial_time = time.perf_counter() - start
    print(f'Q{order}: full sequence + loss {trial_time:.6f} s', flush=True)
    def objective(trial):
        p = suggest(trial, order)
        start = time.perf_counter()
        loss, losses = compute(p)
        trial.set_user_attr('compute_seconds', time.perf_counter() - start)
        trial.set_user_attr('abnormal', loss is None)
        if split is not None:
            trial.set_user_attr('dataset_mse', losses)
        return 1e12 if loss is None else loss
    # WAITING enqueued trials are part of the requested cumulative target.
    finished = sum(t.state.is_finished() for t in study.trials)
    start = time.perf_counter()
    study.optimize(objective, n_trials=max(0, trials - finished), n_jobs=1)
    elapsed = time.perf_counter() - start
    timing_path = folder / 'timing.json'
    old = json.loads(timing_path.read_text()) if timing_path.exists() else {}
    write_json(timing_path, dict(full_sequence_loss_seconds=trial_time,
        optimization_seconds=old.get('optimization_seconds', 0.) + elapsed))
    fields = ['number', 'state', 'loss', 'compute_seconds', 'abnormal'] + list(specs(order))
    mse_fields = [f'mse_{k}' for k in train_data] if split is not None else []
    fields += mse_fields
    with (folder / 'trials.csv').open('w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for t in study.trials:
            writer.writerow(dict(number=t.number, state=t.state.name, loss=t.value,
                compute_seconds=t.user_attrs.get('compute_seconds'),
                abnormal=t.user_attrs.get('abnormal'), **t.params,
                **{f'mse_{k}': t.user_attrs.get('dataset_mse', {}).get(k) for k in train_data
                   if split is not None}))
    good = [t for t in study.trials if t.state == optuna.trial.TrialState.COMPLETE
            and not t.user_attrs.get('abnormal', False)]
    if not good:
        raise RuntimeError('No finite completed trials')
    best = min(good, key=lambda t: t.value)
    p = dict(best.params, ts=best.params['tc'] + best.params['delta_ts'])
    extra = (dict(split=split, dataset_fingerprints=cfg['dataset_fingerprints'],
                  aggregation=cfg['aggregation'], dataset_mse=best.user_attrs['dataset_mse'],
                  warm_start=cfg['warm_start']) if split is not None else {})
    write_json(folder / 'best_params.json', dict(
        **{k: cfg[k] for k in ('schema_version', 'dataset_id', 'model_version', 'q_order',
                               'dt_s', 'fs_motor_hz', 'target_key', 'optimizer', 'seed')},
        n_trials= sum(t.state.is_finished() for t in study.trials),
        best_trial_number=best.number, best_loss=best.value, parameters=p,
        parameter_units={**{k: v[4] for k, v in specs(order).items()}, 'ts': 'Nm'},
        parameter_bounds={k: v[:2] for k, v in specs(order).items()}, **extra))
    if split is not None:
        from .evaluate import evaluate_split
        return evaluate_split(split, datasets, order, smoke)
    from .evaluate import evaluate
    return evaluate(d, dataset_id, order, smoke)

def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--order', choices=['1', '2', 'both'], default='both')
    p.add_argument('--dataset-id', default=DEFAULT_ID)
    p.add_argument('--smoke', action='store_true')
    return p

def main():
    p = parser()
    p.add_argument('--trials', type=int, default=None)
    p.add_argument('--split', help='Split JSON stem in dataset/splits')
    args = p.parse_args()
    if args.trials is None:
        args.trials = 10000 if args.split else 1000
    if args.trials < (3 if args.split else 2):
        p.error('--trials must cover all initial candidates (3 for split, 2 for single dataset)')
    if args.split:
        if args.dataset_id != DEFAULT_ID:
            p.error('--dataset-id cannot be combined with --split')
        split, datasets = load_split(args.split)
        d = datasets[split['train'][0]]
        result_id = args.split
    else:
        split, datasets = None, None
        d = load(args.dataset_id)
        result_id = args.dataset_id
    orders = [1, 2] if args.order == 'both' else [int(args.order)]
    for order in orders:
        run(d, result_id, order, args.trials, args.smoke, split, datasets)
    if len(orders) == 2:
        from .evaluate import comparison
        comparison(result_id, args.smoke)

if __name__ == '__main__':
    main()
