"""Validate untouched multirate inputs and precompute evaluation interpolation."""
import hashlib
import json
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_ID = 'backdrive_20261204_094420_477084'
DT = .0005
KEYS = ('t_motor', 'q', 'dq', 'tau_cmd', 'tau_fb', 't_lep', 'tau_true', 'tau_true_filt')

def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda: f.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()

def load(dataset_id=DEFAULT_ID):
    if Path(dataset_id).name != dataset_id:
        raise ValueError('dataset_id must be a filename stem')
    path = ROOT / 'dataset' / 'processed' / (dataset_id + '.npz')
    meta = path.with_name(dataset_id + '_metadata.json')
    with np.load(path, allow_pickle=False) as source:
        if set(source.files) != set(KEYS):
            raise ValueError('NPZ must contain exactly the eight specified keys')
        d = {k: np.ascontiguousarray(source[k], dtype=np.float64) for k in KEYS}
    for k, a in d.items():
        if a.ndim != 1 or len(a) < 2 or not np.isfinite(a).all():
            raise ValueError(f'Invalid vector: {k}')
        time = d['t_motor'] if k in KEYS[:5] else d['t_lep']
        if len(a) != len(time):
            raise ValueError(f'Length mismatch: {k}')
    for key in ('t_motor', 't_lep'):
        if not np.all(np.diff(d[key]) > 0):
            raise ValueError(f'Nonmonotonic time: {key}')
    if not np.allclose(np.diff(d['t_motor']), DT, rtol=1e-5, atol=1e-9):
        raise ValueError('Motor period is not 0.0005 s; no resampling allowed')
    tm, tl = d['t_motor'], d['t_lep']
    if tl[0] < tm[0] or tl[-1] > tm[-1]:
        raise ValueError('Leptrino times outside interpolation range')
    i = np.clip(np.searchsorted(tm, tl, side='right') - 1, 0, len(tm) - 2)
    d['interp_index'] = i
    d['interp_weight'] = (tl - tm[i]) / (tm[i + 1] - tm[i])
    d['metadata'] = json.loads(meta.read_text(encoding='utf-8-sig'))
    d['fingerprint'] = {'npz_sha256': digest(path), 'metadata_sha256': digest(meta)}
    return d

def at_lep(d, y):
    if y.shape != d['t_motor'].shape:
        raise ValueError('Prediction length mismatch')
    i, w = d['interp_index'], d['interp_weight']
    return y[i] * (1. - w) + y[i + 1] * w

def output_dir(dataset_id, order, smoke=False):
    base = ROOT / 'results' / ('estimation_smoke' if smoke else 'estimation') / dataset_id
    return base / f'q{order}'

def load_split(split_id):
    """Load disjoint experiment lists, preserving each complete native sequence."""
    if not split_id or Path(split_id).name != split_id:
        raise ValueError('split_id must be a filename stem')
    path = ROOT / 'dataset' / 'splits' / (split_id + '.json')
    split = json.loads(path.read_text(encoding='utf-8-sig'))
    if split.get('split_id') != split_id or split.get('aggregation') != 'equal_dataset_weight':
        raise ValueError('Invalid split identity or aggregation')
    ids = []
    for role in ('train', 'validation', 'test'):
        group = split.get(role)
        if not isinstance(group, list) or any(not isinstance(s, str) for s in group):
            raise ValueError(f'Invalid split group: {role}')
        ids.extend(group)
    if not split['train'] or len(ids) != len(set(ids)) or split_id in ids:
        raise ValueError('Split must have training data and disjoint unique dataset IDs')
    datasets = {dataset_id: load(dataset_id) for dataset_id in ids}
    for dataset_id, data in datasets.items():
        lep = data['metadata']['leptrino']
        if (lep.get('external_torque_sign') != -1 or lep.get('inertia_correction_sign') != 1
                or lep.get('tau_true_formula') != '-(Mz_Nm_tare + J * offline_acceleration_at_lep)'):
            raise ValueError(f'Incompatible teacher convention: {dataset_id}')
    return split, datasets
