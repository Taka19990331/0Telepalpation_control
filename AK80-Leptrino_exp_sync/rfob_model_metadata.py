"""Optional model identity from the current run's SD metadata, never inferred."""
import re
import warnings
from pathlib import Path

KEYS = ('control_firmware_id', 'control_implementation_id', 'estimator_implementation_id', 'firmware_variant', 'model_id', 'estimator', 'q_order',
        'parameter_dataset', 'n_trials', 'best_trial', 'parameter_sha256',
        'implementation_id', 'q_cutoff_hz', 'q_cutoff_unit', 'q_angular_cutoff',
        'dt_s', 'inertia_kg_m2', 'positive_tc', 'positive_ts', 'positive_vs', 'positive_b',
        'negative_tc', 'negative_ts', 'negative_vs', 'negative_b', 'velocity_filter',
        'deadband', 'initialization', 'discretization', 'torque_bias_nm', 'torque_sign',
        'numeric_precision')
INTEGER_KEYS = {'q_order', 'n_trials', 'best_trial'}


def read_model(folder):
    """Return additive sync_info fields. Identity errors must not lose raw data."""
    model = {'source': 'teensy_sd_metadata'}
    messages = []
    try:
        entries = {}
        for line in (Path(folder)/'teensy_raw_metadata.txt').read_text(encoding='utf-8').splitlines():
            if not line.startswith('#') or '=' not in line:
                continue
            key, value = line[1:].strip().split('=', 1)
            key, value = key.strip(), value.strip()
            if key in entries:
                raise ValueError(f'duplicate metadata key: {key}')
            entries[key] = value
        if (entries.get('firmware'), entries.get('schema')) not in (('AK80_Leptrino_RFOB_test','RFOB001'), ('AK80_Leptrino_RFOB_control_v2','RFOB002')):
            raise ValueError('metadata is not a supported RFOB SD log')
        if entries.get('schema') == 'RFOB002':
            from rfob_control_identity import FIRMWARE_ID, CONTROL_IMPLEMENTATION_ID, ESTIMATOR_IDENTITIES, MODEL_IDENTITIES
            expected = {'control_firmware_id': FIRMWARE_ID, 'control_implementation_id': CONTROL_IMPLEMENTATION_ID}
            identifier = entries.get('model_id')
            if identifier in ESTIMATOR_IDENTITIES:
                expected.update(implementation_id=ESTIMATOR_IDENTITIES[identifier],
                                estimator_implementation_id=ESTIMATOR_IDENTITIES[identifier],
                                parameter_sha256=next(digest for mid,digest in MODEL_IDENTITIES.values() if mid==identifier))
            # Historical logs may omit these fields; a supplied wrong identity is still invalid.
            for key, value in expected.items():
                if key in entries and entries[key] != value:
                    raise ValueError('unexpected model/control identity: '+key)
        if entries.get('estimator_implementation_id') and entries.get('implementation_id') and entries['estimator_implementation_id'] != entries['implementation_id']:
            raise ValueError('estimator implementation identities disagree')
        for key in (*KEYS, *(key for key in entries if key.startswith('coefficient_'))):
            if key not in entries:
                continue
            value = entries[key]
            if not value:
                messages.append(f'Empty model metadata: {key}')
                continue
            if key in INTEGER_KEYS:
                try:
                    number = int(value)
                    if number < 0:
                        raise ValueError('negative value')
                    model[key] = number
                except ValueError:
                    messages.append(f'Invalid integer model metadata: {key}')
            else:
                model[key] = value
        if not model.get('firmware_variant') or not model.get('model_id'):
            messages.append('Model identity unavailable: firmware_variant/model_id not provided; using legacy CSV naming.')
    except (OSError, UnicodeError, ValueError) as exc:
        messages.append(f'Model identity unavailable: {exc}; using legacy CSV naming.')
    result = {'rfob_model': model}
    if messages:
        result['rfob_model_warnings'] = messages
        warnings.warn('; '.join(messages), RuntimeWarning, stacklevel=2)
    return result


def csv_prefix(model, fallback):
    variant, identifier = model.get('control_firmware_id') or model.get('firmware_variant'), model.get('model_id')
    if not variant or not identifier:
        return fallback
    def safe(value):
        return re.sub(r'[^A-Za-z0-9_-]+', '_', value).strip('_-')[:100]
    a, b = safe(variant), safe(identifier)
    if not a or not b:
        return fallback
    # Remove only an exact overlap of underscore-separated tokens. Thus
    # "..._v2" + "v2_Q2" becomes "..._v2_Q2", without model-specific rules.
    left, right = a.split('_'), b.split('_')
    overlap = 0
    for count in range(1, min(len(left), len(right))+1):
        if left[-count:] == right[:count]:
            overlap = count
    return '_'.join(left + right[overlap:])
