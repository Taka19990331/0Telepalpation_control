"""Freeze the verified train_v2 Q2 snapshot, with scipy ZOH coefficients."""
from pathlib import Path
import argparse
import hashlib
import json
import math
import numpy as np
from scipy.signal import cont2discrete

EXPECTED_SHA256 = '9700a1e46f4f42197f04cf513ebe4f2690320ae7a785220573ebbc4039458323'


def render(source, firmware_dir):
    raw = Path(source).read_bytes()
    digest = hashlib.sha256(raw).hexdigest()
    if digest != EXPECTED_SHA256:
        raise ValueError('Unexpected optimized parameter snapshot')
    doc = json.loads(raw)
    if (doc['dataset_id'], doc['q_order'], doc['n_trials'], doc['best_trial_number'], doc['dt_s']) != ('train_v2', 2, 10000, 8356, .0005):
        raise ValueError('Unexpected parameter provenance')
    p = dict(doc['parameters'])
    if not all(math.isfinite(v) for v in p.values()):
        raise ValueError('Nonfinite parameter')
    p['ts'] = p['tc'] + p['delta_ts']
    dt = doc['dt_s']; g = 2 * math.pi * p['f_q']
    A = np.array([[-2*p['zeta']*g, g], [-g, 0.]])
    B = np.array([[p['J']*g*g, 0.], [0., g]])
    ad, bd, _, _, _ = cont2discrete((A, B, np.array([[1., 0.]]), np.zeros((1, 2))), dt, method='zoh')
    coeff = dict(dt=dt, g=g, rho=math.exp(-2*math.pi*p['f_mix']*dt),
                 k_mix=-math.expm1(-2*math.pi*p['f_mix']*dt),
                 k_v=-math.expm1(-2*math.pi*p['f_v']*dt))
    coeff.update({f'{name}{i}{j}': float(m[i, j]) for name, m in [('a', ad), ('b', bd)] for i in range(2) for j in range(2)})
    # Source identity, not a claim to hash the compiled binary. Includes all
    # local implementation files, exact JSON bytes and this generator.
    sha = hashlib.sha256()
    for name in ['AK80_Leptrino_RFOB_test_v2.ino', 'lugre_rfob.h', 'rfob_sd_logger.h']:
        sha.update(name.encode()); sha.update((Path(firmware_dir)/name).read_bytes())
    sha.update(raw); sha.update(Path(__file__).read_bytes())
    metadata = dict(firmware_variant='AK80_Leptrino_RFOB_test_v2', model_id='v2_Q2',
                    estimator=doc['model_version'], q_order=2, parameter_dataset=doc['dataset_id'],
                    n_trials=doc['n_trials'], best_trial=doc['best_trial_number'], parameter_sha256=digest,
                    implementation_id='sha256:' + sha.hexdigest(),
                    numeric_precision='mixed_float32_float64')
    text = '#pragma once\n// Frozen JSON + scipy ZOH coefficients. ISR performs no discretization.\n'
    text += '// implementation_id covers local sources, JSON and generator; not the compiled binary.\n'
    text += '#define RFOB_PARAMETER_METADATA ' + '\\\n'
    text += (' ' + '\\\n').join('  '+json.dumps(f'# {k}={v}\n') for k, v in metadata.items()) + '\n'
    text += 'template<class T> struct RFOBParameterValues {\n'
    text += ''.join(f'  static constexpr T {k}=T({v:.17g});\n' for k, v in {**p, **coeff}.items())
    text += '};\n'
    # float uses the same exact-ZOH snapshot rounded once to float32.
    text += 'template<class T> struct RFOBParameters : RFOBParameterValues<T> {};\n'
    return text, metadata, ad, bd


def generate(source, output):
    output = Path(output)
    if Path(source).resolve() == output.resolve():
        raise ValueError('Output must differ from source')
    text, _, _, _ = render(source, output.parent)
    output.write_text(text, encoding='utf-8', newline='\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('-o', '--output', type=Path, required=True)
    args = parser.parse_args()
    generate(args.source, args.output)
