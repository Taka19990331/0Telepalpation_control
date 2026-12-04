"""First provisional bounds; never expand automatically."""
import numpy as np

# low, high, initial, scale, unit
SPECS = {
    'J': (.001, .05, .0116806, 'log', 'kg m^2'),
    'tc': (.02, 1.5, .30, 'log', 'Nm'),
    'delta_ts': (0., 1., .20, 'linear', 'Nm'),
    'vs': (.02, 3., .30, 'log', 'rad/s'),
    'sigma0': (5., 5000., 100., 'log', 'Nm/rad'),
    'sigma1': (0., 1., .01, 'linear', 'Nm s/rad'),
    'sigma2': (0., .1, .003, 'linear', 'Nm s/rad'),
    'delta_q': (0., .01, .0002, 'linear', 'rad'),
    'delta_v': (0., .3, .02, 'linear', 'rad/s'),
    'delta_vhat': (0., .3, .01, 'linear', 'rad/s'),
    'delta_tau': (0., .2, .01, 'linear', 'Nm'),
    'f_mix': (.5, 100., 10., 'log', 'Hz'),
    'w0': (0., 1., .5, 'linear', '1'),
    'f_v': (10., 500., 150., 'log', 'Hz'),
    'f_q': (15., 400., 100., 'log', 'Hz'),
    'zeta': (.5, 1.5, .707, 'linear', '1'),
}
MODEL_VERSION = 'lugre-rfob-reference-zoh-v1'

def specs(order):
    if order not in (1, 2):
        raise ValueError('Q order must be 1 or 2')
    return {k: v for k, v in SPECS.items() if order == 2 or k != 'zeta'}

def initial(order):
    return {k: v[2] for k, v in specs(order).items()}

def suggest(trial, order):
    return {k: trial.suggest_float(k, v[0], v[1], log=v[3] == 'log')
            for k, v in specs(order).items()}

def validate(p, order):
    for k in specs(order):
        if k not in p or not np.isfinite(p[k]):
            raise ValueError(f'Missing or nonfinite parameter: {k}')
    for k in ('J', 'tc', 'vs', 'sigma0', 'f_mix', 'f_v', 'f_q'):
        if p[k] <= 0:
            raise ValueError(f'{k} must be positive')
    for k in ('delta_ts', 'sigma1', 'sigma2', 'delta_q', 'delta_v', 'delta_vhat', 'delta_tau'):
        if p[k] < 0:
            raise ValueError(f'{k} must be nonnegative')
    if not 0 <= p['w0'] <= 1 or (order == 2 and p['zeta'] <= 0):
        raise ValueError('Invalid w0 or zeta')

def boundary_warnings(p, order):
    warnings = []
    for k, (lo, hi, _, scale, _) in specs(order).items():
        x = ((np.log(p[k]) - np.log(lo)) / np.log(hi / lo)
             if scale == 'log' else (p[k] - lo) / (hi - lo))
        if x <= .02 or x >= .98:
            warnings.append(f'{k}: within 2% of search boundary ({scale} scale)')
    return warnings
