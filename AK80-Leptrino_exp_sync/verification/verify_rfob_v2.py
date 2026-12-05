"""Host-only Q2 replay, source preservation and metadata integration checks.

Run with C:/Python/.venv/Scripts/python.exe. Never opens a serial port.
"""
from pathlib import Path
import csv
import hashlib
import inspect
import json
import os
import re
import subprocess
import sys
import warnings
from datetime import datetime
from unittest.mock import patch
import numpy as np

sys.dont_write_bytecode = True
ROOT = Path(__file__).resolve().parents[1]
WORK = ROOT.parent
OUT = WORK/'build/rfob_v2_validation'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
OUT.mkdir(parents=True, exist_ok=True)
os.environ['NUMBA_CACHE_DIR'] = str(OUT/'numba_cache')
sys.path[:0] = [str(WORK/'controller_optimization'), str(ROOT)]
from estimation import estimator as official
from generate_rfob_parameters_v2 import render, EXPECTED_SHA256
import convert_backdrive_sd as converter
import rfob_model_metadata as identity
from experiment_RFOB_test import experiment

report = {'cases': {}, 'checks': {}}
source = WORK/'controller_optimization/results/estimation/train_v2/q2/best_params.json'
doc = json.loads(source.read_bytes()); params = doc['parameters']
firmware = ROOT/'firmware/AK80_Leptrino_RFOB_test_v2'
generated, meta, ad, bd = render(source, firmware)
assert (firmware/'rfob_parameters.h').read_text() == generated
assert hashlib.sha256(source.read_bytes()).hexdigest() == EXPECTED_SHA256
aa, bb, direct, g = official.q_matrices(params['J'], params['f_q'], params['zeta'], 2)
np.testing.assert_array_equal(ad, aa); np.testing.assert_array_equal(bd, bb)
assert direct == 0 and max(abs(np.linalg.eigvals(ad))) < 1
report['parameter_sha256'] = EXPECTED_SHA256
report['coefficients'] = {'Ad': ad.tolist(), 'Bd': bd.tolist(), 'spectral_radius': float(max(abs(np.linalg.eigvals(ad))))}

# Instrument an in-memory copy of the unchanged official kernel to expose its
# existing v/friction temporaries. No reference source file is modified.
kernel_source = inspect.getsource(official.estimate_kernel.py_func)
kernel_source = kernel_source.replace('@njit(cache=True)', '@njit(cache=False)')
kernel_source = kernel_source.replace('out = np.empty(n, dtype=np.float64)',
    'out = np.empty(n, dtype=np.float64)\n    velocities = np.empty(n)\n    frictions = np.empty(n)')
kernel_source = kernel_source.replace('        # 7. RFOB torque input',
    '        velocities[k] = v\n        frictions[k] = friction\n\n        # 7. RFOB torque input')
kernel_source = kernel_source.replace('    return out', '    return out, velocities, frictions')
namespace = dict(official.__dict__)
exec(compile(kernel_source, '<official-q2-trace>', 'exec'), namespace)
trace_kernel = namespace['estimate_kernel']


def reference(inputs):
    p = params
    result = trace_kernel(*[np.ascontiguousarray(a) for a in inputs.T], .0005,
        p['J'], p['tc'], p['tc']+p['delta_ts'], p['vs'], p['sigma0'], p['sigma1'], p['sigma2'],
        p['delta_q'], p['delta_v'], p['delta_vhat'], p['delta_tau'], p['f_mix'], p['w0'], p['f_v'],
        p['zeta'], 2, aa, bb, direct, g)
    np.testing.assert_array_equal(result[0], official.estimate(*inputs.T, params, order=2))
    return result


zig = WORK/'controller_implementation/trans_ctrl_notch1/.tools/ziglang/zig.exe'
exe = OUT/'rfob_replay_v2.exe'
env = dict(os.environ, ZIG_GLOBAL_CACHE_DIR=str(OUT/'zig_cache'), TEMP=str(OUT), TMP=str(OUT))
subprocess.run([str(zig), 'c++', '-nostdlib++', '-std=c++17', '-O2', '-ffp-contract=off',
                str(ROOT/'verification/rfob_replay_v2.cpp'), '-o', str(exe)], check=True, env=env)
# Compile the exact preserved pre-Mixed-Precision float implementation.
baseline = WORK/'build/rfob_v2_mixed_before/firmware/AK80_Leptrino_RFOB_test_v2'
baseline_cpp = (ROOT/'verification/rfob_replay_v2.cpp').read_text().replace(
    '#include "../firmware/AK80_Leptrino_RFOB_test_v2/lugre_rfob.h"',
    '#include "'+(baseline/'lugre_rfob.h').as_posix()+'"')
(OUT/'baseline_replay.cpp').write_text(baseline_cpp)
baseline_exe = OUT/'baseline_replay.exe'
subprocess.run([str(zig), 'c++', '-nostdlib++', '-std=c++17', '-O2', '-ffp-contract=off',
                str(OUT/'baseline_replay.cpp'), '-o', str(baseline_exe)], check=True, env=env)
assert (baseline/'rfob_parameters.h').read_text().split('template<class T>', 1)[1] == generated.split('template<class T>', 1)[1]
report['implementation_id'] = meta['implementation_id']
report['numeric_precision'] = meta['numeric_precision']
failures = []


def error(a, b):
    difference = a-b
    return {'max_abs': float(np.max(np.abs(difference))), 'rmse': float(np.sqrt(np.mean(difference**2))), 'mae': float(np.mean(np.abs(difference)))}


def replay(name, inputs):
    inp, out = OUT/(name+'_input.bin'), OUT/(name+'_output.bin')
    np.asarray(inputs, dtype='<f8').tofile(inp)
    subprocess.run([str(exe), str(inp), str(out)], check=True)
    actual = np.fromfile(out, dtype='<f8').reshape(-1, 8)
    baseline_out = OUT/(name+'_baseline_output.bin')
    subprocess.run([str(baseline_exe), str(inp), str(baseline_out)], check=True)
    old = np.fromfile(baseline_out, dtype='<f8').reshape(-1, 8)
    assert np.all(old[:, 6:] == 0)
    refs = reference(inputs)
    quantized = reference(inputs.astype(np.float32).astype(np.float64))
    stats = {'samples': len(inputs), 'fault_count': int(actual[:, 6:].sum())}
    for i, key in enumerate(['torque_nm', 'velocity_rad_s', 'friction_nm']):
        stats[key] = {'double_vs_python': error(actual[:, i*2+1], refs[i]),
                      'baseline_float_vs_python': error(old[:, i*2], refs[i]),
                      'mixed_vs_python': error(actual[:, i*2], refs[i]),
                      'mixed_vs_quantized_input_python': error(actual[:, i*2], quantized[i]),
                      'baseline_float_vs_quantized_input_python': error(old[:, i*2], quantized[i]),
                      'input_quantization_only': error(quantized[i], refs[i])}
    if stats['torque_nm']['double_vs_python']['max_abs'] >= 1e-9:
        failures.append(name+': double torque exceeds 1e-9 Nm')
    if stats['torque_nm']['mixed_vs_python']['max_abs'] >= 1e-3:
        failures.append(name+': mixed torque exceeds 1e-3 Nm')
    assert stats['fault_count'] == 0
    # First output must be the dead-zoned initial r, with no Q1 direct term.
    initial_r = refs[2][0]-inputs[0, 2]
    assert abs(actual[0, 1]-official.dz(initial_r, params['delta_tau'])) < 1e-12
    report['cases'][name] = stats
    print(name, json.dumps(stats), flush=True)


split = json.loads((WORK/'controller_optimization/dataset/splits/train_v2.json').read_text())
for role in ('train', 'validation'):
    for name in split[role]:
        with np.load(WORK/f'controller_optimization/dataset/processed/{name}.npz') as data:
            inputs = np.column_stack([data[k] for k in ('q', 'dq', 'tau_fb')])
        replay(name, inputs)
        if role == 'validation':
            replay('held_can', np.repeat(inputs[::5], 5, axis=0))
t = np.arange(12000)*.0005
synthetic = np.column_stack((3+.008*np.sin(2*np.pi*2*t), .1*np.cos(2*np.pi*2*t), .2*np.sin(2*np.pi*t)))
synthetic[:1000] = [3, 0, .1]; synthetic[6000:7000] = synthetic[5999]
replay('reversal_rest', synthetic)
replay('zero', np.zeros((2000, 3)))
replay('initial_nonzero', np.tile([3., .25, .1], (1000, 1)))
edge = np.tile([0., 0., 0.], (3000, 1))
for i, factor in enumerate([0., .999999, 1., 1.000001, -1., -1.000001]):
    edge[i*500:(i+1)*500, 0] = factor*params['delta_q']
    edge[i*500:(i+1)*500, 1] = factor*params['delta_v']
    edge[i*500:(i+1)*500, 2] = factor*params['delta_tau']
replay('deadzone_edges', edge)
report['checks']['host_states'] = 'initialization, float/double reset, rest, reversal, held input, deadzone edges, NaN/Inf passed'

# Reconstruct the exact RFOB snprintf template from the unchanged shared logger.
logger = (ROOT/'firmware/AK80_Leptrino_backdrive_power-off/backdrive_sd_logger.h').read_text()
template = logger.split('const int metadataBytes=snprintf(metadata,sizeof(metadata),', 1)[1].split('    FIRMWARE_ID,SCHEMA_ID', 1)[0]
template = re.sub(r'#else.*?#endif', '', template, flags=re.S).replace('#if RFOB_LOGGING', '')
before, after = template.split('RFOB_PARAMETER_METADATA')
strings = lambda s: ''.join(json.loads(m) for m in re.findall(r'"(?:[^"\\]|\\.)*"', s))
model_text = ''.join(f'# {k}={v}\n' for k, v in meta.items())
fmt = strings(before)+model_text+strings(after)
metadata_text = fmt.replace('%lu', '%d') % ('AK80_Leptrino_RFOB_test', 'RFOB001', 4294967295, 4294967295, 500, '80B', 2, 2)
assert len(metadata_text.encode())+1 <= 1024
report['checks']['metadata_bytes_with_nul'] = len(metadata_text.encode())+1


def write_csv(path, fields, rows):
    with path.open('w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=fields); w.writeheader(); w.writerows(rows)


def fixture(folder, rfob, text):
    folder.mkdir(exist_ok=True)
    raw_meta = text.encode()
    payload = converter.HEADER.pack(b'RFOBSD01' if rfob else converter.MAGIC, 1,
        36+len(raw_meta), 68 if rfob else 48, len(raw_meta), 500, 1000, 0)+raw_meta
    row_struct = converter.RFOB_ROW if rfob else converter.ROW
    for k in range(100):
        row = (1000+500*k, k, 0, 999+500*k, k+1, 1, 2047, .01*k, .1, 0., .2, 0)
        payload += row_struct.pack(*(row+((float(k), .1, .3, 5, 0) if rfob else ())))
    payload += converter.FOOTER.pack(b'ENDRF001' if rfob else converter.END_MAGIC, 100, 0, 100, 51000, 0)
    binary = folder/'teensy_raw.bin'; binary.write_bytes(payload)
    converter.convert(binary, folder/'teensy_raw.csv')
    # Existing Windows converter normalizes LF to CRLF; preserve its behavior.
    assert (folder/'teensy_raw_metadata.txt').read_text(encoding='utf-8') == text
    sync = [dict(trial_index=0, teensy_us_unwrapped=1000, pc_mid_ns=10**12, rtt_ns=1000)]
    write_csv(folder/'sync_pre.csv', tuple(sync[0]), sync)
    lep_rows = []
    for k in range(50):
        row = dict(sample_index=k, time_pc_ns=10**12+250000+int(k*1e9/1200), read_batch_id=k, read_batch_bytes=32)
        row.update({key: 0 for key in list(experiment.lep.AXES)+[f'{a}_tare' for a in experiment.lep.AXES]})
        lep_rows.append(row)
    write_csv(folder/'leptrino_raw.csv', tuple(lep_rows[0]), lep_rows)
    (folder/'sync_info.json').write_text('{"existing_item": 123}')


v1meta = '# firmware=AK80_Leptrino_RFOB_test\n# schema=RFOB001\n# estimator=legacy_reference\n# q_order=1\n# parameter_sha256=old_hash\n'
for case, rfob, text in [('v2', True, metadata_text), ('v1', True, v1meta),
                         ('legacy', False, '# firmware=AK80_Leptrino_backdrive_power-off\n# schema=BACKDRV1\n'),
                         ('malformed', True, v1meta+'# q_order=bad\n')]:
    folder = OUT/('sync_'+case)
    fixture(folder, rfob, text)
    if case == 'legacy':
        old_id = experiment.FIRMWARE_ID
        experiment.FIRMWARE_ID = 'AK80_Leptrino_backdrive_power-off'
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter('always')
        result = experiment.resync_folder(folder)
    saved = json.loads((folder/'sync_info.json').read_text())
    assert saved['existing_item'] == 123
    prefix = 'AK80_Leptrino_RFOB_test_v2_Q2' if case == 'v2' else experiment.FIRMWARE_ID
    assert Path(result['output_csv']).name.startswith(prefix+'_'+folder.name)
    if case == 'v2':
        assert saved['rfob_model']['model_id'] == 'v2_Q2'
        assert saved['rfob_model']['q_order'] == 2
    elif case == 'v1':
        assert 'model_id' not in saved['rfob_model'] and saved['rfob_model']['q_order'] == 1
        assert caught and saved['rfob_model_warnings']
    elif case == 'legacy':
        assert 'rfob_model' not in saved and not caught
    else:
        assert caught and 'model_id' not in saved['rfob_model']
    with Path(result['output_csv']).open() as f:
        rows = list(csv.DictReader(line for line in f if not line.startswith('#')))
    assert len(rows) > 40
    if rfob:
        for row in rows:
            k = (int(row['estimator_input_timestamp_us'])-1000)//500
            assert float(row['tau_ext_hat_nm']) == k
    with warnings.catch_warnings():
        warnings.simplefilter('ignore')
        again = experiment.resync_folder(folder)
        assert again['output_csv'] != result['output_csv'] and '_resync_' in again['output_csv']
        explicit = folder/'explicit.csv'
        assert experiment.resync_folder(folder, output_path=explicit)['output_csv'] == str(explicit)
    if case == 'legacy':
        experiment.FIRMWARE_ID = old_id

# Exercise the real download postprocessing and atomic sync_info persistence,
# mocking only serial/subprocess transport. The existing converter stays real.
folder = OUT/'download'; fixture(folder, True, metadata_text)
api = experiment.Experiment()
api.folder = folder; api.teensy_binary = folder/'downloaded.bin'; api.teensy_spool = folder/'downloaded.csv'
api.stop_result = {'sd_file': 'BACKDRV_000001.bin'}
transferred = folder/'AK80_Leptrino_RFOB_test_transfer.bin'
transferred.write_bytes((folder/'teensy_raw.bin').read_bytes())
line = f'DEVICE: LOG,1,FILE,AK80_Leptrino_RFOB_test,RFOB001,BACKDRV_000001.bin,{transferred.stat().st_size},12345678,0\n'
# Converter names metadata after the destination. Production uses teensy_raw.csv.
api.teensy_spool = folder/'teensy_raw.csv'
with patch.object(api, '_disconnect_teensy'), patch.object(api, 'connect'), patch.object(experiment.subprocess, 'run', return_value=subprocess.CompletedProcess([], 0, line, '')):
    api._download_teensy_sd_log()
assert json.loads((folder/'sync_info.json').read_text())['rfob_model']['model_id'] == 'v2_Q2'
report['checks']['integration'] = 'real converter, v2/v1/BACKDRV1/malformed metadata, JSON, naming, resync collision, explicit path, download postprocessing passed'

with warnings.catch_warnings(record=True) as caught:
    warnings.simplefilter('always')
    missing = identity.read_model(OUT/'absent')
assert caught and missing['rfob_model_warnings']
assert identity.csv_prefix({'firmware_variant': '../../a', 'model_id': 'b/c'}, 'fallback') == 'a_b_c'
assert identity.csv_prefix({'firmware_variant': 'firm_v4', 'model_id': 'v4_Q3'}, 'fallback') == 'firm_v4_Q3'

protected = json.loads((WORK/'build/rfob_v2_implementation_backup/protected_sha256.json').read_text())
for name, digest in protected.items():
    assert hashlib.sha256((WORK/name).read_bytes()).hexdigest() == digest, name
v1 = ROOT/'firmware/AK80_Leptrino_RFOB_test'
assert (v1/'AK80_Leptrino_RFOB_test.ino').read_bytes() == (firmware/'AK80_Leptrino_RFOB_test_v2.ino').read_bytes()
assert (v1/'rfob_sd_logger.h').read_bytes() == (firmware/'rfob_sd_logger.h').read_bytes()
report['checks']['protected_files'] = len(protected)
# Preserve all non-estimator production files, including the Python identity UI.
protected_mixed = json.loads((WORK/'build/rfob_v2_mixed_before/protected_sha256.json').read_text())
for name, digest in protected_mixed.items():
    assert hashlib.sha256((WORK/name).read_bytes()).hexdigest() == digest, name
report['checks']['mixed_protected_files'] = len(protected_mixed)
# Full precision report in machine-readable and spreadsheet-friendly forms.
with (OUT/'errors.csv').open('w', newline='') as f:
    writer = csv.writer(f)
    writer.writerow(['dataset', 'signal', 'comparison', 'max_abs', 'rmse', 'mae'])
    for name, stats in report['cases'].items():
        for signal in ['torque_nm', 'velocity_rad_s', 'friction_nm']:
            for comparison, values in stats[signal].items():
                writer.writerow([name, signal, comparison, values['max_abs'], values['rmse'], values['mae']])
report['threshold_failures'] = failures
(OUT/'report.json').write_text(json.dumps(report, indent=2))
print('Report:', OUT/'report.json', flush=True)
if failures:
    raise AssertionError('; '.join(failures))
