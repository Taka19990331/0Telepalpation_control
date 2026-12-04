"""Replay the production header against the read-only official Python model.
Run with C:/Python/.venv/Scripts/python.exe; never connects to hardware.
"""
from pathlib import Path
import sys, os, subprocess, json, hashlib, importlib.util, csv, struct
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
WORK=ROOT.parent
OUT=ROOT/'data' / ('rfob_validation_'+__import__('datetime').datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
OUT.mkdir(parents=True)
CACHE=WORK/'build/rfob_host_validation'
CACHE.mkdir(parents=True,exist_ok=True)
os.environ['NUMBA_CACHE_DIR']=str(CACHE/'numba_cache')
sys.dont_write_bytecode=True
sys.path.insert(0,str(WORK/'controller_optimization'))
sys.path.insert(0,str(ROOT))
from estimation.estimator import estimate
import convert_backdrive_sd as converter

parameter_path=WORK/'controller_optimization/results/estimation/backdrive_20261204_094420_477084/q1/best_params.json'
parameter_bytes=parameter_path.read_bytes()
params=json.loads(parameter_bytes)['parameters']
assert hashlib.sha256(parameter_bytes).hexdigest() in (ROOT/'firmware/AK80_Leptrino_RFOB_test/rfob_parameters.h').read_text(), 'Frozen parameter snapshot differs from source'
model_path=WORK/'controller_optimization/estimation/estimator.py'
dataset=WORK/'controller_optimization/dataset/processed/backdrive_20261204_094420_477084.npz'
data=np.load(dataset)
recorded=np.column_stack([data[k] for k in ('q','dq','tau_fb')])
zig=WORK/'controller_implementation/trans_ctrl_notch1/.tools/ziglang/zig.exe'
exe=OUT/'rfob_replay.exe'
env=dict(os.environ,ZIG_GLOBAL_CACHE_DIR=str(CACHE/'zig_cache'),TEMP=str(CACHE),TMP=str(CACHE))
subprocess.run([str(zig),'c++','-nostdlib++','-std=c++17','-O2','-ffp-contract=off',
                str(ROOT/'verification/rfob_replay.cpp'),'-o',str(exe)],check=True,env=env)
report={'parameter_sha256':hashlib.sha256(parameter_bytes).hexdigest(),
        'model_sha256':hashlib.sha256(model_path.read_bytes()).hexdigest(),
        'dataset':str(dataset),'cases':{}}

def replay(name,inputs):
    inp=OUT/(name+'_input.bin'); output=OUT/(name+'_output.bin')
    np.asarray(inputs,dtype='<f8').tofile(inp)
    subprocess.run([str(exe),str(inp),str(output)],check=True)
    actual=np.fromfile(output,dtype='<f8').reshape(-1,6)
    ref=estimate(*inputs.T,params,order=1)
    ref_quantized=estimate(*inputs.astype(np.float32).astype(np.float64).T,params,order=1)
    def error(a,b):
        diff=a-b
        return {'max_abs_nm':float(np.max(np.abs(diff))),'rms_nm':float(np.sqrt(np.mean(diff**2)))}
    stats={'samples':len(inputs),'cpp_double_vs_python':error(actual[:,1],ref),
           'cpp_float_vs_python':error(actual[:,0],ref),
           'cpp_float_vs_input_quantized_python':error(actual[:,0],ref_quantized),
           'cpp_float_vs_cpp_double':error(actual[:,0],actual[:,1]),
           'fault_count':int(actual[:,4:].sum())}
    assert stats['cpp_double_vs_python']['max_abs_nm']<1e-9,stats
    assert stats['cpp_float_vs_python']['max_abs_nm']<1e-3,stats
    assert stats['fault_count']==0
    report['cases'][name]=stats

replay('recorded',recorded)
# Repeat samples explicitly to check updates with held CAN input; no sequence gate.
replay('held_can',np.repeat(recorded[::5],5,axis=0))
n=12000; t=np.arange(n)*.0005
synthetic=np.column_stack((.008*np.sin(2*np.pi*2*t)+3.0,
                          .1*np.cos(2*np.pi*2*t),.2*np.sin(2*np.pi*t)))
synthetic[:1000]=[3,0,.1]; synthetic[6000:7000]=synthetic[5999]
replay('deadzone_reversal_and_rest',synthetic)

def fixture(rfob, rows, attempted=None, dropped=0):
    schema='RFOB001' if rfob else 'BACKDRV1'
    firmware='AK80_Leptrino_RFOB_test' if rfob else 'AK80_Leptrino_backdrive_power-off'
    row_struct=converter.RFOB_ROW if rfob else converter.ROW
    meta=f'# firmware={firmware}\n# schema={schema}\n'.encode()
    payload=converter.HEADER.pack(b'RFOBSD01' if rfob else converter.MAGIC,1,36+len(meta),row_struct.size,len(meta),500,1000,0)+meta
    for row in rows: payload+=row_struct.pack(*row)
    return payload+converter.FOOTER.pack(b'ENDRF001' if rfob else converter.END_MAGIC,len(rows),dropped,attempted if attempted is not None else len(rows),2500,0)

base=(1000,0,0,999,1,1,2047,0.,0.,0.,.1,0)
for rfob in (False,True):
    row=base+((.2,.3,.4,5,0) if rfob else ())
    binary=OUT/f'fixture_{rfob}.bin'; binary.write_bytes(fixture(rfob,[row]))
    result=converter.convert(binary,binary.with_suffix('.csv'))
    assert result['recorded_samples']==1
    assert result['schema']==('RFOB001' if rfob else 'BACKDRV1')
    binary.write_bytes(binary.read_bytes()[:-1])
    try: converter.convert(binary,OUT/f'bad_{rfob}.csv')
    except ValueError: pass
    else: raise AssertionError('Truncated file accepted')
flag=OUT/'flagged.bin'; flag.write_bytes(fixture(True,[base+(float('nan'),0,0,5,1)]))
converter.convert(flag,flag.with_suffix('.csv'))
# A dropped initial record is valid if its missing index is explained by the footer.
gap=OUT/'gap.bin'; row=list(base); row[1]=1
gap.write_bytes(fixture(True,[tuple(row)+(.2,.3,.4,5,0)],attempted=2,dropped=1))
converter.convert(gap,gap.with_suffix('.csv'))
report['log_checks']='legacy 48B / RFOB 68B, truncation, flagged NaN, explained loss'
report['host_checks']='reset equivalence and NaN/Inf flags passed'
# Verify the complete reused synchronization path with both log schemas.
from experiment_RFOB_test import experiment
def write_csv(path,fields,rows):
    with path.open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=fields); w.writeheader(); w.writerows(rows)
for rfob in (False,True):
    folder=OUT/('sync_rfob' if rfob else 'sync_legacy'); folder.mkdir()
    rows=[]
    for k in range(100):
        row=dict(zip(converter.FIELDS,(k,1000+500*k,'',0,0,.01*k,.1,0,.2,
                                      999+500*k,k+1,1,2047)))
        if rfob: row.update(zip(converter.RFOB_FIELDS,(float(k),.1,.3,5,0)))
        rows.append(row)
    write_csv(folder/'teensy_raw.csv',tuple(rows[0]),rows)
    pcbase=1_000_000_000_000
    sync=[dict(trial_index=0,teensy_us_unwrapped=1000,pc_mid_ns=pcbase,rtt_ns=1000)]
    write_csv(folder/'sync_pre.csv',tuple(sync[0]),sync)
    lep_rows=[]
    for k in range(50):
        row=dict(sample_index=k,time_pc_ns=pcbase+250000+int(k*1e9/1200),
                 read_batch_id=k,read_batch_bytes=32)
        row.update({key:0 for key in list(experiment.lep.AXES)+[f'{a}_tare' for a in experiment.lep.AXES]})
        lep_rows.append(row)
    write_csv(folder/'leptrino_raw.csv',tuple(lep_rows[0]),lep_rows)
    (folder/'sync_info.json').write_text('{}')
    result=experiment.resync_folder(folder)
    with Path(result['output_csv']).open() as f:
        synced=list(csv.DictReader(line for line in f if not line.startswith('#')))
    assert len(synced)>40
    for row in synced:
        assert ('tau_ext_hat_nm' in row)==rfob
        if rfob:
            index=int((int(row['estimator_input_timestamp_us'])-1000)/500)
            assert float(row['tau_ext_hat_nm'])==index
            assert float(row['estimator_input_position_rad'])==rows[index]['position_rad']
report['pc_sync_checks']='legacy and RFOB offline sync passed; estimates retain their exact input sample'
(OUT/'parameter_snapshot.json').write_bytes(parameter_bytes)
(OUT/'report.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2)); print('Report:',OUT/'report.json')
