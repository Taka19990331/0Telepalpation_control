"""Freeze a Q1 parameter JSON as a C++ header; source JSON is read only."""
from pathlib import Path
import argparse, hashlib, json, math
import numpy as np

def generate(source, output):
    if Path(source).resolve()==Path(output).resolve():
        raise ValueError('Output must differ from the read-only source JSON')
    raw=Path(source).read_bytes(); doc=json.loads(raw); p=dict(doc['parameters'])
    p['ts']=p['tc']+p['delta_ts'] # Official Python ignores any redundant ts field
    if doc['q_order']!=1 or doc['dt_s']!=.0005:
        raise ValueError('Only Q1 at dt=0.0005 s is supported')
    if not all(math.isfinite(v) for v in p.values()):
        raise ValueError('Nonfinite parameter')
    if min(p[k] for k in ('J','tc','vs','sigma0','f_q','f_mix','f_v'))<=0:
        raise ValueError('Invalid positive parameter')
    digest=hashlib.sha256(raw).hexdigest()
    coeff=dict(dt=.0005,g=2*math.pi*p['f_q'],
               rho=math.exp(-2*math.pi*p['f_mix']*.0005),
               k_mix=-math.expm1(-2*math.pi*p['f_mix']*.0005),
               k_v=-math.expm1(-2*math.pi*p['f_v']*.0005),
               alpha=-math.expm1(-2*math.pi*p['f_q']*.0005))
    metadata={'estimator':doc['model_version'],'q_order':1,'n_trials':doc['n_trials'],
              'parameter_dataset':doc['dataset_id'],'best_trial':doc['best_trial_number'],
              'parameter_sha256':digest}
    text='#pragma once\n// Generated frozen parameter snapshot; do not read live training results.\n'
    text+='// Source SHA256: '+digest+'\n#define RFOB_PARAMETER_METADATA \\\n'
    text+=' \\\n'.join('  '+json.dumps(f'# {k}={v}\n') for k,v in metadata.items())+'\n'
    text+='template<class T> struct RFOBParameterValues {\n'
    text+=''.join(f'  static constexpr T {k}=T({v:.17g});\n' for k,v in {**p,**coeff}.items())
    text+='};\n\ntemplate<class T> struct RFOBParameters : RFOBParameterValues<T> {};\n'
    text+='// float32 coefficient evaluation, precomputed outside the periodic ISR.\n'
    text+='template<> struct RFOBParameters<float> : RFOBParameterValues<float> {\n'
    f=np.float32; dt=f(.0005); g=f(f(2)*f(np.pi)*f(p['f_q']))
    mix=f(-f(2)*f(np.pi)*f(p['f_mix'])*dt)
    vel=f(-f(2)*f(np.pi)*f(p['f_v'])*dt)
    values=dict(g=g,alpha=-np.expm1(f(-g*dt)),rho=np.exp(mix),
                k_mix=-np.expm1(mix),k_v=-np.expm1(vel))
    text+=''.join(f'  static constexpr float {k}={float(v):.17g}f;\n' for k,v in values.items())
    text+='};\n'
    Path(output).write_text(text,encoding='utf-8')

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path); parser.add_argument('-o','--output',type=Path,required=True)
    args=parser.parse_args(); generate(args.source,args.output)
