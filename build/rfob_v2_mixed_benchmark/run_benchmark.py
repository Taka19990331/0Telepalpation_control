from pathlib import Path
import subprocess,os,json,statistics
b=Path(__file__).resolve().parent
work=b.parents[1]
zig=work/'controller_implementation/trans_ctrl_notch1/.tools/ziglang/zig.exe'
env=dict(os.environ,ZIG_GLOBAL_CACHE_DIR=str(b/'zig_cache'),TEMP=str(b),TMP=str(b))
for name in ['baseline','mixed']:
 subprocess.run([str(zig),'c++','-nostdlib++','-std=c++17','-O2','-ffp-contract=off',str(b/(name+'.cpp')),'-o',str(b/(name+'.exe'))],check=True,env=env)
results={n:[] for n in ['baseline','mixed']}
for k in range(7):
 for name in (['baseline','mixed'] if k%2==0 else ['mixed','baseline']):
  results[name].append(json.loads(subprocess.check_output([str(b/(name+'.exe'))],text=True)))
summary={'scope':'Windows host only; excludes CAN/SD/ISR; not Teensy execution time','trials':results}
for name,rows in results.items():
 summary[name]={'object_bytes':rows[0]['object_bytes'],'median_seconds':statistics.median(x['seconds'] for x in rows),'samples_per_trial':rows[0]['samples']}
summary['mixed_to_baseline_ratio']=summary['mixed']['median_seconds']/summary['baseline']['median_seconds']
(b/'report.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
