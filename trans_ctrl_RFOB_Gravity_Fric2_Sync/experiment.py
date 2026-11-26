"""Teensy + Leptrino synchronized experiment controller (Python 3, Windows)."""
from __future__ import annotations
import argparse, bisect, csv, json, math, statistics, subprocess, sys, threading, time
from collections import deque
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
HERE = Path(__file__).resolve().parent
LEP_DIR = ROOT / 'Leptrino_logger'
sys.path.insert(0, str(LEP_DIR))
import leptrino_logger as lep

TEENSY_PORT = 'COM4'
LEPTRINO_PORT = 'COM10'
SYNC_TRIALS = 100
TEENSY_FS = 2000
LEPTRINO_FS = 1200
EXPERIMENT_SEQUENCE = [(1, 15.0), (2, 15.0), (3, 15.0)]
DATA_DIR = ROOT / 'data_sync'
WRAP = 1 << 32


def _read_csv(path):
    with Path(path).open(newline='', encoding='utf-8-sig') as f:
        return list(csv.DictReader(line for line in f if not line.startswith('#') and line.strip()))


def _write_csv(path, rows, fields=None):
    if not rows:
        return
    fields = fields or list(rows[0])
    with Path(path).open('w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=fields, extrasaction='ignore'); w.writeheader(); w.writerows(rows)


def _command(ser, command, prefix, timeout=8):
    ser.write((command + '\n').encode('ascii')); ser.flush()
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        line = ser.readline().decode('ascii', 'replace').strip()
        if line.startswith(prefix): return line
        if line.startswith(('ERROR,', 'EXP,ERROR,', 'FAULT,')):
            raise RuntimeError(f'Teensy rejected {command}: {line}')
    raise TimeoutError(f'Teensy response timeout for {command} ({prefix})')


def _sync_trials(ser, count, anchor=None):
    trials=[]; previous=None; epoch=0
    for i in range(count):
        t0=time.perf_counter_ns(); ser.write(b'LOG,1,SYNC\n'); ser.flush()
        deadline=time.monotonic()+3; line=''
        while time.monotonic()<deadline:
            line=ser.readline().decode('ascii','replace').strip()
            if line.startswith('LOG,1,SYNC,'): break
        t1=time.perf_counter_ns()
        if not line.startswith('LOG,1,SYNC,'): raise TimeoutError(f'SYNC response missing: {line!r}')
        raw=int(line.rsplit(',',1)[1]) & 0xffffffff
        if previous is None and anchor is not None: epoch=max(0, round((anchor-raw)/WRAP)*WRAP)
        if previous is not None and raw < previous and previous-raw > WRAP//2: epoch += WRAP
        unwrapped=epoch+raw; previous=raw
        trials.append({'trial_index':i,'t0_ns':t0,'t1_ns':t1,'teensy_us':raw,
                       'teensy_us_unwrapped':unwrapped,'rtt_ns':t1-t0,'pc_mid_ns':(t0+t1)//2})
    best=min(trials,key=lambda r:r['rtt_ns'])
    return trials, {'rtt_min_ns':min(r['rtt_ns'] for r in trials),
                    'rtt_mean_ns':statistics.mean(r['rtt_ns'] for r in trials),
                    'rtt_median_ns':statistics.median(r['rtt_ns'] for r in trials),
                    'rtt_max_ns':max(r['rtt_ns'] for r in trials),
                    'best_rtt_ns':best['rtt_ns'],'best_offset_ns':best['pc_mid_ns']-best['teensy_us_unwrapped']*1000,
                    'representative_teensy_us':best['teensy_us_unwrapped'],
                    'representative_pc_ns':best['pc_mid_ns'],'uncertainty_estimate_ns':best['rtt_ns']/2}


class _LepAcquisition:
    def __init__(self, port):
        self.port=port; self.lock=threading.RLock(); self.ready=threading.Event(); self.stop_event=threading.Event()
        self.log_open=threading.Event(); self.log_closed=threading.Event(); self.log_closed.set()
        self.history=deque(maxlen=6000); self.tare_offset=(0.0,)*6; self.logging=False
        self.log_path=None; self.error=None; self.rate=0.0; self.count=0; self.diagnostics={}
        self.thread=threading.Thread(target=self._run,name='Leptrino acquisition',daemon=True); self.thread.start()

    def _run(self):
        try:
            with lep.Leptrino(port=self.port) as sensor:
                sensor.start(); self.sensor=sensor; self.ready.set(); first=last=None; count=0
                file=writer=None
                while not self.stop_event.is_set():
                    with self.lock: requested=self.logging; path=self.log_path
                    if requested and writer is None:
                        file=Path(path).open('x',newline='',encoding='utf-8',buffering=1024*1024)
                        writer=csv.writer(file); writer.writerow((*lep.CSV_HEADER, *(f'{a}_tare' for a in lep.AXES)))
                        file.flush(); self.log_closed.clear(); self.log_open.set()
                    if not requested and writer is not None:
                        file.flush(); file.close(); file=writer=None; self.log_open.clear(); self.log_closed.set()
                    sample=sensor.read_sample()
                    if sample is None: continue
                    now=sample.time_pc_ns; last=now; count+=1
                    if first is None: first=now
                    with self.lock:
                        corrected=tuple(v-z for v,z in zip(sample.values,self.tare_offset))
                        self.history.append((sample.time_sensor_s,*sample.values))
                        self.count=count
                        if count>1 and last>first: self.rate=(count-1)*1e9/(last-first)
                    if writer: writer.writerow((*sample.csv_row(), *(f'{v:.9f}' for v in corrected)))
                if file: file.flush(); file.close(); self.log_open.clear(); self.log_closed.set()
                self.diagnostics=vars(sensor.diagnostics).copy()
        except Exception as exc:
            self.error=str(exc); self.ready.set()

    def tare(self):
        with self.lock:
            if len(self.history)<max(30,round(0.25*LEPTRINO_FS)): raise RuntimeError('Leptrino has not collected enough samples to tare.')
            values=list(self.history)[-min(len(self.history),round(0.5*LEPTRINO_FS)):]
            self.tare_offset=tuple(statistics.mean(row[i+1] for row in values) for i in range(6))
            return self.tare_offset

    def start_log(self,path):
        with self.lock:
            if self.error: raise RuntimeError(self.error)
            self.log_path=Path(path); self.logging=True
        if not self.log_open.wait(3): raise TimeoutError('Leptrino CSV logger did not start')

    def stop_log(self):
        with self.lock: self.logging=False
        self.log_closed.wait(3)

    def snapshot(self):
        with self.lock: return list(self.history), self.rate, self.count, self.tare_offset, self.logging

    def close(self):
        self.stop_event.set(); self.thread.join(timeout=5)


class Experiment:
    def __init__(self, teensy_port=TEENSY_PORT, leptrino_port=LEPTRINO_PORT, output_dir=DATA_DIR):
        self.teensy_port=teensy_port; self.leptrino_port=leptrino_port; self.output_dir=Path(output_dir)
        self.ser=None; self.lep=None; self.folder=None; self.lep_csv=None; self.pre_trials=[]; self.pre_stats={}; self.post_trials=[]; self.post_stats={}
        self.completed=False; self._last_status={}; self.teensy_error=None

    def connect(self):
        import serial
        if self.ser is None:
            try:
                self.ser=serial.Serial(self.teensy_port,115200,timeout=.5,write_timeout=3,dsrdtr=False,rtscts=False)
                self.ser.dtr=False; self.ser.rts=False; time.sleep(1.5); self.ser.reset_input_buffer()
                identity=_command(self.ser,'LOG,1,IDENTIFY','LOG,1,IDENTIFY,')
                if not identity.endswith(',RFOBFR3'): raise RuntimeError(f'Unexpected Teensy firmware/schema: {identity}')
                self.identity=identity; self.teensy_error=None
            except Exception as exc:
                self.teensy_error=str(exc)
                if self.ser is not None:
                    try: self.ser.close()
                    except Exception: pass
                self.ser=None
        if self.lep is None:
            self.lep=_LepAcquisition(self.leptrino_port)
            if not self.lep.ready.wait(8): raise TimeoutError('Leptrino connection timed out')
            if self.lep.error: raise RuntimeError(self.lep.error)
        if self.teensy_error: raise RuntimeError(f'Teensy {self.teensy_port}: {self.teensy_error}')
        return self.identity

    def _require(self):
        if self.ser is None: self.connect()

    def _send(self, command, prefix, timeout=8):
        self._require(); return _command(self.ser,command,prefix,timeout)

    def _write(self, command):
        self._require(); self.ser.write((command+'\n').encode('ascii')); self.ser.flush()

    def _raw_status(self):
        self._require(); self.ser.write(b'STATUS\n'); self.ser.flush()
        deadline=time.monotonic()+2
        while time.monotonic()<deadline:
            line=self.ser.readline().decode('ascii','replace').strip()
            if line.startswith('STATUS,'):
                p=line.split(','); d={}; i=1
                while i+1<len(p):
                    if p[i]=='FAULT' and i+2<len(p): d['FAULT']=p[i+1]; d['FAULT_NAME']=p[i+2]; i+=3
                    else: d[p[i]]=p[i+1]; i+=2
                exp=''
                while time.monotonic()<deadline:
                    exp=self.ser.readline().decode('ascii','replace').strip()
                    if exp.startswith('EXP,'): break
                if exp.startswith('EXP,'):
                    q=exp.split(','); d.update({f'EXP_{q[i]}':q[i+1] for i in range(1,len(q)-1,2)})
                return d
            if line.startswith('ERROR,'): raise RuntimeError(line)
        raise TimeoutError('STATUS timeout')

    def communication_on(self):
        self._require()
        self._send('S','ZERO_STARTED',timeout=5)
        for name in ('KR1 0','KR2 0','KF1 0','KF2 0'): self._write(name)
        deadline=time.monotonic()+5
        while time.monotonic()<deadline:
            s=self._raw_status()
            if int(s.get('M1_RX_OK','0'))>0 and int(s.get('M2_RX_OK','0'))>0 and s.get('RUNNING')=='1':
                return {'ok':True,'m1_rx':int(s['M1_RX_OK']),'m2_rx':int(s['M2_RX_OK'])}
            time.sleep(.1)
        try: self._send('X','STOPPED',timeout=5)
        except Exception: pass
        raise TimeoutError('M1/M2 feedback did not become valid; communication was stopped. Retry Communication ON.')

    def communication_off(self):
        return self.stop_controller_and_communication()

    def start_gravity_mode(self):
        self._require()
        s=self._raw_status()
        if s.get('RUNNING')!='1': raise RuntimeError('Start Communication ON first.')
        for name in ('KR1 0','KR2 0','KF1 0','KF2 0'): self._write(name)
        return self._send('ON','CONTROL,ON',timeout=3)

    def zero_calibration(self):
        if self.lep is None: self.connect()
        if self.completed or (self.lep and self.lep.logging): raise RuntimeError('Zero calibration is only available before experiment logging starts.')
        return self.lep.tare()

    def configure_experiment(self, sequence=EXPERIMENT_SEQUENCE):
        parts=[]
        for mode,duration in sequence:
            cycles=round(float(duration)*TEENSY_FS)
            if mode not in (1,2,3) or cycles<=0: raise ValueError('Each experiment step needs a mode 1..3 and positive duration.')
            parts.append(f'{mode}:{cycles}')
        if len(parts)!=3: raise ValueError('Firmware EXP_CONFIG requires three steps.')
        return self._send('EXP_CONFIG,'+','.join(parts),'EXP,CONFIGURED,1')

    def start_experiment(self):
        self._require()
        if self.lep is None: self.connect()
        s=self._raw_status()
        if s.get('ON')!='1' or s.get('RUNNING')!='1': raise RuntimeError('Start Gravity Mode before the experiment.')
        if self.folder is not None and not self.completed: raise RuntimeError('An experiment is already active.')
        self.output_dir.mkdir(parents=True,exist_ok=True)
        self.folder=self.output_dir/datetime.now().strftime('%Y%m%d_%H%M%S_%f'); self.folder.mkdir()
        self.lep_csv=self.folder/'leptrino.csv'
        offsets=self.lep.snapshot()[3]
        self.lep.start_log(self.lep_csv)
        try:
            self.pre_trials,self.pre_stats=_sync_trials(self.ser,SYNC_TRIALS)
            with (self.folder/'sync_pre.csv').open('w',newline='',encoding='utf-8') as f:
                w=csv.DictWriter(f,fieldnames=self.pre_trials[0].keys());w.writeheader();w.writerows(self.pre_trials)
            self.configure_experiment()
            self._send('EXP_START','EXP,START_ACCEPTED')
        except Exception:
            self.lep.stop_log(); raise
        self.completed=False
        self.info={'experiment_datetime':datetime.now().astimezone().isoformat(),'firmware':self.identity.split(',')[3],
                   'schema':'RFOBFR3','teensy_port':self.teensy_port,'leptrino_port':self.leptrino_port,
                   'teensy_fs_hz':TEENSY_FS,'leptrino_fs_hz':LEPTRINO_FS,'sequence':EXPERIMENT_SEQUENCE,
                   'mode_gains':{'1':[0,0,0,0],'2':[0,0,1,1],'3':[.7,1,.1,1]},'leptrino_zero_offset':offsets,
                   'pc_clock':'time.perf_counter_ns','sync_algorithm':'minimum RTT midpoint with pre/post affine drift correction',
                   'sync_pre':self.pre_stats,'execution_result':'running'}
        return str(self.folder)

    def get_status(self):
        s=self._raw_status(); self._last_status=s
        if s.get('EXP_DONE')=='1' and not self.completed:
            self.post_trials,self.post_stats=_sync_trials(self.ser,SYNC_TRIALS,int(self.pre_stats['representative_teensy_us']))
            with (self.folder/'sync_post.csv').open('w',newline='',encoding='utf-8') as f:
                w=csv.DictWriter(f,fieldnames=self.post_trials[0].keys());w.writeheader();w.writerows(self.post_trials)
            self.lep.stop_log(); self.completed=True
            self.info.update({'sync_post':self.post_stats,'execution_result':'experiment completed; controller remains active'})
            (self.folder/'sync_info.json').write_text(json.dumps(self.info,indent=2,ensure_ascii=False),encoding='utf-8')
        return s

    def stop_controller_and_communication(self):
        if self.ser is None: return 'already stopped'
        response=self._send('X','STOPPED',timeout=8)
        return response

    def fetch_and_process(self):
        if not self.completed: raise RuntimeError('Wait for the 45-second experiment to complete first.')
        if self.ser is not None: self.ser.close(); self.ser=None
        script=ROOT/'SDlog'/'fetch_log.ps1'
        proc=subprocess.run(['powershell','-NoProfile','-ExecutionPolicy','Bypass','-File',str(script),'-Port',self.teensy_port,
                             '-OutputDir',str(self.folder),'-PythonExe',sys.executable],capture_output=True,text=True,timeout=240)
        (self.folder/'fetch_log.txt').write_text(proc.stdout+'\n'+proc.stderr,encoding='utf-8')
        if proc.returncode: raise RuntimeError(f'SD Fetch failed; see {self.folder / "fetch_log.txt"}')
        bins=list(self.folder.glob('trans_ctrl_RFOB_Gravity_Fric2_Sync_*.bin'))
        if len(bins)!=1: raise RuntimeError(f'Expected one RFOBFR3 binary in this output folder; found {len(bins)}')
        bins[0].replace(self.folder/'teensy.bin')
        csvs=list(self.folder.glob('trans_ctrl_RFOB_Gravity_Fric2_Sync_*.csv'))
        if len(csvs)!=1: raise RuntimeError(f'Expected one converted RFOBFR3 CSV; found {len(csvs)}')
        csvs[0].replace(self.folder/'teensy.csv')
        self._align_and_save(); return str(self.folder)

    def _align_and_save(self):
        teensy=_read_csv(self.folder/'teensy.csv'); lep_rows=_read_csv(self.folder/'leptrino.csv')
        if not teensy or not lep_rows: raise RuntimeError('One or both acquired CSV files are empty.')
        pre=self.pre_stats; post=self.post_stats
        t0=int(pre['representative_teensy_us']); p0=int(pre['representative_pc_ns'])
        t1=int(post['representative_teensy_us']); p1=int(post['representative_pc_ns'])
        slope=(p1-p0)/(t1-t0); drift_ppm=(slope/1000-1)*1e6
        unwrapped=[]; last=None
        for row in teensy:
            raw=int(row['timestamp_us'])&0xffffffff
            if last is None:
                delta=(raw-(t0&0xffffffff))&0xffffffff
                if delta>=WRAP//2: delta-=WRAP
                unwrapped.append(t0+delta)
            else:
                delta=(raw-last)&0xffffffff
                if delta>=WRAP//2: delta-=WRAP
                unwrapped.append(unwrapped[-1]+delta)
            last=raw
        trows=[]
        for row,u in zip(teensy,unwrapped):
            pc=int(p0+slope*(u-t0)); trows.append({**row,'timestamp_us_unwrapped':u,'timestamp_pc_drift_corrected_ns':pc})
        common0=trows[0]['timestamp_pc_drift_corrected_ns']
        for r in trows: r['time_common_s']=f'{(r["timestamp_pc_drift_corrected_ns"]-common0)/1e9:.9f}'
        _write_csv(self.folder/'teensy.csv',trows)
        # Fit sensor sample number to the shared perf_counter receive clock.
        sx=[int(r['sample_index'])/LEPTRINO_FS for r in lep_rows]; py=[int(r['time_pc_ns']) for r in lep_rows]
        xm=statistics.mean(sx); ym=statistics.mean(py); denom=sum((x-xm)**2 for x in sx)
        lslope=sum((x-xm)*(y-ym) for x,y in zip(sx,py))/denom
        intercept=ym-lslope*xm; lrows=[]
        for row,x in zip(lep_rows,sx):
            est=int(intercept+lslope*x); corrected={a:float(row[a+'_tare']) for a in lep.AXES}
            lrows.append({**row,'timestamp_pc_est_ns':est,'time_common_rx_s':f'{(int(row["time_pc_ns"])-common0)/1e9:.9f}',
                          'time_common_s':f'{(est-common0)/1e9:.9f}'})
        _write_csv(self.folder/'leptrino.csv',lrows)
        xt=[r['timestamp_pc_drift_corrected_ns'] for r in trows]; out=[]
        continuous=[c for c in trows[0] if c.startswith(('M1_','M2_','tau_')) and c not in ('M1_rx_sequence','M2_rx_sequence','M1_rx_age_us','M2_rx_age_us')]
        discrete={'mode_id','enabled','run_state','fault_reason','flags','sample_index','M1_rx_sequence','M2_rx_sequence','M1_rx_age_us','M2_rx_age_us','KR1','KR2','KF1','KF2'}
        for lr in lrows:
            t=int(lr['timestamp_pc_est_ns']); j=bisect.bisect_right(xt,t)-1
            if j<0 or j>=len(xt)-1: continue
            gap=xt[j+1]-xt[j]
            if gap<=0 or gap>3000: continue
            a,b=trows[j],trows[j+1]; same_mode=a['mode_id']==b['mode_id']; f=(t-xt[j])/gap
            row={'time_common_s':lr['time_common_s'],'leptrino_sample_index':lr['sample_index']}
            for c in lep.AXES: row[c]=lr[c]; row[c+'_tare']=lr[c+'_tare']
            for c in trows[0]:
                if c in ('time_common_s','timestamp_pc_drift_corrected_ns','timestamp_us_unwrapped'): continue
                if c in discrete: row['teensy_'+c]=a[c]
                elif c in continuous and same_mode:
                    try: row['teensy_'+c]=float(a[c])*(1-f)+float(b[c])*f
                    except (ValueError,TypeError): row['teensy_'+c]=a[c]
                else: row['teensy_'+c]=a[c]
            out.append(row)
        _write_csv(self.folder/'synchronized.csv',out)
        gaps=sum(max(0,int(b['sample_index'])-int(a['sample_index'])-1) for a,b in zip(teensy,teensy[1:]))
        mode_counts={str(m):sum(int(r['mode_id'])==m for r in teensy) for m in (1,2,3)}
        lep_times=[int(r['time_pc_ns']) for r in lrows]
        summary={'teensy_rows':len(teensy),'teensy_sample_rate_hz':(len(teensy)-1)*1e9/max(1,trows[-1]['timestamp_pc_drift_corrected_ns']-trows[0]['timestamp_pc_drift_corrected_ns']),
                 'teensy_missing_indices':gaps,'mode_counts':mode_counts,'leptrino_rows':len(lrows),
                 'leptrino_receive_rate_hz':(len(lrows)-1)*1e9/max(1,lep_times[-1]-lep_times[0]),
                 'integrated_rows':len(out),'clock_drift_ppm':drift_ppm,'leptrino_diagnostics':getattr(self.lep,'diagnostics',{})}
        self.info.update({'acquisition':summary,'execution_result':'data processed','sync_uncertainty_note':'Leptrino internal/USB latency is not included in the software clock estimate.'})
        (self.folder/'sync_info.json').write_text(json.dumps(self.info,indent=2,ensure_ascii=False),encoding='utf-8')
        (self.folder/'report.txt').write_text('Integrated experiment report\n'+json.dumps(summary,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
        self.connect()

    def close(self):
        if self.lep: self.lep.close(); self.lep=None
        if self.ser and self.ser.is_open: self.ser.close()
        self.ser=None


def cli(args):
    ex=Experiment(args.teensy_port,args.leptrino_port,args.output_dir)
    try:
        print('Connected:',ex.connect())
        print('Commands: communication_on, communication_off, gravity, tare, start, status, stop, fetch, exit')
        while True:
            cmd=input('experiment> ').strip().lower()
            try:
                if cmd in ('exit','quit'): break
                if cmd=='communication_on': print(ex.communication_on())
                elif cmd=='communication_off': print(ex.communication_off())
                elif cmd=='gravity': print(ex.start_gravity_mode())
                elif cmd=='tare': print('Leptrino zero offset:',ex.zero_calibration())
                elif cmd=='start': print('Experiment folder:',ex.start_experiment())
                elif cmd=='status': print(ex.get_status())
                elif cmd=='stop': print(ex.stop_controller_and_communication())
                elif cmd=='fetch': print('Saved:',ex.fetch_and_process())
                elif cmd: print('Unknown command')
            except Exception as e: print('ERROR:',e)
    finally: ex.close()


def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('--teensy-port',default=TEENSY_PORT); p.add_argument('--leptrino-port',default=LEPTRINO_PORT)
    p.add_argument('--output-dir',type=Path,default=DATA_DIR); p.add_argument('--cli',action='store_true'); p.add_argument('--test-run',action='store_true')
    a=p.parse_args()
    if a.cli: cli(a); return 0
    if a.test_run: print('Automatic run requires explicit physical system supervision; use the GUI workflow or --cli.'); return 2
    p.print_help(); return 0

if __name__=='__main__': raise SystemExit(main())
