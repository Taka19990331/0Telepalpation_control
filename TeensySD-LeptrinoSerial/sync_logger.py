"""Synchronize Teensy SYNC0001 SD records with the existing Leptrino logger."""
from __future__ import annotations
import argparse, bisect, csv, json, math, statistics, struct, subprocess, sys, threading, time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT_DEFAULT = ROOT / 'data_sync'
LEP_DIR = ROOT / 'Leptrino_logger'
sys.path.insert(0, str(LEP_DIR))
import leptrino_logger as lep
import plot_sync_results

WRAP = 1 << 32
SYNC_CMD = 'LOG,1,SYNC\n'

def command(ser, text, expected, timeout=10):
    ser.reset_input_buffer()
    ser.write((text+'\n').encode('ascii'))
    deadline=time.monotonic()+timeout
    while time.monotonic()<deadline:
        line=ser.readline().decode('ascii','replace').strip()
        if line.startswith(expected): return line
        if line.startswith('LOG,1,ERROR,'): raise RuntimeError(line)
    raise TimeoutError(f'timed out waiting for {expected}')

def sync_trials(ser, count, anchor=None):
    trials=[]; previous=None; epoch=0
    for i in range(count):
        t0=time.perf_counter_ns()
        ser.write(SYNC_CMD.encode('ascii'))
        line=ser.readline().decode('ascii','replace').strip()
        t1=time.perf_counter_ns()
        prefix='LOG,1,SYNC,'
        if not line.startswith(prefix): raise RuntimeError(f'unexpected SYNC response: {line!r}')
        raw=int(line[len(prefix):]) & 0xffffffff
        if previous is None and anchor is not None:
            epoch=max(0,round((anchor-raw)/WRAP)*WRAP)
        if previous is not None and raw < previous and previous-raw > WRAP//2: epoch += WRAP
        unwrapped=epoch+raw; previous=raw
        rtt=t1-t0; mid=(t0+t1)//2
        trials.append({'trial_index':i,'t0_ns':t0,'t1_ns':t1,'teensy_us':raw,
                       'teensy_us_unwrapped':unwrapped,'rtt_ns':rtt,'pc_mid_ns':mid,
                       'offset_ns':mid-unwrapped*1000})
    return trials

def stats(trials):
    rtt=[x['rtt_ns'] for x in trials]; off=[x['offset_ns'] for x in trials]
    idx=min(range(len(trials)),key=lambda i:rtt[i]); best=trials[idx]
    return {'rtt_min_ns':min(rtt),'rtt_max_ns':max(rtt),'rtt_mean_ns':statistics.mean(rtt),
            'rtt_median_ns':statistics.median(rtt),'rtt_std_ns':statistics.pstdev(rtt),
            'offset_mean_ns':statistics.mean(off),'offset_median_ns':statistics.median(off),
            'offset_std_ns':statistics.pstdev(off),'best_trial_index':idx,
            'best_rtt_ns':best['rtt_ns'],'best_offset_ns':best['offset_ns'],
            'uncertainty_estimate_ns':best['rtt_ns']/2,
            'representative_teensy_us':best['teensy_us_unwrapped'],
            'representative_pc_ns':best['pc_mid_ns']}

def write_sync(path, trials):
    with path.open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=trials[0].keys()); w.writeheader(); w.writerows(trials)

def effective_rate(times):
    if len(times)<2 or times[-1]<=times[0]: return 0.0
    return (len(times)-1)*1e9/(times[-1]-times[0])

def read_rows(path):
    with path.open(newline='',encoding='utf-8-sig') as f:
        return list(csv.DictReader(line for line in f if not line.startswith('#')))

def write_dict_rows(path, rows):
    if not rows: return
    with path.open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)

def linear_fit(x, y):
    xm=statistics.mean(x); ym=statistics.mean(y)
    denom=sum((v-xm)**2 for v in x)
    slope=sum((a-xm)*(b-ym) for a,b in zip(x,y))/denom if denom else 1e9
    return slope,ym-slope*xm

def align_data(folder, pre, post, lep_records, lep_diag, setting):
    teensy_path=folder/'teensy.csv'; trows=read_rows(teensy_path)
    metadata={}
    with teensy_path.open(encoding='utf-8-sig') as f:
        for line in f:
            if not line.startswith('#'): break
            for token in line[1:].strip().split(','):
                if '=' in token:
                    k,v=token.split('=',1); metadata[k]=v
    if not trows: raise ValueError('Teensy CSV has no data rows')
    pre_t=pre['representative_teensy_us']; pre_p=pre['representative_pc_ns']
    post_t=post['representative_teensy_us']; post_p=post['representative_pc_ns']
    if post_t<=pre_t: raise ValueError('Teensy sync clock did not advance')
    slope=(post_p-pre_p)/(post_t-pre_t)
    drift_ppm=(slope/1000.0-1.0)*1e6
    prev_raw=None; unwrapped=[]
    for row in trows:
        raw=int(row['timestamp_us']) & 0xffffffff
        if prev_raw is None:
            delta=(raw-(pre_t & 0xffffffff)) & 0xffffffff
            if delta>=WRAP//2: delta-=WRAP
            val=pre_t+delta
        else:
            delta=(raw-prev_raw) & 0xffffffff
            if delta>=WRAP//2: delta-=WRAP
            val=unwrapped[-1]+delta
        unwrapped.append(val); prev_raw=raw
    ts_rows=[]
    for r,u in zip(trows,unwrapped):
        off_ns=int(pre_p+1000*(u-pre_t))
        drift_ns=int(pre_p+slope*(u-pre_t))
        ts_rows.append({**r,'timestamp_us_unwrapped':u,
                        'timestamp_pc_offset_only_ns':off_ns,
                        'timestamp_pc_drift_corrected_ns':drift_ns})
    common_t0=ts_rows[0]['timestamp_pc_drift_corrected_ns']
    for r in ts_rows:
        r['time_common_offset_only_s']=f'{(r["timestamp_pc_offset_only_ns"]-common_t0)/1e9:.9f}'
        r['time_common_s']=f'{(r["timestamp_pc_drift_corrected_ns"]-common_t0)/1e9:.9f}'
    write_dict_rows(folder/'teensy_synced.csv',ts_rows)

    if not lep_records: raise ValueError('Leptrino CSV has no samples')
    # Fit sensor's sample-index time to the same perf_counter_ns receive clock.
    sensor=[int(r['sample_index'])/setting['leptrino_fs_hz'] for r in lep_records]
    origin_ns=int(lep_records[0]['time_pc_ns'])
    received=[int(r['time_pc_ns'])-origin_ns for r in lep_records]
    fit_slope,fit_intercept=linear_fit(sensor,received)
    lr=[]
    for row,x in zip(lep_records,sensor):
        est=origin_ns+int(fit_intercept+fit_slope*x)
        lr.append({**row,'timestamp_pc_est_ns':est,
                   'time_common_rx_s':f'{(int(row["time_pc_ns"])-common_t0)/1e9:.9f}',
                   'time_common_s':f'{(est-common_t0)/1e9:.9f}'})
    write_dict_rows(folder/'leptrino_synced.csv',lr)
    # Interpolate continuous Teensy values at Leptrino estimated sensor times;
    # square wave uses previous-sample hold and extrapolation is excluded.
    xt=[r['timestamp_pc_drift_corrected_ns'] for r in ts_rows]
    fields=('sine_1Hz','sine_10Hz','sine_50Hz')
    integrated=[]
    for r in lr:
        t=int(r['timestamp_pc_est_ns'])
        j=bisect.bisect_right(xt,t)-1
        if j<0 or j>=len(xt)-1: continue
        gap=xt[j+1]-xt[j]
        if gap<=0: continue
        f=(t-xt[j])/gap
        out={'time_common_s':r['time_common_s'],'leptrino_sample_index':r['sample_index']}
        for axis in lep.AXES: out[axis]=r[axis]
        for field in fields:
            out['teensy_'+field]=float(ts_rows[j][field])*(1-f)+float(ts_rows[j+1][field])*f
        out['teensy_square_1Hz']=ts_rows[j]['square_1Hz']
        integrated.append(out)
    write_dict_rows(folder/'synchronized.csv',integrated)
    tx=[int(r['timestamp_us_unwrapped']) for r in ts_rows]
    tr=[int(r['time_pc_ns']) for r in lep_records]
    lep_intervals=[b-a for a,b in zip(tr,tr[1:])]
    teensy_intervals=[b-a for a,b in zip(tx,tx[1:])]
    return {
      'clock_drift_ns_per_us':slope,'clock_drift_ppm':drift_ppm,
      'teensy_rows':len(ts_rows),'leptrino_rows':len(lep_records),'integrated_rows':len(integrated),
      'teensy_sample_index_gaps':sum(max(0,int(b['sample_index'])-int(a['sample_index'])-1) for a,b in zip(trows,trows[1:])),
      'teensy_sample_rate_hz':effective_rate([r['timestamp_pc_drift_corrected_ns'] for r in ts_rows]),
      'leptrino_receive_rate_hz':effective_rate(tr),'teensy_timestamp_interval_us_mean':statistics.mean(teensy_intervals) if teensy_intervals else None,
      'teensy_timestamp_interval_us_min':min(teensy_intervals) if teensy_intervals else None,
      'teensy_timestamp_interval_us_max':max(teensy_intervals) if teensy_intervals else None,
      'leptrino_receive_interval_us_mean':statistics.mean(lep_intervals)/1000 if lep_intervals else None,
      'leptrino_receive_interval_us_std':statistics.pstdev(lep_intervals)/1000 if lep_intervals else None,
      'leptrino_receive_interval_us_min':min(lep_intervals)/1000 if lep_intervals else None,
      'leptrino_receive_interval_us_median':statistics.median(lep_intervals)/1000 if lep_intervals else None,
      'leptrino_receive_interval_us_max':max(lep_intervals)/1000 if lep_intervals else None,
      'leptrino_sensor_time_fit_ns_per_s':fit_slope,
      'teensy_overflow_count':int(metadata['status']) if 'status' in metadata else None,
      'common_t0_ns':common_t0,
      'common_overlap_s':[max(float(ts_rows[0]['time_common_s']),float(lr[0]['time_common_s'])),
                           min(float(ts_rows[-1]['time_common_s']),float(lr[-1]['time_common_s']))],
      'leptrino_diagnostics':vars(lep_diag)}

def acquisition_thread(sensor, path, stop_event, errors, counts):
    try:
        with path.open('x',newline='',encoding='utf-8') as f:
            writer=csv.writer(f); writer.writerow(lep.CSV_HEADER)
            while not stop_event.is_set():
                sample=sensor.read_sample()
                if sample is not None:
                    writer.writerow(sample.csv_row()); counts.append(sample.time_pc_ns)
            f.flush()
    except BaseException as exc: errors.append(exc)

def run(args):
    from serial import Serial
    stamp=datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    folder=args.output_dir.resolve()/stamp; folder.mkdir(parents=True,exist_ok=False)
    teensy=Serial(args.teensy_port,115200,timeout=1,write_timeout=3,dsrdtr=False,rtscts=False)
    teensy.dtr=False; teensy.rts=False
    try:
        identity=command(teensy,'LOG,1,IDENTIFY','LOG,1,IDENTIFY,')
        if not identity.endswith(',SYNC0001'): raise RuntimeError(f'unexpected Teensy identity: {identity}')
        if args.sync_only:
            trials=sync_trials(teensy,args.sync_trials); write_sync(folder/'sync_pre.csv',trials)
            info={'firmware':identity.split(',')[3],'schema':'SYNC0001','teensy_port':args.teensy_port,
                  'pc_clock':'time.perf_counter_ns','sync_only':True,'sync_pre':stats(trials)}
            (folder/'sync_info.json').write_text(json.dumps(info,indent=2),encoding='utf-8')
            info['plots']=plot_sync_results.generate(folder)
            (folder/'sync_info.json').write_text(json.dumps(info,indent=2),encoding='utf-8')
            print(json.dumps(info['sync_pre'],indent=2)); return
        recording_requested=False
        with lep.Leptrino(port=args.leptrino_port) as sensor:
            sensor.start(); stop=threading.Event(); errors=[]; receive_ns=[]
            worker=threading.Thread(target=acquisition_thread,args=(sensor,folder/'leptrino.csv',stop,errors,receive_ns),daemon=True)
            worker.start()
            try:
                pre_trials=sync_trials(teensy,args.sync_trials); write_sync(folder/'sync_pre.csv',pre_trials)
                recording_requested=True
                start_response=command(teensy,'LOG,1,START','LOG,1,STARTED,')
                run_start=time.perf_counter()
                while time.perf_counter()-run_start<args.duration:
                    time.sleep(min(0.1,max(0,args.duration-(time.perf_counter()-run_start))))
                stop_response=command(teensy,'LOG,1,STOP','LOG,1,STOPPED,',timeout=30)
                recording_requested=False
                post_trials=sync_trials(teensy,args.sync_trials,stats(pre_trials)['representative_teensy_us']); write_sync(folder/'sync_post.csv',post_trials)
            finally:
                if recording_requested:
                    try:
                        teensy.reset_input_buffer(); teensy.write(b'LOG,1,STOP\n')
                        deadline=time.monotonic()+30
                        while time.monotonic()<deadline:
                            response=teensy.readline().decode('ascii','replace').strip()
                            if response.startswith('LOG,1,STOPPED,'): break
                    except Exception:
                        pass
                stop.set(); worker.join(timeout=5); sensor.stop()
                if worker.is_alive(): raise TimeoutError('Leptrino worker did not stop')
                if errors: raise errors[0]
                if not receive_ns: raise RuntimeError('Leptrino worker received no samples')
                diagnostics=sensor.diagnostics
        teensy.close()
        fetch=ROOT/'SDlog'/'fetch_log.ps1'
        p=subprocess.run(['powershell','-NoProfile','-ExecutionPolicy','Bypass','-File',str(fetch),
                          '-Port',args.teensy_port,'-OutputDir',str(folder),'-PythonExe',sys.executable],
                         text=True,capture_output=True,timeout=180)
        (folder/'fetch_log.txt').write_text(p.stdout+'\n'+p.stderr,encoding='utf-8')
        if p.returncode: raise RuntimeError(f'SD log fetch failed; see {folder / "fetch_log.txt"}')
        bins=list(folder.glob('*.bin'))
        if len(bins)!=1: raise RuntimeError(f'expected one fetched Teensy .bin file, found {len(bins)}')
        bins[0].replace(folder/'teensy.bin')
        start_fields=start_response.split(',')
        if len(start_fields)!=5: raise RuntimeError(f'malformed start response: {start_response}')
        with (folder/'teensy.bin').open('rb') as binary:
            header=struct.unpack('<8sIIII10I',binary.read(64))
        if header[0]!=b'SYNC0001' or header[4]!=(int(start_fields[4])&0xffffffff):
            raise RuntimeError('Fetched SD log does not match this run start timestamp')
        csvs=[p for p in folder.glob('*.csv') if p.name.startswith('Teensy_sync_test_')]
        if len(csvs)!=1: raise RuntimeError(f'expected one converted Teensy CSV, found {len(csvs)}')
        csvs[0].replace(folder/'teensy.csv')
        pre=stats(pre_trials); post=stats(post_trials)
        setting={'leptrino_fs_hz':sensor.fs}
        results=align_data(folder,pre,post,read_rows(folder/'leptrino.csv'),diagnostics,setting)
        stop_fields=stop_response.split(',')
        if len(stop_fields)!=5 or int(stop_fields[3])!=results['teensy_rows']:
            raise RuntimeError('Fetched SD log row count does not match the STOP completion response')
        results['teensy_stop_status']=int(stop_fields[4])
        info={'experiment_datetime':datetime.now().astimezone().isoformat(),'firmware':identity.split(',')[3],
              'schema':'SYNC0001','teensy_port':args.teensy_port,'leptrino_port':args.leptrino_port,
              'configured_teensy_hz':2000,'configured_leptrino_hz':sensor.fs,'duration_s':args.duration,
              'pc_clock':'time.perf_counter_ns','sync_algorithm':'lowest RTT midpoint; pre/post affine drift correction',
              'sync_trials':args.sync_trials,'sync_pre':pre,'sync_post':post,'acquisition':results,
              'start_response':start_response,'stop_response':stop_response,
              'execution_result':'complete',
              'sync_uncertainty_note':'Half the best RTT is only a PC-Teensy midpoint uncertainty estimate; sensor internal/USB latency is not included.'}
        (folder/'sync_info.json').write_text(json.dumps(info,indent=2,ensure_ascii=False),encoding='utf-8')
        report=(f"Experiment: {info['experiment_datetime']}\nTeensy samples: {results['teensy_rows']} ({results['teensy_sample_rate_hz']:.3f} Hz)\n"
                f"Leptrino samples: {results['leptrino_rows']} ({results['leptrino_receive_rate_hz']:.3f} Hz)\n"
                f"SYNC RTT min/median/mean: {pre['rtt_min_ns']/1e6:.3f}/{pre['rtt_median_ns']/1e6:.3f}/{pre['rtt_mean_ns']/1e6:.3f} ms\n"
                f"Estimated clock drift: {results['clock_drift_ppm']:.3f} ppm\nTeensy dropped sample indices: {results['teensy_sample_index_gaps']}\nIntegrated rows: {results['integrated_rows']}\n"
                "Absolute sensor timestamp accuracy was not measured with a physical common event.\n")
        (folder/'report.txt').write_text(report,encoding='utf-8'); print(report); print(f'Output: {folder}')
        info['plots']=plot_sync_results.generate(folder)
        (folder/'sync_info.json').write_text(json.dumps(info,indent=2,ensure_ascii=False),encoding='utf-8')
    finally:
        if teensy.is_open: teensy.close()

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--teensy-port',default='COM4'); p.add_argument('--leptrino-port',default='COM10')
    p.add_argument('--duration',type=float,default=10); p.add_argument('--sync-trials',type=int,default=100)
    p.add_argument('--output-dir',type=Path,default=OUT_DEFAULT); p.add_argument('--sync-only',action='store_true')
    a=p.parse_args()
    if not math.isfinite(a.duration) or a.duration<=0: p.error('--duration must be positive and finite')
    if a.sync_trials<1: p.error('--sync-trials must be at least 1')
    try: run(a)
    except KeyboardInterrupt: print('Cancelled',file=sys.stderr); return 130
    except Exception as e: print(f'ERROR: {e}',file=sys.stderr); return 1
    return 0
if __name__=='__main__': raise SystemExit(main())
