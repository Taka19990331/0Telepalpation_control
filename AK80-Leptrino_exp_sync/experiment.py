"""Synchronized 15-chirp AK80 + Leptrino acquisition (Windows / Python 3)."""
from __future__ import annotations

import argparse
import csv
import json
import statistics
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
import leptrino_logger as lep

TEENSY_PORT = 'COM4'
LEPTRINO_PORT = 'COM10'
TEENSY_FS = 2000.0
LEPTRINO_FS = 1200.0
SYNC_TRIALS = 100
CHIRP_COUNT = 15
DATA_DIR = ROOT / 'data'
WRAP = 1 << 32
CONDITIONS = {
    'chirp_count': CHIRP_COUNT, 'teensy_sampling_frequency_hz': TEENSY_FS,
    'leptrino_nominal_sampling_frequency_hz': LEPTRINO_FS,
    'sweep_duration_s': 20.0, 'start_frequency_hz': 0.5, 'end_frequency_hz': 10.0,
    'start_amplitude_nm': 1.0, 'end_amplitude_nm': 10.0, 'amplitude_exponent': 1.0,
    'pre_hold_s': 1.0, 'post_hold_s': 2.0, 'motor_profile': '80B (CAN2 / ID2)',
    'kp_pd_nm_per_deg': 0.00278 * 4, 'kd_pd_nm_per_rad_s': 0.1,
    'torque_limit_nm': 15.0,
}


def sync_trials(send_sync, count=SYNC_TRIALS, anchor=None):
    rows=[]; previous=None; epoch=0
    for i in range(count):
        t0=time.perf_counter_ns(); raw=send_sync(); t1=time.perf_counter_ns()
        raw &= 0xffffffff
        if previous is None and anchor is not None: epoch=max(0, round((anchor-raw)/WRAP)*WRAP)
        if previous is not None and raw < previous and previous-raw > WRAP//2: epoch += WRAP
        unwrapped=epoch+raw; previous=raw
        rows.append({'trial_index':i,'t0_ns':t0,'t1_ns':t1,'teensy_us':raw,
                     'teensy_us_unwrapped':unwrapped,'rtt_ns':t1-t0,'pc_mid_ns':(t0+t1)//2})
    best=min(rows,key=lambda r:r['rtt_ns'])
    return rows, {'rtt_min_ns':min(r['rtt_ns'] for r in rows),
                  'rtt_mean_ns':statistics.mean(r['rtt_ns'] for r in rows),
                  'rtt_median_ns':statistics.median(r['rtt_ns'] for r in rows),
                  'best_rtt_ns':best['rtt_ns'], 'representative_teensy_us':best['teensy_us_unwrapped'],
                  'representative_pc_ns':best['pc_mid_ns'], 'uncertainty_estimate_ns':best['rtt_ns']/2}


class LepAcquisition:
    def __init__(self, port):
        self.port=port; self.lock=threading.RLock(); self.ready=threading.Event(); self.stop_event=threading.Event()
        self.log_open=threading.Event(); self.log_closed=threading.Event(); self.log_closed.set()
        self.capture_paused=threading.Event(); self.capture_paused.set()
        self.history=deque(maxlen=6000); self.tare_offset=(0.0,)*6; self.logging=False
        self.log_path=None; self.want_file=False; self.close_file=False
        self.error=None; self.rate=0.0; self.count=0; self.logged_count=0
        self.last_sample_pc_ns=None; self.diagnostics={}
        self.thread=threading.Thread(target=self._run,name='Leptrino acquisition',daemon=True); self.thread.start()

    def _run(self):
        file=writer=None
        try:
            with lep.Leptrino(port=self.port) as sensor:
                sensor.start(); self.sensor=sensor; self.ready.set(); first=last=None; count=0
                was_logging=False
                while not self.stop_event.is_set():
                    with self.lock:
                        requested=self.logging; path=self.log_path
                        want_file=self.want_file; close_file=self.close_file
                    if close_file:
                        if file: file.flush(); file.close(); file=writer=None
                        with self.lock:
                            self.close_file=False; self.want_file=False; self.log_path=None
                        self.log_open.clear(); self.log_closed.set(); self.capture_paused.set()
                    elif want_file and writer is None:
                        path=Path(path)
                        file=path.open('x',newline='',encoding='utf-8',buffering=1024*1024)
                        writer=csv.writer(file)
                        writer.writerow((*lep.CSV_HEADER, *(f'{axis}_tare' for axis in lep.AXES)))
                        file.flush()
                        self.log_open.set()
                    if requested:
                        self.capture_paused.clear()
                    else:
                        if was_logging and file: file.flush()
                        was_logging=False; self.capture_paused.set()
                    sample=sensor.read_sample()
                    if sample is None: continue
                    now=sample.time_pc_ns; last=now; count+=1
                    if first is None: first=now
                    with self.lock:
                        self.history.append((sample.time_sensor_s,*sample.values)); self.count=count
                        if count>1 and last>first: self.rate=(count-1)*1e9/(last-first)
                    if writer and requested:
                        with self.lock: offset=self.tare_offset
                        corrected=tuple(v-z for v,z in zip(sample.values,offset))
                        writer.writerow((*sample.csv_row(), *(f'{v:.9f}' for v in corrected)))
                        with self.lock:
                            self.logged_count+=1; self.last_sample_pc_ns=sample.time_pc_ns
                            flush_now=self.logged_count%1200==0
                        if flush_now: file.flush()
                        was_logging=True
                self.diagnostics=vars(sensor.diagnostics).copy()
        except Exception as exc: self.error=str(exc); self.ready.set()
        finally:
            if file:
                try: file.flush(); file.close()
                except Exception: pass
            self.log_open.clear(); self.log_closed.set(); self.capture_paused.set()

    def open_experiment_log(self,path):
        with self.lock:
            if self.error: raise RuntimeError(self.error)
            if self.want_file: raise RuntimeError('Leptrino experiment log is already open.')
            self.log_path=Path(path); self.want_file=True; self.close_file=False
            self.log_closed.clear()
        if not self.log_open.wait(3): raise TimeoutError('Leptrino CSV logger did not start')

    def start_log(self,path=None):
        with self.lock:
            if self.error: raise RuntimeError(self.error)
            if not self.want_file or not self.log_open.is_set(): raise RuntimeError('Open the experiment log before starting a chirp capture.')
            baseline=self.logged_count; self.logging=True; self.last_sample_pc_ns=time.perf_counter_ns()
        self.capture_paused.clear()
        deadline=time.monotonic()+5
        while time.monotonic()<deadline:
            if self.error:
                with self.lock: self.logging=False
                self.capture_paused.wait(2)
                raise RuntimeError(f'Leptrino acquisition stopped: {self.error}')
            with self.lock: count=self.logged_count
            if count>=baseline+2: return
            time.sleep(.05)
        with self.lock: self.logging=False
        self.capture_paused.wait(2)
        raise TimeoutError('Leptrino logger opened, but no samples were written in 5 seconds; check the sensor stream and COM port.')

    def stop_log(self):
        with self.lock: self.logging=False
        if not self.capture_paused.wait(2): raise TimeoutError('Leptrino logger did not pause between chirps')

    def close_experiment_log(self):
        self.stop_log()
        with self.lock: self.close_file=True
        if not self.log_closed.wait(5): raise TimeoutError('Leptrino CSV logger did not close')

    def tare(self):
        with self.lock:
            if len(self.history)<max(30,round(.25*LEPTRINO_FS)): raise RuntimeError('Leptrino has not collected enough samples to tare.')
            values=list(self.history)[-min(len(self.history),round(.5*LEPTRINO_FS)):]
            self.tare_offset=tuple(statistics.mean(row[i+1] for row in values) for i in range(6))
            return self.tare_offset

    def snapshot(self):
        with self.lock: return list(self.history), self.rate, self.count, self.tare_offset, self.logging, self.logged_count, self.last_sample_pc_ns

    def close(self):
        self.stop_event.set(); self.thread.join(timeout=5)


class Experiment:
    def __init__(self, teensy_port=TEENSY_PORT, leptrino_port=LEPTRINO_PORT, output_dir=DATA_DIR):
        self.teensy_port=teensy_port; self.leptrino_port=leptrino_port; self.output_dir=Path(output_dir)
        self.motor_select='unknown'
        self.communication_online=None
        self.ser=None; self.reader=None; self.reader_thread=None; self.rx_queue=deque(); self.rx_cv=threading.Condition()
        self.write_lock=threading.Lock(); self.data_lock=threading.Lock(); self.lep=None
        self.folder=None; self.output_csv=None; self.completed=False; self.active=False; self.done_chirps=0
        self.pre_trials=[]; self.pre_stats={}; self.post_trials=[]; self.post_stats={}; self.teensy_spool=None
        self.lep_spool=None; self.teensy_file=None; self.teensy_writer=None; self.info={}; self.error=None

    def connect(self):
        import serial
        if self.ser is None:
            self.ser=serial.Serial(self.teensy_port,115200,timeout=.25,write_timeout=3,dsrdtr=False,rtscts=False)
            self.ser.dtr=False; self.ser.rts=False; time.sleep(1.5); self.ser.reset_input_buffer()
            self.reader_thread=threading.Thread(target=self._read_teensy,name='Teensy serial reader',daemon=True)
            self.reader_thread.start()
            # STATUS is a request/response handshake even when READY was printed before USB opened.
            status=self._send('STATUS','STATUS,',5).split(',')
            state={status[i]:status[i+1] for i in range(1,len(status)-1,2)}
            self.motor_select=state.get('MOTOR','unknown')
            self.communication_online=state.get('COMM') == '1'
        if self.lep is None:
            self.lep=LepAcquisition(self.leptrino_port)
            if not self.lep.ready.wait(8): raise TimeoutError('Leptrino connection timed out')
            if self.lep.error: raise RuntimeError(self.lep.error)
        return f'Teensy {self.teensy_port}; Leptrino {self.leptrino_port}'

    def _read_teensy(self):
        while self.ser and self.ser.is_open:
            try: line=self.ser.readline().decode('ascii','replace').strip()
            except Exception as exc: self.error=str(exc); break
            if not line: continue
            if line.startswith('DATA,') and self.teensy_writer:
                p=line.split(',')
                if len(p)==8:
                    with self.data_lock:
                        self.teensy_writer.writerow(p[1:]);
                continue
            with self.rx_cv:
                self.rx_queue.append(line); self.rx_cv.notify_all()

    def _wait_line(self,predicate,timeout=8):
        deadline=time.monotonic()+timeout
        with self.rx_cv:
            while time.monotonic()<deadline:
                for i,line in enumerate(self.rx_queue):
                    if predicate(line):
                        self.rx_queue.remove(line)
                        return line
                    if line.startswith('ERROR,'): raise RuntimeError('Teensy: '+line)
                self.rx_cv.wait(min(.1,max(0,deadline-time.monotonic())))
        raise TimeoutError('Teensy response timed out')

    def _send(self,command,prefix,timeout=8):
        if self.ser is None: self.connect()
        with self.write_lock: self.ser.write((command+'\n').encode('ascii')); self.ser.flush()
        return self._wait_line(lambda s:s.startswith(prefix),timeout)

    def _send_sync(self):
        line=self._send('SYNC','SYNC,',3)
        return int(line.split(',')[1])

    def zero_calibration(self):
        if self.lep is None: self.connect()
        if self.active: raise RuntimeError('Cannot tare while experiment acquisition is active.')
        return self.lep.tare()

    def initiate_experiment(self):
        self.connect()
        if self.active: raise RuntimeError('An experiment is already active.')
        self.output_dir.mkdir(parents=True,exist_ok=True)
        self.folder=self.output_dir/datetime.now().strftime('%Y%m%d_%H%M%S_%f'); self.folder.mkdir()
        self.teensy_spool=self.folder/'.teensy_spool.csv'; self.lep_spool=self.folder/'.leptrino_spool.csv'
        self.teensy_file=self.teensy_spool.open('w',newline='',encoding='utf-8',buffering=1024*1024)
        self.teensy_writer=csv.writer(self.teensy_file)
        self.teensy_writer.writerow(('timestamp_us','chirp_index','phase','position_rad','speed_rad_s','input_torque_nm','ak_output_torque_estimate_nm'))
        try:
            self.lep.open_experiment_log(self.lep_spool)
            self.pre_trials,self.pre_stats=sync_trials(self._send_sync)
            response=self._send('INIT','EXPERIMENT_ACCEPTED')
        except Exception:
            try: self.lep.close_experiment_log()
            except Exception: pass
            with self.data_lock:
                if self.teensy_file and not self.teensy_file.closed: self.teensy_file.close()
                self.teensy_file=None; self.teensy_writer=None
            if self.teensy_spool: self.teensy_spool.unlink(missing_ok=True)
            if self.lep_spool: self.lep_spool.unlink(missing_ok=True)
            raise
        self.active=True; self.completed=False; self.done_chirps=0
        self.info={'experiment_datetime':datetime.now().astimezone().isoformat(),
                   'firmware':'AK80_Leptrino_Chirp_Sync','teensy_port':self.teensy_port,'leptrino_port':self.leptrino_port,
                   'pc_clock':'time.perf_counter_ns','sync_method':'minimum RTT midpoint, pre/post affine drift correction',
                   'teensy_clock':'micros() uint32 rollover-unwrapped','sensor_clock_note':'Leptrino samples aligned by host receive timestamp and sample-index linear fit; USB/internal sensor latency is not measured.',
                   'leptrino_logging_policy':'sensor read continuously; CSV rows written only while a chirp capture window is active',
                   'conditions':{**CONDITIONS,'motor_profile':self.motor_select},'leptrino_zero_offset':self.lep.snapshot()[3],
                   'sync_pre':self.pre_stats,'execution_result':'running'}
        return str(self.folder)

    def start_chirp(self):
        if not self.active: raise RuntimeError('Initiate Experiment first.')
        if self.done_chirps>=CHIRP_COUNT: raise RuntimeError('All 15 chirps are complete.')
        self.lep.start_log()
        try: self._send('START_CHIRP','CHIRP_ACCEPTED')
        except Exception:
            self.lep.stop_log(); raise
        return self.done_chirps+1

    def stop_chirp_capture(self):
        if self.lep: self.lep.stop_log()

    def abort(self):
        if self.active:
            self._send('ABORT','EXPERIMENT_ABORTED',timeout=3)
            if self.lep: self.lep.close_experiment_log()
            with self.data_lock:
                if self.teensy_file and not self.teensy_file.closed: self.teensy_file.close()
                self.teensy_file=None; self.teensy_writer=None
            if self.teensy_spool: self.teensy_spool.unlink(missing_ok=True)
            if self.lep_spool: self.lep_spool.unlink(missing_ok=True)
            self.active=False

    def poll_events(self):
        events=[]
        with self.rx_cv:
            pending=deque()
            while self.rx_queue:
                line=self.rx_queue.popleft()
                if line.startswith('CHIRP_DONE,'):
                    chirp=int(line.split(',')[1].split('/')[0])
                    if chirp != self.done_chirps+1:
                        events.append(('chirp_event_gap',(self.done_chirps+1,chirp)))
                    self.done_chirps=chirp; events.append(('chirp_done',self.done_chirps))
                elif line=='EXPERIMENT_DONE': events.append(('experiment_done',self.done_chirps))
                elif line.startswith('EXPERIMENT_ERROR,'): events.append(('experiment_error',line.split(',',1)[1]))
                elif line=='communication online':
                    self.communication_online=True; events.append(('communication_state',True))
                elif line=='communication offline':
                    self.communication_online=False; events.append(('communication_state',False))
                else: pending.append(line)
            self.rx_queue=pending
        return events

    def finish_experiment(self):
        if self.completed: return str(self.output_csv)
        self.lep.close_experiment_log()
        if self.lep.error: raise RuntimeError(f'Leptrino acquisition thread failed: {self.lep.error}')
        if self.lep.snapshot()[5] < 2:
            raise RuntimeError('Leptrino acquisition completed with fewer than two logged samples.')
        status=self._send('STATUS','STATUS,',3).split(',')
        state={status[i]:status[i+1] for i in range(1,len(status)-1,2)}
        if state.get('DONE') != str(CHIRP_COUNT) or state.get('ACTIVE') != '0':
            raise RuntimeError('Teensy does not report a completed 15-chirp experiment.')
        queue_overruns=int(state.get('QUEUE_OVERRUNS','-1'))
        if queue_overruns != 0:
            raise RuntimeError(f'Teensy sample queue reported {queue_overruns} overruns; acquisition cannot be marked complete.')
        self.info['teensy_sample_queue_overruns']=queue_overruns
        self.post_trials,self.post_stats=sync_trials(self._send_sync,anchor=self.pre_stats['representative_teensy_us'])
        with self.data_lock:
            self.teensy_file.flush(); self.teensy_file.close(); self.teensy_file=None; self.teensy_writer=None
        self.output_csv=self.folder/f'AK80_Leptrino_chirp_{self.folder.name}.csv'
        self.info.update({'sync_post':self.post_stats,'execution_result':'completed','chirps_completed':self.done_chirps})
        self._align_and_save()
        self.completed=True; self.active=False
        self.teensy_spool.unlink(missing_ok=True); self.lep_spool.unlink(missing_ok=True)
        return str(self.output_csv)

    def _align_and_save(self):
        pre=self.pre_stats; post=self.post_stats
        t0=int(pre['representative_teensy_us']); p0=int(pre['representative_pc_ns'])
        t1=int(post['representative_teensy_us']); p1=int(post['representative_pc_ns'])
        if t1<=t0: raise RuntimeError('Teensy synchronization anchors are not increasing.')
        slope=(p1-p0)/(t1-t0); drift_ppm=(slope/1000-1)*1e6
        n=0; sx=sy=sxx=sxy=0.0; lep_first_rx=lep_last_rx=None
        with self.lep_spool.open(newline='',encoding='utf-8-sig') as source:
            for r in csv.DictReader(source):
                x=int(r['sample_index'])/LEPTRINO_FS; y=int(r['time_pc_ns'])
                n+=1; sx+=x; sy+=y; sxx+=x*x; sxy+=x*y
                if lep_first_rx is None: lep_first_rx=y
                lep_last_rx=y
        if n<2: raise RuntimeError('Leptrino acquisition data has fewer than two samples.')
        denom=n*sxx-sx*sx
        if denom<=0: raise RuntimeError('Leptrino sample clock fit is degenerate.')
        lslope=(n*sxy-sx*sy)/denom; intercept=(sy-lslope*sx)/n

        def teensy_rows():
            previous=None; epoch=0
            with self.teensy_spool.open(newline='',encoding='utf-8-sig') as source:
                for row in csv.DictReader(source):
                    raw=int(row['timestamp_us'])&0xffffffff
                    if previous is None:
                        absolute=raw+max(0,round((t0-raw)/WRAP))*WRAP
                        epoch=absolute-raw
                    else:
                        if raw<previous and previous-raw>WRAP//2: epoch+=WRAP
                        absolute=epoch+raw
                    previous=raw
                    yield int(p0+slope*(absolute-t0)),row

        def lep_rows():
            with self.lep_spool.open(newline='',encoding='utf-8-sig') as source:
                for row in csv.DictReader(source):
                    x=int(row['sample_index'])/LEPTRINO_FS
                    yield int(intercept+lslope*x),row

        t_iter=iter(teensy_rows()); l_iter=iter(lep_rows())
        try: t_prev=next(t_iter); t_next=next(t_iter); l_first=next(l_iter)
        except StopIteration: raise RuntimeError('Acquisition data is empty or too short to synchronize.')
        common0=min(t_prev[0],l_first[0])
        lep_columns=list(lep.AXES)+[f'{axis}_tare' for axis in lep.AXES]
        output_fields=['time_common_s','chirp_index','phase','teensy_timestamp_us','teensy_position_rad','teensy_speed_rad_s',
                       'teensy_input_torque_nm','ak_output_torque_estimate_nm','leptrino_sample_index',*lep_columns]
        written=0; lep_rate=(n-1)*1e9/max(1,lep_last_rx-lep_first_rx)
        with self.output_csv.open('w',newline='',encoding='utf-8') as f:
            for key,value in self.info.items(): f.write('# '+key+','+json.dumps(value,ensure_ascii=False)+'\n')
            f.write('# clock_drift_ppm,'+f'{drift_ppm:.6f}'+'\n')
            f.write('# leptrino_receive_rate_hz,'+f'{lep_rate:.3f}'+'\n')
            f.write('# sync_note,"Leptrino USB/internal acquisition latency is not included in the PC timestamp estimate."\n')
            w=csv.DictWriter(f,fieldnames=output_fields); w.writeheader()
            def emit(target,lr):
                nonlocal written,t_prev,t_next
                while t_next[0]<target:
                    t_prev=t_next
                    try: t_next=next(t_iter)
                    except StopIteration: return
                gap=t_next[0]-t_prev[0]
                if target<t_prev[0] or gap<=0 or gap>3000: return
                a,b=t_prev[1],t_next[1]; fraction=(target-t_prev[0])/gap
                def interp(key): return float(a[key])*(1-fraction)+float(b[key])*fraction
                row={'time_common_s':f'{(target-common0)/1e9:.9f}','chirp_index':a['chirp_index'] if fraction<.5 else b['chirp_index'],
                     'phase':a['phase'] if fraction<.5 else b['phase'],'teensy_timestamp_us':a['timestamp_us'] if fraction<.5 else b['timestamp_us'],
                     'teensy_position_rad':f'{interp("position_rad"):.9f}','teensy_speed_rad_s':f'{interp("speed_rad_s"):.9f}',
                     'teensy_input_torque_nm':f'{interp("input_torque_nm"):.7f}',
                     'ak_output_torque_estimate_nm':f'{interp("ak_output_torque_estimate_nm"):.7f}',
                     'leptrino_sample_index':lr['sample_index']}
                row.update({axis:lr[axis] for axis in lep_columns})
                w.writerow(row); written+=1
            emit(*l_first)
            for item in l_iter: emit(*item)
        if written==0: raise RuntimeError('No synchronized rows could be written; check clock sync and sample gaps.')

    def close(self):
        if self.active:
            try: self.abort()
            except Exception: pass
        if self.lep: self.lep.close(); self.lep=None
        if self.ser:
            try: self.ser.close()
            except Exception: pass
            self.ser=None


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--teensy-port',default=TEENSY_PORT); p.add_argument('--leptrino-port',default=LEPTRINO_PORT)
    p.add_argument('--output-dir',type=Path,default=DATA_DIR); a=p.parse_args()
    ex=Experiment(a.teensy_port,a.leptrino_port,a.output_dir)
    try:
        print('Connected:',ex.connect())
        print('Use experiment_gui.py for manual 15-chirp acquisition.')
    finally: ex.close()

if __name__=='__main__': main()
