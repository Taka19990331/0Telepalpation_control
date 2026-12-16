"""Synchronized single-run AK80 internal MIT PD dither acquisition (Windows / Python 3)."""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import statistics
import subprocess
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
import leptrino_logger as lep
import convert_Dither_test_sd as dither_sd

TEENSY_PORT = 'COM4'
LEPTRINO_PORT = 'COM10'
TEENSY_FS = 2000.0
LEPTRINO_FS = 1200.0
SYNC_TRIALS = 100
DITHER_COUNT = 1
SYNC_FIELDS = ('trial_index', 't0_ns', 't1_ns', 'teensy_us', 'teensy_us_unwrapped',
               'rtt_ns', 'pc_mid_ns', 'sync_response_pc_ns')
DATA_DIR = ROOT / 'data'
WRAP = 1 << 32
POSITION_LSB_RAD=25/65535
DEFAULT_SETTINGS={'waveform':'SQUARE','amplitude_steps':8,'frequency_hz':2.0,'gain_mode':'POLE',
                  'natural_frequency_hz':5.0,'zeta':0.9,'kp':0.0,'kd':0.0,'duration_s':20.0}

def calculated_gains(fn,zeta):
    wn=2*math.pi*fn
    return .0116806*wn*wn,2*zeta*.0116806*wn-.0222278

def validate_settings(settings):
    c={**DEFAULT_SETTINGS,**settings}
    for key in ('amplitude_steps','frequency_hz','natural_frequency_hz','zeta','duration_s','kp','kd'):
        if not math.isfinite(float(c[key])): raise ValueError(f'{key} must be finite')
    if c['waveform'] not in ('SQUARE','SINE') or c['gain_mode'] not in ('POLE','DIRECT'): raise ValueError('Invalid waveform/gain mode')
    if not 1<=c['amplitude_steps']<=32767 or c['amplitude_steps']!=int(c['amplitude_steps']): raise ValueError('Invalid integer amplitude')
    if c['frequency_hz']<=0 or not .5<=1000/c['frequency_hz']<2147483647.5: raise ValueError('Invalid dither frequency')
    if c['natural_frequency_hz']<=0 or c['zeta']<=0: raise ValueError('Invalid pole parameters')
    if c['gain_mode']=='POLE': c['kp'],c['kd']=calculated_gains(c['natural_frequency_hz'],c['zeta'])
    if not 0<=c['kp']<=500 or not 0<=c['kd']<=5: raise ValueError('Gains outside MIT range')
    ticks=c['duration_s']*2000
    if not 1<=ticks<=0xffffffff or abs(ticks-round(ticks))>1e-6: raise ValueError('Duration must contain integer 500 us ticks')
    c['expected_samples']=round(ticks);c['period_ticks']=2*math.floor(1000/c['frequency_hz']+.5)
    c['actual_frequency_hz']=2000/c['period_ticks']
    c['kp_raw']=int(c['kp']*4095/500);c['kd_raw']=int(c['kd']*4095/5)
    c['kp_actual']=c['kp_raw']*500/4095;c['kd_actual']=c['kd_raw']*5/4095
    c['amplitude_rad']=c['amplitude_steps']*POSITION_LSB_RAD
    c['amplitude_deg']=math.degrees(c['amplitude_rad'])
    c['backlash_utilization_percent']=2*c['amplitude_deg']/.38*100
    return c



def sync_trials(send_sync, count=SYNC_TRIALS, anchor=None, on_trial=None):
    rows=[]; previous=None; epoch=0
    for i in range(count):
        t0=time.perf_counter_ns(); response=send_sync(); t1=time.perf_counter_ns()
        raw, response_pc_ns = response if isinstance(response, tuple) else (response, None)
        raw &= 0xffffffff
        if previous is None and anchor is not None: epoch=max(0, round((anchor-raw)/WRAP)*WRAP)
        if previous is not None and raw < previous and previous-raw > WRAP//2: epoch += WRAP
        unwrapped=epoch+raw; previous=raw
        row={'trial_index':i,'t0_ns':t0,'t1_ns':t1,'teensy_us':raw,
             'teensy_us_unwrapped':unwrapped,'rtt_ns':t1-t0,'pc_mid_ns':(t0+t1)//2,
             'sync_response_pc_ns':response_pc_ns}
        rows.append(row)
        if on_trial: on_trial(row)
    best=min(rows,key=lambda r:r['rtt_ns'])
    return rows, {'rtt_min_ns':min(r['rtt_ns'] for r in rows),
                  'rtt_mean_ns':statistics.mean(r['rtt_ns'] for r in rows),
                  'rtt_median_ns':statistics.median(r['rtt_ns'] for r in rows),
                  'best_rtt_ns':best['rtt_ns'], 'representative_teensy_us':best['teensy_us_unwrapped'],
                  'representative_pc_ns':best['pc_mid_ns'], 'uncertainty_estimate_ns':best['rtt_ns']/2}


def write_sync_trials(folder, label, rows):
    path=Path(folder)/f'sync_{label}.csv'
    with path.open('w',newline='',encoding='utf-8') as f:
        writer=csv.DictWriter(f,fieldnames=SYNC_FIELDS); writer.writeheader()
        writer.writerows(rows)
    return path


def read_sync_trials(folder, label):
    with (Path(folder)/f'sync_{label}.csv').open(newline='',encoding='utf-8-sig') as f:
        return [{k:(int(v) if v not in ('',None) else None) for k,v in row.items()}
                for row in csv.DictReader(f)]


def sync_stats(rows):
    if not rows: raise RuntimeError('Synchronization trial CSV is empty.')
    best=min(rows,key=lambda row:row['rtt_ns'])
    return {'rtt_min_ns':min(r['rtt_ns'] for r in rows),
            'rtt_mean_ns':statistics.mean(r['rtt_ns'] for r in rows),
            'rtt_median_ns':statistics.median(r['rtt_ns'] for r in rows),
            'best_rtt_ns':best['rtt_ns'],
            'representative_teensy_us':best['teensy_us_unwrapped'],
            'representative_pc_ns':best['pc_mid_ns'],
            'uncertainty_estimate_ns':best['rtt_ns']/2}


def write_json_atomic(path, data):
    path=Path(path); temp=path.with_suffix(path.suffix+'.tmp')
    with temp.open('w',encoding='utf-8') as f:
        json.dump(data,f,ensure_ascii=False,indent=2); f.write('\n')
    os.replace(temp,path)


class OnlineStats:
    def __init__(self): self.n=0; self.mean=0.0; self.m2=0.0; self.minimum=None; self.maximum=None
    def add(self,value):
        value=float(value); self.n+=1; delta=value-self.mean; self.mean+=delta/self.n
        self.m2+=delta*(value-self.mean)
        self.minimum=value if self.minimum is None else min(self.minimum,value)
        self.maximum=value if self.maximum is None else max(self.maximum,value)
    def summary(self):
        return {'count':self.n,'mean':self.mean if self.n else None,
                'std':math.sqrt(self.m2/(self.n-1)) if self.n>1 else None,
                'min':self.minimum,'max':self.maximum}


def _relative_linear_fit(folder, first_sync, last_sync):
    slope=(last_sync['representative_pc_ns']-first_sync['representative_pc_ns'])/(
        last_sync['representative_teensy_us']-first_sync['representative_teensy_us'])
    drift_ppm=(slope/1000.0-1.0)*1e6
    n=0; x0=y0=None; sx=sy=sxx=sxy=0.0
    lep_batch_interval=OnlineStats(); batch_size=OnlineStats()
    previous_read_end=None; previous_batch=None; previous_batch_end=None; batch_bytes=None
    lep_errors={}
    with (Path(folder)/'leptrino_raw.csv').open(newline='',encoding='utf-8-sig') as f:
        for row in csv.DictReader(f):
            x=int(row['sample_index']); y=int(row['time_pc_ns'])
            if x0 is None: x0=x; y0=y
            dx=float(x-x0); dy=float(y-y0)
            n+=1; sx+=dx; sy+=dy; sxx+=dx*dx; sxy+=dx*dy
            read_end=int(row['pc_read_end_ns'])
            if previous_read_end is not None: lep_errors.setdefault('pc_read_end_sample_interval_ns',OnlineStats()).add(read_end-previous_read_end)
            previous_read_end=read_end
            batch_id=int(row['read_batch_id']); current_bytes=int(row['read_batch_bytes'])
            if previous_batch is None:
                previous_batch=batch_id; batch_bytes=current_bytes; previous_batch_end=read_end
            elif batch_id==previous_batch:
                pass
            else:
                batch_size.add(batch_bytes)
                if previous_batch_end is not None:
                    # Each batch timestamp is shared by all its completed frames.
                    lep_batch_interval.add(read_end-previous_batch_end)
                previous_batch_end=read_end
                previous_batch=batch_id; batch_bytes=current_bytes
        if previous_batch is not None: batch_size.add(batch_bytes)
    if n<2: raise RuntimeError('Leptrino raw log has fewer than two samples.')
    denom=n*sxx-sx*sx
    if denom<=0: raise RuntimeError('Leptrino relative sample-clock regression is degenerate.')
    slope_l=(n*sxy-sx*sy)/denom
    intercept_l=y0-slope_l*x0
    if slope_l<=0: raise RuntimeError('Leptrino sample-clock regression has a nonpositive slope.')
    return {'teensy_a_ns_per_us':slope,'teensy_b_ns':first_sync['representative_pc_ns']-slope*first_sync['representative_teensy_us'],
            'teensy_anchor_us':first_sync['representative_teensy_us'],'teensy_anchor_pc_ns':first_sync['representative_pc_ns'],
            'teensy_post_anchor_us':last_sync['representative_teensy_us'],'teensy_post_anchor_pc_ns':last_sync['representative_pc_ns'],
            'teensy_drift_ppm':drift_ppm,'leptrino_a_ns_per_sample':slope_l,
            'leptrino_b_ns':intercept_l,'leptrino_reference_sample_index':x0,
            'leptrino_reference_pc_ns':y0,'leptrino_estimated_sampling_frequency_hz':1e9/slope_l,
            'leptrino_sampling_drift_from_nominal_ppm':(1e9/slope_l/LEPTRINO_FS-1.0)*1e6,
            'leptrino_fit_sample_count':n,'leptrino_batch_size_bytes':batch_size.summary(),
            'leptrino_pc_read_end_sample_interval_ns':lep_errors.get('pc_read_end_sample_interval_ns',OnlineStats()).summary(),
            'leptrino_pc_read_end_batch_interval_ns':lep_batch_interval.summary()}


def _iter_unwrapped_teensy(path, anchor_us, anchor_pc_ns, teensy_slope, diagnostics, expected_samples):
    previous_raw=None; epoch=0; previous_index=None; previous_timestamp=None
    index_missing=0; received=0; in_range_unique=0; duplicate_indices=0
    control_period=OnlineStats(); observed_record_interval=OnlineStats()
    feedback_age=OnlineStats(); feedback_update_interval=OnlineStats()
    feedback_reuse=0; feedback_sequence_gaps=0; previous_feedback_sequence=None; previous_feedback_rx=None
    pc_arrival_residual=OnlineStats()
    with Path(path).open(newline='',encoding='utf-8-sig') as f:
        for row in csv.DictReader(f):
            raw=int(row['timestamp_us'])&0xffffffff
            if previous_raw is None:
                epoch=max(0,round((anchor_us-raw)/WRAP))*WRAP
            elif raw<previous_raw and previous_raw-raw>WRAP//2:
                epoch+=WRAP
            absolute_us=epoch+raw; previous_raw=raw
            index=int(row['sample_index']); received+=1
            if 0<=index<expected_samples and index!=previous_index: in_range_unique+=1
            if previous_index is None:
                if index>0: index_missing+=index
            elif index>previous_index+1:
                index_missing+=index-previous_index-1
            elif index==previous_index:
                duplicate_indices+=1
            if previous_timestamp is not None:
                dt=absolute_us-previous_timestamp
                index_delta=index-previous_index
                if dt>=0 and index_delta>0:
                    control_period.add(dt/index_delta)
                    observed_record_interval.add(dt)
            previous_index=index; previous_timestamp=absolute_us
            age=int(row['feedback_age_us']); feedback_age.add(age)
            sequence=int(row['feedback_sequence'])&0xffffffff
            feedback_rx=int(row['feedback_rx_timestamp_us'])&0xffffffff
            if previous_feedback_sequence is not None:
                seq_delta=(sequence-previous_feedback_sequence)&0xffffffff
                if seq_delta==0: feedback_reuse+=1
                else:
                    if seq_delta>1 and seq_delta<WRAP//2: feedback_sequence_gaps+=seq_delta-1
                    rx_delta=(feedback_rx-previous_feedback_rx)&0xffffffff
                    if rx_delta<WRAP//2: feedback_update_interval.add(rx_delta)
            previous_feedback_sequence=sequence; previous_feedback_rx=feedback_rx
            mapped_pc=int(anchor_pc_ns+teensy_slope*(absolute_us-anchor_us))
            receive_text=row.get('pc_receive_timestamp_ns','')
            if receive_text: pc_arrival_residual.add(int(receive_text)-mapped_pc)
            yield mapped_pc,row,absolute_us
    if previous_index is not None and previous_index<expected_samples-1:
        index_missing+=expected_samples-1-previous_index
    diagnostics.update({
        'teensy_expected_sample_count':expected_samples,'teensy_actual_received_sample_count':received,
        'teensy_unique_indices_in_expected_range':in_range_unique,
        'teensy_sample_index_missing_count':max(index_missing,expected_samples-in_range_unique),
        'teensy_duplicate_sample_index_count':duplicate_indices,
        'teensy_invalid_data_row_count':0,
        'teensy_control_period_us':control_period.summary(),
        'teensy_observed_record_interval_us':observed_record_interval.summary(),
        'teensy_pc_receive_minus_affine_sample_time_ns':pc_arrival_residual.summary(),
        'ak_feedback_update_interval_us':feedback_update_interval.summary(),
        'ak_feedback_sequence_gap_count':feedback_sequence_gaps,
        'ak_feedback_same_sequence_reuse_count':feedback_reuse,
        'ak_feedback_age_us':feedback_age.summary()})


def resynchronize_folder(folder):
    """Rebuild synchronized output using only files already saved in a run folder."""
    folder=Path(folder)
    info_path=folder/'sync_info.json'
    with info_path.open(encoding='utf-8-sig') as f: info=json.load(f)
    expected_samples=int(info['expected_teensy_sample_count'])
    pre_rows=read_sync_trials(folder,'pre'); post_rows=read_sync_trials(folder,'post')
    pre_stats=sync_stats(pre_rows); post_stats=sync_stats(post_rows)
    transform=_relative_linear_fit(folder,pre_stats,post_stats)
    anchor_us=pre_stats['representative_teensy_us']; anchor_pc_ns=pre_stats['representative_pc_ns']
    teensy_slope=transform['teensy_a_ns_per_us']
    lep_slope=transform['leptrino_a_ns_per_sample']; lep_x0=transform['leptrino_reference_sample_index']
    lep_y0=transform['leptrino_reference_pc_ns']
    output_csv=folder/info.get('synchronized_csv_filename',f'AK80_Leptrino_Dither_test_{folder.name}.csv')
    diagnostic_path=folder/'sync_diagnostics.csv'
    diag_fields=('record_type','leptrino_sample_index','target_pc_timestamp_ns','reason','teensy_interval_ns','detail')
    exclusion_count=0; written=0; first_teensy_pc=None; first_lep_pc=None
    lep_residual=OnlineStats(); lep_pc_sample_interval=OnlineStats(); lep_batch_interval=OnlineStats()
    lep_previous_parse=None; lep_previous_batch=None; lep_previous_batch_end=None
    lep_batch_sizes=OnlineStats()
    axes=list(lep.AXES); lep_cols=axes+[f'{axis}_tare' for axis in axes]
    base_fields=['time_common_s','cycle_index','dither_phase','teensy_timestamp_us','teensy_position_rad','teensy_speed_rad_s',
                 'teensy_tau_cmd_est_nm','ak_output_torque_estimate_nm','leptrino_sample_index',*lep_cols]
    extra_fields=['teensy_sample_index','teensy_pc_receive_timestamp_ns','teensy_feedback_rx_timestamp_us',
                  'teensy_feedback_sequence','teensy_feedback_age_us','leptrino_time_sensor_s','leptrino_time_pc_s',
                  'leptrino_time_pc_ns','leptrino_pc_read_start_ns','leptrino_pc_read_end_ns',
                  'leptrino_pc_parse_timestamp_ns','leptrino_read_batch_id','leptrino_read_batch_bytes',
                  'leptrino_frame_index_in_batch']
    with (folder/'leptrino_raw.csv').open(newline='',encoding='utf-8-sig') as lep_source:
        lep_reader=iter(csv.DictReader(lep_source))
        try: first_l_row=next(lep_reader)
        except StopIteration: raise RuntimeError('Leptrino raw log is empty.')
        first_lep_pc=int(lep_y0+lep_slope*(int(first_l_row['sample_index'])-lep_x0))
        teensy_diag={}
        t_iter=iter(_iter_unwrapped_teensy(folder/'teensy_raw.csv',anchor_us,anchor_pc_ns,teensy_slope,teensy_diag,expected_samples))
        try: t_prev=next(t_iter); t_next=next(t_iter)
        except StopIteration: raise RuntimeError('Teensy raw log has fewer than two samples.')
        first_teensy_pc=t_prev[0]
        common0=min(first_teensy_pc,first_lep_pc)
        lep_source.seek(0); lep_reader=iter(csv.DictReader(lep_source))
        with diagnostic_path.open('w',newline='',encoding='utf-8') as df, output_csv.open('w',newline='',encoding='utf-8') as out:
            dw=csv.DictWriter(df,fieldnames=diag_fields); dw.writeheader()
            for key,value in info.items(): out.write('# '+key+','+json.dumps(value,ensure_ascii=False)+'\n')
            out.write('# clock_drift_ppm,'+f'{transform["teensy_drift_ppm"]:.6f}'+'\n')
            out.write('# leptrino_estimated_sampling_frequency_hz,'+f'{transform["leptrino_estimated_sampling_frequency_hz"]:.6f}'+'\n')
            out.write('# sync_note,"USB and sensor internal latency are not estimated or corrected."\n')
            writer=csv.DictWriter(out,fieldnames=base_fields+extra_fields); writer.writeheader()
            for lr in lep_reader:
                index=int(lr['sample_index']); target=int(lep_y0+lep_slope*(index-lep_x0))
                parse_ns=int(lr['time_pc_ns']); lep_residual.add(parse_ns-target)
                if lep_previous_parse is not None: lep_pc_sample_interval.add(parse_ns-lep_previous_parse)
                lep_previous_parse=parse_ns
                bid=int(lr['read_batch_id']); bend=int(lr['pc_read_end_ns']); bsize=int(lr['read_batch_bytes'])
                if bid!=lep_previous_batch:
                    lep_batch_sizes.add(bsize)
                    if lep_previous_batch_end is not None: lep_batch_interval.add(bend-lep_previous_batch_end)
                    lep_previous_batch_end=bend
                    lep_previous_batch=bid
                while t_next is not None and t_next[0]<target:
                    t_prev=t_next
                    try: t_next=next(t_iter)
                    except StopIteration: t_next=None; break
                reason=''; gap=None
                if t_next is None: reason='after_last_teensy_sample'
                else:
                    gap=t_next[0]-t_prev[0]
                    if target<t_prev[0]: reason='before_first_teensy_sample'
                    elif gap<=0: reason='nonpositive_teensy_interval'
                    elif gap>3_000_000: reason='teensy_interval_exceeds_3ms'
                if reason:
                    exclusion_count+=1
                    dw.writerow({'record_type':'excluded_leptrino_sample','leptrino_sample_index':index,
                        'target_pc_timestamp_ns':target,'reason':reason,'teensy_interval_ns':gap or '',
                        'detail':'No forced interpolation was applied.'})
                    continue
                a,b=t_prev[1],t_next[1]; fraction=(target-t_prev[0])/gap
                def interp(key): return float(a[key])*(1-fraction)+float(b[key])*fraction
                near=a if fraction<.5 else b
                row={'time_common_s':f'{(target-common0)/1e9:.9f}',
                     'cycle_index':near['cycle_index'],'dither_phase':near['dither_phase'],'teensy_timestamp_us':near['timestamp_us'],
                     'teensy_position_rad':f'{interp("position_rad"):.9f}','teensy_speed_rad_s':f'{interp("speed_rad_s"):.9f}',
                     'teensy_tau_cmd_est_nm':f'{interp("tau_cmd_est_nm"):.7f}',
                     'ak_output_torque_estimate_nm':f'{interp("ak_output_torque_estimate_nm"):.7f}',
                     'leptrino_sample_index':index}
                row.update({col:lr[col] for col in lep_cols})
                row.update({'teensy_sample_index':near['sample_index'],
                    'teensy_pc_receive_timestamp_ns':near['pc_receive_timestamp_ns'],
                    'teensy_feedback_rx_timestamp_us':near['feedback_rx_timestamp_us'],
                    'teensy_feedback_sequence':near['feedback_sequence'],'teensy_feedback_age_us':near['feedback_age_us'],
                    'leptrino_time_sensor_s':lr['time_sensor_s'],'leptrino_time_pc_s':lr['time_pc_s'],
                    'leptrino_time_pc_ns':lr['time_pc_ns'],'leptrino_pc_read_start_ns':lr['pc_read_start_ns'],
                    'leptrino_pc_read_end_ns':lr['pc_read_end_ns'],'leptrino_pc_parse_timestamp_ns':lr['pc_parse_timestamp_ns'],
                    'leptrino_read_batch_id':lr['read_batch_id'],'leptrino_read_batch_bytes':lr['read_batch_bytes'],
                    'leptrino_frame_index_in_batch':lr['frame_index_in_batch']})
                writer.writerow(row); written+=1
    if written==0: raise RuntimeError('No synchronized rows could be written; check the raw logs and sync anchors.')
    # Drain Teensy generator so its streamed diagnostics are finalized.
    if t_next is not None:
        for _ in t_iter: pass
    diag={'synchronized_rows_written':written,'leptrino_samples_excluded':exclusion_count,
          **teensy_diag,'teensy_invalid_data_row_count':int(info.get('invalid_teensy_data_rows',0)),
          'teensy_sample_queue_overruns':info.get('teensy_sample_queue_overruns'),
          'leptrino_valid_samples_logged':transform['leptrino_fit_sample_count'],
          'leptrino_regression_residual_ns':lep_residual.summary(),
          'leptrino_pc_parse_sample_interval_ns':lep_pc_sample_interval.summary(),
          'leptrino_pc_read_end_batch_interval_ns':lep_batch_interval.summary(),
          'leptrino_read_batch_size_bytes':lep_batch_sizes.summary(),
          'leptrino_error_counters_start':info.get('leptrino_diagnostics_start',{}),
          'leptrino_error_counters_end':info.get('leptrino_diagnostics_end',{}),
          'leptrino_error_counter_delta':{k:int(info.get('leptrino_diagnostics_end',{}).get(k,0))-int(info.get('leptrino_diagnostics_start',{}).get(k,0))
             for k in ('valid_frames','bcc_errors','length_errors','framing_errors','rejected_samples')},
          'sync_exclusion_policy':'Rows with no bracket or a Teensy interval >3 ms are excluded and listed in sync_diagnostics.csv.'}
    info.update({'sync_pre':pre_stats,'sync_post':post_stats,'sync_transform':transform,
                 'diagnostics':diag,'synchronized_csv_filename':output_csv.name,
                 'last_resynchronization_pc_timestamp_ns':time.perf_counter_ns()})
    write_json_atomic(info_path,info)
    return info


# Reuse the established sensor acquisition and framing implementation.
from experiment_MIT_test import LepAcquisition


class Experiment:
    def __init__(self, teensy_port=TEENSY_PORT, leptrino_port=LEPTRINO_PORT, output_dir=DATA_DIR):
        self.teensy_port=teensy_port; self.leptrino_port=leptrino_port; self.output_dir=Path(output_dir)
        self.motor_select='unknown'
        self.communication_online=None
        self.ser=None; self.reader=None; self.reader_thread=None; self.rx_queue=deque(); self.rx_cv=threading.Condition()
        self.write_lock=threading.Lock(); self.data_lock=threading.Lock(); self.lep=None
        self.folder=None; self.output_csv=None; self.completed=False; self.active=False; self.done_runs=0
        self.pre_trials=[]; self.pre_stats={}; self.post_trials=[]; self.post_stats={}
        self.teensy_raw_path=None; self.lep_raw_path=None; self.sync_info_path=None
        self.teensy_file=None; self.teensy_writer=None; self.info={}; self.error=None
        self.teensy_received_samples=0; self.invalid_teensy_data_rows=0
        self.last_teensy_data_rx_ns=None
        self.sync_response_pc_ns={}; self.lep_diagnostics_start={}; self.lep_diagnostics_end={}
        self.communication_state_events=[]; self.teensy_diagnostic_messages=[]
        self.run_started_ns=None
        self.settings=validate_settings(DEFAULT_SETTINGS)
        self.accepted_log=None; self.dither_diagnostics={}
        self.request_lock=threading.Lock()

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
            if state.get('FIRMWARE')!='AK80_Leptrino_Dither_test' or state.get('SCHEMA')!='DITHER1' or state.get('ID')!='2':
                self._disconnect_teensy(); raise RuntimeError('Wrong Teensy firmware/schema/motor')
            self.motor_select=state.get('MOTOR','unknown')
            self.communication_online=state.get('COMM') == '1'
        if self.lep is None:
            self.lep=LepAcquisition(self.leptrino_port)
            if not self.lep.ready.wait(8): raise TimeoutError('Leptrino connection timed out')
            if self.lep.error: raise RuntimeError(self.lep.error)
        return f'Teensy {self.teensy_port}; Leptrino {self.leptrino_port}'

    def _read_teensy(self):
        while self.ser and self.ser.is_open:
            try:
                raw_line=self.ser.readline()
                pc_receive_timestamp_ns=time.perf_counter_ns()
                line=raw_line.decode('ascii','replace').strip()
            except Exception as exc: self.error=str(exc); break
            if not line: continue
            with self.rx_cv:
                if line.startswith('DIAG,'):
                    parts=line.split(','); self.dither_diagnostics={parts[i]:parts[i+1] for i in range(1,len(parts)-1,2)}
                if line.startswith('SYNC,'):
                    try: self.sync_response_pc_ns[int(line.split(',')[1])&0xffffffff]=pc_receive_timestamp_ns
                    except (ValueError,IndexError): pass
                if line in ('communication online','communication offline'):
                    self.communication_state_events.append({'pc_receive_timestamp_ns':pc_receive_timestamp_ns,'state':line})
                elif line.startswith(('DITHER_RESULT,','TX_FAIL_POINT,','TX_FAIL_DETAIL,','CAN_ERROR_','RX_SEEN,','STOP_UNCONFIRMED')):
                    self.teensy_diagnostic_messages.append({'pc_receive_timestamp_ns':pc_receive_timestamp_ns,'message':line})
                self.rx_queue.append(line); self.rx_cv.notify_all()

    def _wait_line(self,predicate,timeout=8):
        deadline=time.monotonic()+timeout
        with self.rx_cv:
            while time.monotonic()<deadline:
                for i,line in enumerate(self.rx_queue):
                    if predicate(line):
                        self.rx_queue.remove(line)
                        return line
                    if line.startswith('ERROR,'):
                        self.rx_queue.remove(line);raise RuntimeError('Teensy: '+line)
                self.rx_cv.wait(min(.1,max(0,deadline-time.monotonic())))
        raise TimeoutError('Teensy response timed out')

    def _send(self,command,prefix,timeout=8):
        if self.ser is None: self.connect()
        with self.request_lock:
            # Discard stale responses of this type before sending a new request.
            with self.rx_cv:
                self.rx_queue=deque(s for s in self.rx_queue if not s.startswith(prefix))
            with self.write_lock: self.ser.write((command+'\n').encode('ascii')); self.ser.flush()
            return self._wait_line(lambda s:s.startswith(prefix),timeout)

    def _send_sync(self):
        line=self._send('SYNC','SYNC,',3)
        raw=int(line.split(',')[1])&0xffffffff
        with self.rx_cv: receive_ns=self.sync_response_pc_ns.pop(raw,None)
        return raw,receive_ns

    def zero_calibration(self):
        if self.lep is None: self.connect()
        if self.active: raise RuntimeError('Cannot tare while experiment acquisition is active.')
        return self.lep.tare()

    def configure(self,settings):
        if self.active: raise RuntimeError('Cannot configure while running')
        c=validate_settings(settings)
        self._send('MODE ACQUISITION','OK')
        for cmd in (f"AMP {int(c['amplitude_steps'])}",f"FREQ {c['frequency_hz']:.15g}",
                    f"WAVE {c['waveform']}",f"DURATION {c['duration_s']:.15g}"):
            self._send(cmd,'OK')
        if c['gain_mode']=='POLE':
            self._send(f"POLE {c['natural_frequency_hz']:.15g} {c['zeta']:.15g}",'OK')
        else:
            self._send(f"KP {c['kp']:.15g}",'OK'); self._send(f"KD {c['kd']:.15g}",'OK')
        self._send('DELAY 5','OK')
        state=self.status()
        expected={'MODE':'ACQUISITION','AMP':c['amplitude_steps'],'FREQ':c['frequency_hz'],
                  'WAVE':c['waveform'],'DURATION':c['duration_s'],'GAIN_MODE':c['gain_mode'],
                  'KP':c['kp'],'KD':c['kd'],'KP_RAW':c['kp_raw'],'KD_RAW':c['kd_raw'],
                  'ACTUAL_FREQ':c['actual_frequency_hz'],'PERIOD_TICKS':c['period_ticks']}
        if c['gain_mode']=='POLE': expected.update(FN=c['natural_frequency_hz'],ZETA=c['zeta'])
        else:
            c['natural_frequency_hz']=float(state['FN']);c['zeta']=float(state['ZETA'])
        for key,value in expected.items():
            actual=state.get(key)
            if isinstance(value,str): ok=actual==value
            else:
                try: ok=math.isclose(float(actual),value,rel_tol=1e-8,abs_tol=1e-8)
                except (ValueError,TypeError): ok=False
            if not ok: raise RuntimeError(f'Teensy rejected/mismatched {key}: requested {value}, accepted {actual}')
        self.settings=c
        return state

    def status(self):
        parts=self._send('STATUS','STATUS,',3).split(',')
        return {parts[i]:parts[i+1] for i in range(1,len(parts)-1,2)}

    def initiate_experiment(self):
        self.connect()
        accepted=self.configure(self.settings)
        expected_samples=self.settings["expected_samples"]
        if self.active: raise RuntimeError('An experiment is already active.')
        self.output_dir.mkdir(parents=True,exist_ok=True)
        self.folder=self.output_dir/datetime.now().strftime('%Y%m%d_%H%M%S_%f'); self.folder.mkdir()
        self.teensy_raw_path=self.folder/'teensy_raw.csv'; self.lep_raw_path=self.folder/'leptrino_raw.csv'
        self.sync_info_path=self.folder/'sync_info.json'
        self.output_csv=self.folder/f'AK80_Leptrino_Dither_test_{self.folder.name}.csv'
        self.info={'experiment_datetime':datetime.now().astimezone().isoformat(),
                   'firmware':'AK80_Leptrino_Dither_test','teensy_port':self.teensy_port,'leptrino_port':self.leptrino_port,
                   'pc_clock':'time.perf_counter_ns','sync_method':'minimum RTT midpoint, pre/post affine drift correction',
                   'teensy_clock':'micros() uint32 rollover-unwrapped',
                   'teensy_feedback_timestamp_definition':'feedback_rx_timestamp_us is captured by the existing CAN receive polling handler, not a hardware receive timestamp.',
                   'teensy_pc_receive_timestamp_definition':'Not recorded for Teensy samples; Dither_test records locally to SD. The CSV column is empty. The Teensy acquisition clock is mapped to PC time using pre/post SYNC affine correction.',
                   'leptrino_timestamp_definition':'time_pc_ns and pc_parse_timestamp_ns are parser completion times; pc_read_end_ns is shared by frames completed in the same serial read batch.',
                   'leptrino_sample_index_definition':'PC-side sequential index of valid received and parsed measurement samples; missing device samples cannot be inferred from it.',
                   'conditions':{**self.settings,'motor_profile':self.motor_select},
                   'leptrino_zero_offset':self.lep.snapshot()[3] if self.lep else None,
                   'expected_teensy_sample_count':expected_samples,
                   'accepted_settings':accepted,'tau_cmd_est_definition':'Reconstructed internal PD estimate, not measured motor torque',
                   'execution_status':'preparing','sync_pre':{},'sync_post':{},'diagnostics':{}}
        self.accepted_log=None; self.dither_diagnostics={}
        self.pre_trials=[];self.post_trials=[];self.pre_stats={};self.post_stats={}
        self.lep_diagnostics_start={};self.lep_diagnostics_end={}
        self.teensy_received_samples=0;self.invalid_teensy_data_rows=0
        self.communication_state_events=[];self.teensy_diagnostic_messages=[]
        write_json_atomic(self.folder/'experiment_parameters.json',self.settings)
        self._send('TOKEN '+self.folder.name,'OK')
        self._persist_info()
        self._init_sync_csvs()
        try:
            self.lep.open_experiment_log(self.lep_raw_path)
            self.lep_diagnostics_start=self.lep.diagnostics_snapshot()
            self.lep.start_log()
            self.pre_trials,self.pre_stats=sync_trials(self._send_sync,
                on_trial=lambda row:self._append_sync_trial('pre',row))
            self.info['sync_pre']=self.pre_stats
            self._persist_info()
            self.run_started_ns=time.perf_counter_ns()
            response=self._send('INIT','EXPERIMENT_ACCEPTED,').split(',')
            if len(response)!=4 or response[3]!=self.folder.name: raise RuntimeError('Invalid run identity acknowledgement')
            self.accepted_log={'filename':response[1],'start_timestamp_us':int(response[2]),'run_token':response[3]}
            self.info['accepted_log']=self.accepted_log
            self.active=True; self.completed=False; self.done_runs=0
            self.info['execution_status']='running'
            self.info['experiment_start_pc_ns']=self.run_started_ns
            self._persist_info()
        except Exception as exc:
            self.info.update({'execution_status':'initialization_failed','error':str(exc),
                              'failure_pc_timestamp_ns':time.perf_counter_ns()})
            try: self._send('ABORT','EXPERIMENT_ABORTED',timeout=1)
            except Exception: pass
            self._wait_for_teensy_data_quiet(timeout_s=2.0)
            try: self.lep.close_experiment_log()
            except Exception: pass
            self._close_teensy_raw()
            self._persist_info()
            raise
        return str(self.folder)

    def _init_sync_csvs(self):
        for label in ('pre','post'):
            with (self.folder/f'sync_{label}.csv').open('x',newline='',encoding='utf-8') as f:
                csv.DictWriter(f,fieldnames=SYNC_FIELDS).writeheader()

    def _append_sync_trial(self,label,row):
        with (self.folder/f'sync_{label}.csv').open('a',newline='',encoding='utf-8') as f:
            csv.DictWriter(f,fieldnames=SYNC_FIELDS).writerow(row); f.flush()

    def _close_teensy_raw(self):
        with self.data_lock:
            if self.teensy_file and not self.teensy_file.closed:
                self.teensy_file.flush(); self.teensy_file.close()
            self.teensy_file=None; self.teensy_writer=None

    def _disconnect_teensy(self):
        ser=self.ser; self.ser=None
        if ser:
            try:
                if ser.is_open: ser.close()
            except Exception: pass
        thread=self.reader_thread; self.reader_thread=None
        if thread and thread is not threading.current_thread(): thread.join(timeout=2)
        with self.rx_cv:
            self.rx_queue.clear()
        self.error=None

    def _download_teensy_sd_log(self):
        if not self.accepted_log: raise RuntimeError('Missing acknowledged run identity; refusing latest-only download')
        fetch_script=ROOT.parent/'SDlog'/'fetch_log.ps1'
        self._disconnect_teensy()
        command=['powershell','-NoProfile','-ExecutionPolicy','Bypass','-File',str(fetch_script),
                 '-Port',self.teensy_port,'-OutputDir',str(self.folder),'-PythonExe',sys.executable,
                 '-ExpectedFirmware','AK80_Leptrino_Dither_test','-ExpectedSchema','DITHER1',
                 '-ExpectedFile',self.accepted_log['filename']]
        result=subprocess.run(command,text=True,capture_output=True,timeout=900)
        (self.folder/'fetch_log.txt').write_text(result.stdout+'\n'+result.stderr,encoding='utf-8')
        if result.returncode: raise RuntimeError('SD transfer failed; see fetch_log.txt')
        binaries=list(self.folder.glob('AK80_Leptrino_Dither_test_*.bin'))
        if len(binaries)!=1: raise RuntimeError(f'Expected one DITHER1 binary, found {len(binaries)}')
        binary=binaries[0].replace(self.folder/'teensy_raw.bin')
        converted=dither_sd.convert(binary,self.folder/'teensy_raw.csv')
        meta=converted['metadata']
        if int(converted['start_timestamp_us'])!=self.accepted_log['start_timestamp_us'] or meta.get('run_token')!=self.folder.name:
            raise RuntimeError('SD log belongs to another run')
        conditions={'amplitude_steps':'amplitude_steps','requested_dither_frequency_hz':'frequency_hz',
                    'duration_s':'duration_s','kp_requested':'kp','kd_requested':'kd','period_ticks':'period_ticks',
                    'expected_samples':'expected_samples'}
        for m,k in conditions.items():
            if not math.isclose(float(meta[m]),self.settings[k],rel_tol=1e-9,abs_tol=1e-9): raise RuntimeError('SD conditions mismatch: '+m)
        if meta.get('waveform')!=self.settings['waveform'] or meta.get('gain_setting_mode')!=self.settings['gain_mode']:
            raise RuntimeError('SD waveform/gain mode mismatch')
        self.info['teensy_sd_log']={**converted,'binary_file':binary.name,'conversion_file':'teensy_raw.csv'}
        self.teensy_received_samples=int(converted['recorded_samples'])
        self.info['teensy_sd_dropped_samples']=int(converted['dropped_samples'])
        self.info['teensy_sample_queue_overruns']=int(converted['dropped_samples'])
        self.info['teensy_sample_count_expected']=self.settings['expected_samples']
        return converted

    def _wait_for_teensy_data_quiet(self,quiet_s=0.75,timeout_s=6.0):
        started=time.monotonic(); deadline=started+timeout_s
        while time.monotonic()<deadline:
            with self.data_lock: last=self.last_teensy_data_rx_ns
            if last is None:
                if time.monotonic()-started>=quiet_s: return
            elif time.perf_counter_ns()-last>=quiet_s*1e9:
                return
            time.sleep(.05)

    def _persist_info(self):
        if not self.sync_info_path: return
        self.info['dither_diagnostics']=self.dither_diagnostics
        write_json_atomic(self.folder/'dither_diagnostics.json',self.dither_diagnostics)
        self.info['teensy_raw_samples_received']=self.teensy_received_samples
        self.info['invalid_teensy_data_rows']=self.invalid_teensy_data_rows
        self.info['leptrino_logged_samples']=self.lep.snapshot()[5] if self.lep else 0
        self.info['leptrino_diagnostics_start']=self.lep_diagnostics_start
        self.info['leptrino_diagnostics_end']=self.lep_diagnostics_end or (self.lep.diagnostics_snapshot() if self.lep else {})
        write_json_atomic(self.sync_info_path,self.info)

    def abort(self,reason='User aborted experiment',status='aborted'):
        if not self.folder: return
        was_active=self.active
        comm_error=None
        if self.active:
            try: self._send('ABORT','EXPERIMENT_ABORTED',timeout=3)
            except Exception as exc: comm_error=str(exc)
            deadline=time.monotonic()+5
            while time.monotonic()<deadline:
                try:
                    status_line=self._send('STATUS','STATUS,',2).split(',')
                    state={status_line[i]:status_line[i+1] for i in range(1,len(status_line)-1,2)}
                    self.info['teensy_status_at_stop']=state
                    self.info['teensy_sample_queue_overruns']=int(state.get('SD_DROPPED',state.get('QUEUE_OVERRUNS','-1')))
                    if state.get('RUNNING')=='0': break
                except Exception as exc:
                    comm_error=comm_error or str(exc); break
                time.sleep(.1)
            if self.pre_trials and not self.post_trials:
                try:
                    self.post_trials,self.post_stats=sync_trials(self._send_sync,
                        anchor=self.pre_stats['representative_teensy_us'],
                        on_trial=lambda row:self._append_sync_trial('post',row))
                    self.info['sync_post']=self.post_stats
                except Exception as exc: comm_error=comm_error or f'post-SYNC: {exc}'
        if self.lep:
            try: self.lep_diagnostics_end=self.lep.close_experiment_log()
            except Exception as exc: comm_error=comm_error or str(exc)
        if was_active:
            self.info['execution_status']='downloading_incomplete_sd_log'
            self._persist_info()
            try: self._download_teensy_sd_log()
            except Exception as exc: comm_error=comm_error or str(exc)
        if self.ser: self._disconnect_teensy()
        self.active=False
        self.info.update({'execution_status':status if not comm_error else 'communication_or_logging_error',
                          'error':comm_error or reason,'completed_runs':self.done_runs,
                          'communication_state_events':self.communication_state_events,
                          'teensy_diagnostic_messages':self.teensy_diagnostic_messages,
                          'finished_pc_timestamp_ns':time.perf_counter_ns()})
        self._persist_info()

    def poll_events(self):
        events=[]
        with self.rx_cv:
            pending=deque()
            while self.rx_queue:
                line=self.rx_queue.popleft()
                if line=='EXPERIMENT_DONE':
                    self.done_runs=1; events.append(('experiment_done',1))
                elif line.startswith('EXPERIMENT_ERROR,'): events.append(('experiment_error',line.split(',',1)[1]))
                elif line=='communication online':
                    self.communication_online=True; events.append(('communication_state',True))
                elif line=='communication offline':
                    self.communication_online=False; events.append(('communication_state',False))
                else: pending.append(line)
            self.rx_queue=pending
        return events

    def finish_experiment(self):
        expected_samples=self.settings['expected_samples']
        if self.completed: return str(self.output_csv)
        try:
            if self.lep.error: raise RuntimeError(f'Leptrino acquisition thread failed: {self.lep.error}')
            status=self._send('STATUS','STATUS,',3).split(',')
            state={status[i]:status[i+1] for i in range(1,len(status)-1,2)}
            if state.get('DONE') != str(DITHER_COUNT) or state.get('ACTIVE') != '0':
                raise RuntimeError(f'Teensy does not report a completed {DITHER_COUNT}-trial experiment.')
            queue_overruns=int(state.get('SD_DROPPED',state.get('QUEUE_OVERRUNS','-1')))
            self.info['teensy_sample_queue_overruns']=queue_overruns
            self.info['teensy_status_end']=state
            self.info['teensy_diagnostic_messages']=self.teensy_diagnostic_messages
            self.info['communication_state_events']=self.communication_state_events
            self.post_trials,self.post_stats=sync_trials(self._send_sync,
                anchor=self.pre_stats['representative_teensy_us'],
                on_trial=lambda row:self._append_sync_trial('post',row))
            self.lep_diagnostics_end=self.lep.close_experiment_log()
            self.info.update({'sync_post':self.post_stats,'execution_status':'downloading_sd_log',
                              'completed_runs':self.done_runs,'finished_pc_timestamp_ns':time.perf_counter_ns()})
            self._persist_info()
            converted=self._download_teensy_sd_log()
            self.active=False
            if (int(converted['recorded_samples'])!=expected_samples or
                    int(converted['dropped_samples'])!=0 or int(converted['stop_reason'])!=0):
                raise RuntimeError(f"Teensy SD log incomplete: {converted['recorded_samples']} recorded, {converted['dropped_samples']} dropped, stop_reason={converted['stop_reason']}; expected {expected_samples} rows and stop_reason=0.")
            if queue_overruns!=0:
                raise RuntimeError(f'Teensy SD logger reported {queue_overruns} dropped samples.')
            self.info['execution_status']='synchronizing'
            self._persist_info()
            self.info=resynchronize_folder(self.folder)
            self.completed=True; self.active=False
            self.info['execution_status']='completed'
            self._persist_info()
            return str(self.output_csv)
        except Exception as exc:
            if self.active:
                self.abort(str(exc),'synchronization_failed')
            else:
                if self.lep:
                    try: self.lep_diagnostics_end=self.lep.close_experiment_log()
                    except Exception: pass
                if self.ser: self._disconnect_teensy()
                self.info.update({'execution_status':'synchronization_failed','error':str(exc),
                                  'completed_runs':self.done_runs,'failure_pc_timestamp_ns':time.perf_counter_ns()})
                self._persist_info()
            raise

    def close(self):
        if self.active:
            try: self.abort()
            except Exception: pass
        if self.lep: self.lep.close(); self.lep=None
        if self.ser:self._disconnect_teensy()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--teensy-port',default=TEENSY_PORT); p.add_argument('--leptrino-port',default=LEPTRINO_PORT)
    p.add_argument('--output-dir',type=Path,default=DATA_DIR)
    p.add_argument('--resync',type=Path,help='Rebuild a run folder CSV from its saved raw logs, without connecting to hardware.')
    a=p.parse_args()
    if a.resync:
        info=resynchronize_folder(a.resync)
        print('Regenerated synchronized CSV:',a.resync/info['synchronized_csv_filename'])
        print('Raw logs retained in:',a.resync)
        return
    ex=Experiment(a.teensy_port,a.leptrino_port,a.output_dir)
    try:
        print('Connected:',ex.connect())
        print('Use experiment_gui_Dither_test.py to configure and initiate one dither experiment.')
    finally: ex.close()

if __name__=='__main__': main()
