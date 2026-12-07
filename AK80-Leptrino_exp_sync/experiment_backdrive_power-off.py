"""Synchronized zero-torque manual backdrive acquisition (Windows / Python 3)."""
from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import re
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
import convert_backdrive_sd as backdrive_sd
import rfob_model_metadata

FIRMWARE_ID = 'AK80_Leptrino_backdrive_power-off'
SCHEMA_ID = 'BACKDRV1'
TEENSY_PORT = 'COM4'
LEPTRINO_PORT = 'COM10'
TEENSY_FS = 2000.0
LEPTRINO_FS = 1200.0
SYNC_TRIALS = 100
DATA_DIR = ROOT / 'data'
WRAP = 1 << 32
STOP_STATUS_NAMES={0:'COMPLETE',1:'USER_ABORT',2:'TX_FAILED',3:'FEEDBACK_LOST',4:'MOTOR_ERROR',5:'POSITION_INVALID',
                   6:'TORQUE_LIMIT',7:'CONTROL_DEADLINE',8:'CAN_ERROR',9:'START_TIMEOUT',10:'STOP_FAILED',
                   11:'REFERENCE_INVALID',12:'NONFINITE_CONTROL'}
CONDITIONS = {
    'teensy_sampling_frequency_hz': TEENSY_FS,
    'leptrino_nominal_sampling_frequency_hz': LEPTRINO_FS,
    'motor_profile': '80B (CAN2 / ID2)',
    'control_mode': 'AK80 MIT zero-torque command', 'commanded_torque_nm': 0.0,
    'motion_source': 'manual external backdrive',
}


SYNC_FIELDS=('trial_index','t0_ns','t1_ns','teensy_us','teensy_us_unwrapped','rtt_ns','pc_mid_ns',
            'pc_write_ns','pc_receive_timestamp_ns')


def sync_trials(send_sync, count=SYNC_TRIALS, anchor=None, rows_out=None):
    rows=rows_out if rows_out is not None else []; previous=None; epoch=0
    for i in range(count):
        t0=time.perf_counter_ns(); response=send_sync(); t1=time.perf_counter_ns()
        if isinstance(response,dict):
            raw=int(response['teensy_us']); write_ns=int(response['pc_write_ns']); receive_ns=int(response['pc_receive_timestamp_ns'])
        else:
            raw=int(response); write_ns=t0; receive_ns=t1
        raw &= 0xffffffff
        if previous is None and anchor is not None: epoch=round((anchor-raw)/WRAP)*WRAP
        if previous is not None and raw < previous and previous-raw > WRAP//2: epoch += WRAP
        unwrapped=epoch+raw; previous=raw
        row={'trial_index':i,'t0_ns':t0,'t1_ns':t1,'teensy_us':raw,
             'teensy_us_unwrapped':unwrapped,'rtt_ns':t1-t0,'pc_mid_ns':(t0+t1)//2,
             'pc_write_ns':write_ns,'pc_receive_timestamp_ns':receive_ns}
        rows.append(row)
    best=min(rows,key=lambda r:r['rtt_ns'])
    return rows, {'rtt_min_ns':min(r['rtt_ns'] for r in rows),
                  'rtt_mean_ns':statistics.mean(r['rtt_ns'] for r in rows),
                  'rtt_median_ns':statistics.median(r['rtt_ns'] for r in rows),
                  'best_rtt_ns':best['rtt_ns'], 'representative_teensy_us':best['teensy_us_unwrapped'],
                  'representative_pc_ns':best['pc_mid_ns'], 'uncertainty_estimate_ns':best['rtt_ns']/2,
                  'representative_pc_receive_ns':best['pc_receive_timestamp_ns']}


def parse_stop_result(line):
    parts=line.split(','); result={'result':parts[1] if len(parts)>1 else 'UNKNOWN'}
    for i in range(2,len(parts)-1,2):
        key=parts[i].lower()
        try: result[key]=int(parts[i+1])
        except ValueError: result[key]=parts[i+1]
    return result


def last_unwrapped_teensy_timestamp(path):
    if not path or not Path(path).exists(): return None
    previous=None; epoch=0; absolute=None
    with Path(path).open(newline='',encoding='utf-8-sig') as f:
        for row in csv.DictReader(f):
            raw=int(row['timestamp_us'])&0xffffffff
            if previous is not None and raw<previous and previous-raw>WRAP//2: epoch+=WRAP
            absolute=epoch+raw; previous=raw
    return absolute


def fit_affine(x_values,y_values,robust=False):
    if len(x_values)!=len(y_values) or len(x_values)<2: raise ValueError('At least two paired clock samples are required.')
    x0=float(x_values[0]); y0=float(y_values[0])
    x=[float(v)-x0 for v in x_values]; y=[float(v)-y0 for v in y_values]
    weights=[1.0]*len(x); slope=0.0
    for _ in range(8 if robust else 1):
        sw=sum(weights); mx=sum(a*w for a,w in zip(x,weights))/sw; my=sum(b*w for b,w in zip(y,weights))/sw
        den=sum(w*(a-mx)**2 for a,w in zip(x,weights))
        if den<=0: raise ValueError('Clock regression has no index/time span.')
        slope=sum(w*(a-mx)*(b-my) for a,b,w in zip(x,y,weights))/den
        intercept=my-slope*mx
        residuals=[b-(slope*a+intercept) for a,b in zip(x,y)]
        if not robust: break
        med=statistics.median(residuals); mad=statistics.median(abs(r-med) for r in residuals)
        scale=max(1.4826*mad,1.0); cutoff=1.345*scale
        weights=[1.0 if abs(r-med)<=cutoff else cutoff/abs(r-med) for r in residuals]
    y_ref_map=y0+intercept
    offset=y_ref_map-slope*x0
    pred=[y_ref_map+slope*(float(v)-x0) for v in x_values]
    residuals=[float(yv)-pv for yv,pv in zip(y_values,pred)]
    return {'slope':slope,'offset':offset,'x_ref':x0,'y_ref':y_ref_map,
            'residual_rms_ns':math.sqrt(sum(r*r for r in residuals)/len(residuals)),
            'residual_std_ns':statistics.pstdev(residuals),'residual_max_abs_ns':max(map(abs,residuals)),
            'residuals':residuals}


def _read_rows(path):
    with Path(path).open(newline='',encoding='utf-8-sig') as f: return list(csv.DictReader(f))


def _unwrap_rows(rows,key,anchor=None,pc_key='pc_receive_timestamp_ns'):
    previous=None; previous_pc=None; epoch=0; output=[]; anomalies=[]; rollovers=0; resets=[]
    for i,row in enumerate(rows):
        raw=int(row[key])&0xffffffff
        pc=int(row[pc_key]) if pc_key and row.get(pc_key) else None
        if previous is None:
            if anchor is not None: epoch=round((anchor-raw)/WRAP)*WRAP
        elif raw<previous:
            if previous-raw>WRAP//2:
                observed=(raw+WRAP)-previous
                expected=(pc-previous_pc)/1000 if pc is not None and previous_pc is not None else observed
                if abs(observed-expected)<=max(10000,abs(expected)*0.1): epoch+=WRAP; rollovers+=1
                else: anomalies.append(i); resets.append(i)
            else: anomalies.append(i); resets.append(i)
        elif raw-previous>WRAP//2:
            anomalies.append(i); resets.append(i)
        absolute=epoch+raw; output.append(absolute); previous=raw
        if pc is not None: previous_pc=pc
    return output,anomalies,rollovers,resets


def _duration_stats(values):
    if len(values)<2: return {'count':len(values),'mean':None,'std':None,'median':None,'max':None}
    diffs=[b-a for a,b in zip(values,values[1:])]
    return {'count':len(diffs),'mean':statistics.mean(diffs),'std':statistics.pstdev(diffs),
            'median':statistics.median(diffs),'max':max(diffs)}


def write_basic_sync_diagnostics(folder,reason,teensy_stats=None,stop_result=None,lep_diag=None):
    rows=[{'record_type':'status','metric':'sync_unavailable','value':'true','reason':reason}]
    for group,obj in (('teensy_pc',teensy_stats or {}),('teensy_stop',stop_result or {}),('leptrino',lep_diag or {})):
        for key,value in obj.items():
            rows.append({'record_type':'metric','metric':group+'.'+str(key),'value':json.dumps(value,ensure_ascii=False),'reason':''})
    path=Path(folder)/'sync_diagnostics.csv'
    with path.open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=('record_type','metric','value','reason')); w.writeheader(); w.writerows(rows)


def resync_folder(folder,mode='parse',output_path=None,feedback_time=False):
    folder=Path(folder)
    if mode not in ('parse','read_end','robust'): raise ValueError('Unknown Leptrino time mode.')
    teensy_path=folder/'teensy_raw.csv'; lep_path=folder/'leptrino_raw.csv'; pre_path=folder/'sync_pre.csv'; post_path=folder/'sync_post.csv'
    for path in (teensy_path,lep_path,pre_path):
        if not path.exists(): raise FileNotFoundError(f'Required resync input is missing: {path.name}')
    trows=_read_rows(teensy_path); lrows=_read_rows(lep_path); pre=_read_rows(pre_path); post=_read_rows(post_path) if post_path.exists() else []
    if len(trows)<2 or len(lrows)<2: raise ValueError('Raw logs need at least two samples per stream.')
    if not pre: raise ValueError('Pre-experiment SYNC file has no completed trials.')
    prebest=min(pre,key=lambda r:int(r['rtt_ns'])); postbest=min(post,key=lambda r:int(r['rtt_ns'])) if post else None
    t0=int(prebest['teensy_us_unwrapped']); p0=int(prebest['pc_mid_ns'])
    last_teensy=last_unwrapped_teensy_timestamp(teensy_path)
    post_t=int(postbest['teensy_us_unwrapped']) if postbest else None
    post_pc=int(postbest['pc_mid_ns']) if postbest else None
    if postbest:
        if last_teensy is not None:
            observed_gap=post_t-last_teensy
            last_rx_pc=trows[-1].get('pc_receive_timestamp_ns')
            if last_rx_pc:
                expected_gap=(int(postbest['pc_mid_ns'])-int(last_rx_pc))/max((post_pc-p0)/(post_t-t0),1e-9)
                if observed_gap < -1000 or abs(observed_gap-expected_gap)>max(10000,expected_gap*0.1):
                    raise ValueError('Post-SYNC epoch disagrees with final Teensy timestamp and PC elapsed time (clock reset/rollover ambiguity).')
            elif observed_gap < -1000:
                raise ValueError('Post-SYNC precedes the final SD-logged Teensy timestamp.')
        if post_t<=t0 or post_pc<=p0: raise ValueError('Clock reset or non-increasing SYNC anchors detected.')
        t_slope=(post_pc-p0)/(post_t-t0); t_offset=p0-t_slope*t0; drift_ppm=(t_slope/1000-1)*1e6
        t_sync_method='pre/post minimum-RTT midpoint affine map'
    else:
        t_slope=1000.0; t_offset=p0-t_slope*t0; drift_ppm=None
        t_sync_method='pre-SYNC anchor with nominal 1000 ns/us; drift not corrected (post-SYNC missing)'
    sync_residuals=[]
    for sync_row in pre+post:
        x=int(sync_row['teensy_us_unwrapped']); y=int(sync_row['pc_mid_ns'])
        sync_residuals.append(y-(p0+t_slope*(x-t0)))
    t_unwrapped,t_anomalies,t_rollovers,t_resets=_unwrap_rows(trows,'timestamp_us',anchor=t0)
    t_pc=[t_slope*v+t_offset for v in t_unwrapped]
    lep_y_key={'parse':'time_pc_ns','read_end':'pc_read_end_ns','robust':'time_pc_ns'}[mode]
    x=[int(r['sample_index']) for r in lrows]; y=[int(r[lep_y_key]) for r in lrows]
    lep_fit=fit_affine(x,y,robust=(mode=='robust'))
    lep_pc=[lep_fit['y_ref']+lep_fit['slope']*(int(r['sample_index'])-lep_fit['x_ref']) for r in lrows]
    lep_rx=[int(r['time_pc_ns']) for r in lrows]; rx_interval=_duration_stats(lep_rx)
    teensy_interval=_duration_stats(t_pc)
    fb_raws=[int(r['feedback_rx_timestamp_us']) for r in trows]
    fb_abs=[]
    for abs_t,row,raw in zip(t_unwrapped,trows,fb_raws):
        age=int(row['feedback_age_us'])&0xffffffff; expected=abs_t-age
        fb_abs.append(round((expected-raw)/WRAP)*WRAP+raw)
    feedback_unique=[]; reuses=0; lastseq=None
    feedback_sequence_missing=0
    for i,row in enumerate(trows):
        seq=int(row['feedback_sequence'])
        if lastseq is not None and seq==lastseq: reuses+=1
        elif lastseq is None or seq!=lastseq:
            feedback_unique.append(fb_abs[i])
            if lastseq is not None:
                delta=(seq-lastseq)&0xffffffff
                if 1<delta<0x80000000: feedback_sequence_missing+=delta-1
        lastseq=seq
    fb_intervals=_duration_stats(feedback_unique)
    ages=[int(r['feedback_age_us']) for r in trows]
    lep_diag={}
    with (folder/'sync_info.json').open(encoding='utf-8') as f:
        try: original_info=json.load(f)
        except json.JSONDecodeError: original_info={}
    original_info=original_info if isinstance(original_info,dict) else {}
    status=original_info.get('teensy_stop_result',{})
    lep_acq=original_info.get('leptrino_experiment_diagnostics',{})
    intervals=[b-a for a,b in zip(t_pc,t_pc[1:])]
    pc_receive=[int(r['pc_receive_timestamp_ns']) for r in trows if r.get('pc_receive_timestamp_ns')]
    receive_offset=[r-p for r,p in zip(pc_receive,t_pc[:len(pc_receive)])]
    batch_bytes={r['read_batch_id']:int(r['read_batch_bytes']) for r in lrows}
    batch_sizes=list(batch_bytes.values())
    index_gaps=sum(max(0,int(b['sample_index'])-int(a['sample_index'])-1) for a,b in zip(trows,trows[1:]))
    sd_log=original_info.get('teensy_sd_log')
    if sd_log:
        indices=[int(r['sample_index']) for r in trows]
        recorded=int(sd_log.get('recorded_samples',-1)); attempted=int(sd_log.get('attempted_samples',-1))
        dropped=int(sd_log.get('dropped_samples',-1))
        if (recorded!=len(trows) or attempted!=recorded+dropped or dropped!=0 or
                index_gaps!=0 or any(b!=a+1 for a,b in zip(indices,indices[1:])) or
                int(sd_log.get('stop_reason',-1))!=0):
            raise ValueError('BACKDRV1 SD footer, converted CSV row count, or sample indices failed completeness validation.')
    counts={'teensy_samples':len(trows),'leptrino_samples':len(lrows),'teensy_sample_index_gaps':index_gaps,
            'teensy_clock_anomalies':len(t_anomalies),'feedback_reuse_count':reuses,
            'feedback_sequence_missing_between_logged_updates':feedback_sequence_missing,
            'teensy_micros_rollovers':t_rollovers,'teensy_clock_reset_or_reverse_count':len(t_resets),
            'feedback_update_hz':1e6/fb_intervals['mean'] if fb_intervals['mean'] else None,
            'feedback_age_mean_us':statistics.mean(ages),'feedback_age_std_us':statistics.pstdev(ages),
            'feedback_age_median_us':statistics.median(ages),'feedback_age_max_us':max(ages),
            'teensy_period_us':_duration_stats([int(v) for v in t_unwrapped]),
            'feedback_interval_us':fb_intervals,'leptrino_receive_interval_ns':rx_interval,
            'leptrino_estimated_hz':1e9/rx_interval['mean'] if rx_interval['mean'] else None,
            'leptrino_read_batch_bytes':{'count':len(batch_sizes),'mean':statistics.mean(batch_sizes) if batch_sizes else None,
                 'min':min(batch_sizes) if batch_sizes else None,'max':max(batch_sizes) if batch_sizes else None},
            'teensy_pc_receive_minus_affine_ns':{'mean':statistics.mean(receive_offset) if receive_offset else None,
                 'std':statistics.pstdev(receive_offset) if len(receive_offset)>1 else None,
                 'max_abs':max(map(abs,receive_offset)) if receive_offset else None},
            'teensy_status':status,'leptrino_counters':lep_acq}
    if fb_intervals['mean'] and fb_intervals['mean']>0:
        counts['feedback_update_hz']=1e6/fb_intervals['mean']
    lep_columns=list(lep.AXES)+[f'{axis}_tare' for axis in lep.AXES]
    original=['time_common_s','chirp_index','phase','teensy_timestamp_us','teensy_position_rad','teensy_speed_rad_s',
              'teensy_input_torque_nm','ak_output_torque_estimate_nm','leptrino_sample_index',*lep_columns]
    appended=['leptrino_time_pc_ns','leptrino_estimated_pc_timestamp_ns','teensy_sample_index_before','teensy_sample_index_after',
              'teensy_timestamp_before_us','teensy_timestamp_after_us','teensy_interval_ns','interpolation_fraction',
              'feedback_rx_timestamp_us','feedback_sequence','feedback_age_us','feedback_raw']
    rfob_fields = backdrive_sd.RFOB_FIELDS if trows and 'tau_ext_hat_nm' in trows[0] else ()
    model_info = rfob_model_metadata.read_model(folder) if rfob_fields else {}
    csv_identity = rfob_model_metadata.csv_prefix(model_info.get('rfob_model', {}), FIRMWARE_ID)
    control_fields = backdrive_sd.CONTROL_FIELDS if trows and 'effective_kr' in trows[0] else ()
    rfob_inputs = ('estimator_input_timestamp_us','estimator_input_position_rad',
                   'estimator_input_speed_rad_s','estimator_input_tau_fb_nm') if rfob_fields else ()
    fieldnames=original+appended+list(rfob_fields)+list(rfob_inputs)+list(control_fields)
    if output_path is None:
        output_path=folder/f'{csv_identity}_{folder.name}.csv'
        if output_path.exists(): output_path=folder/f'{csv_identity}_{folder.name}_resync_{datetime.now():%H%M%S_%f}.csv'
        collision=1
        while output_path.exists():
            output_path=folder/f'{csv_identity}_{folder.name}_resync_{datetime.now():%H%M%S_%f}_{collision}.csv'
            collision+=1
    output_path=Path(output_path)
    excluded=[]; written=0; j=0; common0=min(t_pc[0],lep_pc[0]); tmin=min(t_pc); tmax=max(t_pc)
    with output_path.open('x',newline='',encoding='utf-8') as out:
        for k,v in {'teensy_sync_method':t_sync_method,'teensy_sync_slope_ns_per_us':t_slope,
                    'teensy_sync_offset_ns':t_offset,'teensy_clock_drift_ppm':drift_ppm,
                    'leptrino_sync_method':mode,'leptrino_sync_slope_ns_per_sample':lep_fit['slope'],
                    'leptrino_sync_offset_ns':lep_fit['offset'],'leptrino_residual_rms_ns':lep_fit['residual_rms_ns']}.items():
            out.write('# '+k+','+json.dumps(v)+'\n')
        writer=csv.DictWriter(out,fieldnames=fieldnames); writer.writeheader()
        for lr,targetf in zip(lrows,lep_pc):
            target=int(round(targetf)); reason=None
            if target<tmin: reason='before_teensy_start'
            elif target>tmax: reason='after_teensy_end'
            while j+1<len(t_pc) and t_pc[j+1]<target: j+=1
            if reason is None:
                if j+1>=len(t_pc): reason='insufficient_interpolation_data'
                elif j in t_anomalies or j+1 in t_anomalies: reason='teensy_clock_anomaly'
                elif int(trows[j+1]['sample_index']) != int(trows[j]['sample_index'])+1: reason='teensy_sample_index_gap'
                else:
                    gap=int(round(t_pc[j+1]-t_pc[j]))
                    if gap<=0: reason='teensy_clock_anomaly'
                    elif gap>3_000_000: reason='teensy_interval_over_3ms'
                    elif target<t_pc[j]: reason='insufficient_interpolation_data'
            if reason:
                excluded.append({'record_type':'excluded_leptrino_sample','sample_index':lr['sample_index'],'reason':reason,
                                 'estimated_pc_ns':target})
                continue
            a,b=trows[j],trows[j+1]; frac=(target-t_pc[j])/(t_pc[j+1]-t_pc[j]); nearest=a if frac<.5 else b
            def interp(key): return float(a[key])*(1-frac)+float(b[key])*frac
            row={'time_common_s':f'{(target-common0)/1e9:.9f}','chirp_index':'0','phase':'0',
                 'teensy_timestamp_us':nearest['timestamp_us'],'teensy_position_rad':f'{interp("position_rad"):.9f}',
                 'teensy_speed_rad_s':f'{interp("speed_rad_s"):.9f}','teensy_input_torque_nm':f'{interp("input_torque_nm"):.7f}',
                 'ak_output_torque_estimate_nm':f'{interp("ak_output_torque_estimate_nm"):.7f}',
                 'leptrino_sample_index':lr['sample_index'],'leptrino_time_pc_ns':lr['time_pc_ns'],
                 'leptrino_estimated_pc_timestamp_ns':target,'teensy_sample_index_before':a['sample_index'],
                 'teensy_sample_index_after':b['sample_index'],'teensy_timestamp_before_us':a['timestamp_us'],
                 'teensy_timestamp_after_us':b['timestamp_us'],'teensy_interval_ns':gap,'interpolation_fraction':f'{frac:.9f}',
                 'feedback_rx_timestamp_us':nearest['feedback_rx_timestamp_us'],'feedback_sequence':nearest['feedback_sequence'],
                 'feedback_age_us':nearest['feedback_age_us'],'feedback_raw':nearest['feedback_raw']}
            if control_fields:
                row.update({key: nearest[key] for key in control_fields})
                for target_key, source_key in (('teensy_position_rad','position_rad'), ('teensy_speed_rad_s','speed_rad_s'), ('teensy_input_torque_nm','input_torque_nm'), ('ak_output_torque_estimate_nm','ak_output_torque_estimate_nm')):
                    row[target_key] = nearest[source_key]
            if rfob_fields:
                row.update({key:nearest[key] for key in rfob_fields})
                row.update(estimator_input_timestamp_us=nearest['timestamp_us'],
                           estimator_input_position_rad=nearest['position_rad'],
                           estimator_input_speed_rad_s=nearest['speed_rad_s'],
                           estimator_input_tau_fb_nm=nearest['ak_output_torque_estimate_nm'])
            row.update({name:lr[name] for name in lep_columns}); writer.writerow(row); written+=1
    diagnostics_path=folder/'sync_diagnostics.csv'
    metric_rows=[]
    def collect(prefix,obj):
        if isinstance(obj,dict):
            for k,v in obj.items(): collect(prefix+'.'+k if prefix else k,v)
        else: metric_rows.append({'record_type':'metric','metric':prefix,'value':json.dumps(obj),'reason':''})
    collect('',counts)
    for e in excluded: metric_rows.append({'record_type':e['record_type'],'metric':e['sample_index'],'value':e['estimated_pc_ns'],'reason':e['reason']})
    with diagnostics_path.open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=('record_type','metric','value','reason')); w.writeheader(); w.writerows(metric_rows)
    feedback_output=None
    if feedback_time:
        feedback_output=folder/f'{FIRMWARE_ID}_{folder.name}_feedback_time.csv'
        if feedback_output.exists():
            feedback_output=folder/f'{FIRMWARE_ID}_{folder.name}_feedback_time_{datetime.now():%H%M%S_%f}.csv'
        event_fields=['feedback_sequence','feedback_rx_timestamp_us','feedback_estimated_pc_timestamp_ns','feedback_age_us',
            'sample_index','teensy_timestamp_us','teensy_position_rad','teensy_speed_rad_s','teensy_input_torque_nm',
            'ak_output_torque_estimate_nm','feedback_raw','nearest_leptrino_sample_index','nearest_leptrino_estimated_pc_ns',
            'nearest_leptrino_time_delta_ns',*lep_columns]
        with feedback_output.open('x',newline='',encoding='utf-8') as f:
            writer=csv.DictWriter(f,fieldnames=event_fields); writer.writeheader()
            seen=set()
            last_event_seq=None; seq_epoch=0; seen=set()
            for idx,(tr,fb_time) in enumerate(zip(trows,fb_abs)):
                seq=int(tr['feedback_sequence'])
                if last_event_seq is not None and seq<last_event_seq and last_event_seq-seq>0x80000000: seq_epoch+=0x100000000
                event_seq=seq_epoch+seq
                last_event_seq=seq
                if event_seq in seen: continue
                seen.add(event_seq)
                pos=bisect.bisect_left(lep_pc,fb_time)
                candidates=[q for q in (pos-1,pos) if 0<=q<len(lep_pc)]
                event_pc=int(round(p0+t_slope*(fb_time-t0)))
                nearest_i=min(candidates,key=lambda q:abs(int(round(lep_pc[q]))-event_pc))
                lep_pc_ns=int(round(lep_pc[nearest_i]))
                row={'feedback_sequence':event_seq,'feedback_rx_timestamp_us':tr['feedback_rx_timestamp_us'],
                     'feedback_estimated_pc_timestamp_ns':event_pc,'feedback_age_us':tr['feedback_age_us'],
                     'sample_index':tr['sample_index'],'teensy_timestamp_us':tr['timestamp_us'],
                     'teensy_position_rad':tr['position_rad'],'teensy_speed_rad_s':tr['speed_rad_s'],
                     'teensy_input_torque_nm':tr['input_torque_nm'],'ak_output_torque_estimate_nm':tr['ak_output_torque_estimate_nm'],
                     'feedback_raw':tr['feedback_raw'],'nearest_leptrino_sample_index':lrows[nearest_i]['sample_index'],
                     'nearest_leptrino_estimated_pc_ns':lep_pc_ns,'nearest_leptrino_time_delta_ns':lep_pc_ns-event_pc}
                row.update({name:lrows[nearest_i][name] for name in lep_columns}); writer.writerow(row)
    metadata={**model_info,'sync_method':t_sync_method,'leptrino_sync_mode':mode,'teensy_affine':{'slope_ns_per_us':t_slope,'offset_ns':t_offset},
        'leptrino_affine':{k:v for k,v in lep_fit.items() if k!='residuals'},'clock_drift_ppm':drift_ppm,
        'teensy_raw_sample_count':len(trows),'leptrino_raw_sample_count':len(lrows),'synchronized_rows':written,
        'excluded_leptrino_rows':len(excluded),'data_diagnostics':counts,
        'sync_complete':len(pre)==SYNC_TRIALS and len(post)==SYNC_TRIALS,
        'teensy_sync_residual_rms_ns':math.sqrt(sum(r*r for r in sync_residuals)/len(sync_residuals)) if sync_residuals else None,
        'teensy_sync_residual_max_abs_ns':max(map(abs,sync_residuals)) if sync_residuals else None,
        'feedback_time_csv':str(feedback_output) if feedback_output else None}
    with (folder/'sync_info.json').open('w',encoding='utf-8') as f: json.dump({**original_info,**metadata},f,ensure_ascii=False,indent=2)
    return {'output_csv':str(output_path),'metadata':metadata,'excluded':len(excluded),'written':written}


class LepAcquisition:
    def __init__(self, port):
        self.port=port; self.lock=threading.RLock(); self.ready=threading.Event(); self.stop_event=threading.Event()
        self.log_open=threading.Event(); self.log_closed=threading.Event(); self.log_closed.set()
        self.capture_paused=threading.Event(); self.capture_paused.set()
        self.history=deque(maxlen=6000); self.tare_offset=(0.0,)*6; self.logging=False
        self.log_path=None; self.want_file=False; self.close_file=False
        self.error=None; self.rate=0.0; self.count=0; self.logged_count=0
        self.last_sample_pc_ns=None; self.last_valid_sample_pc_ns=None; self.diagnostics={}
        self.thread=threading.Thread(target=self._run,name='Leptrino acquisition',daemon=True); self.thread.start()

    def _run(self):
        file=writer=None
        try:
            with lep.Leptrino(port=self.port) as sensor:
                sensor.start(); self.sensor=sensor; self.ready.set(); first=last=None; count=0
                with self.lock: self.diagnostics=vars(sensor.diagnostics).copy()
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
                    with self.lock: self.diagnostics=vars(sensor.diagnostics).copy()
                    if sample is None: continue
                    now=sample.time_pc_ns; last=now; count+=1
                    with self.lock: self.last_valid_sample_pc_ns=now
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
                    with self.lock: self.diagnostics=vars(sensor.diagnostics).copy()
        except Exception as exc: self.error=str(exc); self.ready.set()
        finally:
            if 'sensor' in locals():
                with self.lock: self.diagnostics=vars(sensor.diagnostics).copy()
            if file:
                try: file.flush(); file.close()
                except Exception: pass
            self.log_open.clear(); self.log_closed.set(); self.capture_paused.set()

    def open_experiment_log(self,path):
        with self.lock:
            if self.error: raise RuntimeError(self.error)
            if self.want_file: raise RuntimeError('Leptrino experiment log is already open.')
            self.log_path=Path(path); self.want_file=True; self.close_file=False
            self.logged_count=0; self.experiment_start_count=self.count
            self.experiment_start_diagnostics=dict(self.diagnostics)
            self.log_closed.clear()
        if not self.log_open.wait(3): raise TimeoutError('Leptrino CSV logger did not start')

    def start_log(self,path=None):
        with self.lock:
            if self.error: raise RuntimeError(self.error)
            if not self.want_file or not self.log_open.is_set(): raise RuntimeError('Open the experiment log before starting acquisition.')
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

    def stream_status(self):
        """Return receive freshness and file-write freshness separately."""
        with self.lock:
            return self.last_valid_sample_pc_ns, self.last_sample_pc_ns, self.logging, self.count, self.logged_count

    def experiment_diagnostics(self):
        with self.lock:
            end=dict(self.diagnostics)
            start=dict(getattr(self,'experiment_start_diagnostics',{}))
            delta={k:int(end.get(k,0))-int(start.get(k,0)) for k in set(end)|set(start)}
            return {'start':start,'end':end,'delta':delta,'logged_count':self.logged_count,
                    'received_count':self.count-getattr(self,'experiment_start_count',self.count)}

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
        self.lep_spool=None; self.info={}; self.error=None
        self.run_started_ns=None; self.run_ended_ns=None; self.run_started_datetime=None; self.run_ended_datetime=None
        self.sync_info={}; self.stop_result=None; self.finalized=False
        self.acquisition_result_reported=False
        self.teensy_rx_stats={'data_lines':0,'valid_rows':0,'invalid_data_rows':0,'field_count_errors':0,
                              'numeric_errors':0,'partial_lines':0,'sample_index_gaps':0}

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
            try:
                raw_line=self.ser.readline()
                pc_receive_timestamp_ns=time.perf_counter_ns()
                if not raw_line: continue
                line=raw_line.decode('ascii','replace').strip()
            except Exception as exc: self.error=str(exc); break
            if line.startswith('DATA,'):
                with self.data_lock:
                    self.teensy_rx_stats['data_lines']+=1
                    self.teensy_rx_stats['invalid_data_rows']+=1
                continue
            with self.rx_cv:
                self.rx_queue.append((line,pc_receive_timestamp_ns)); self.rx_cv.notify_all()
            if line.startswith('RFOB_TIMING,'):
                self.info['rfob_timing']=parse_stop_result('TIMING,MEASURED,'+line.split(',',1)[1])
                for key in ('estimator_mean_us','control_mean_us'):
                    self.info['rfob_timing'][key]=float(self.info['rfob_timing'][key])
            if line.startswith('ACQUISITION_RESULT,'):
                self.stop_result=parse_stop_result(line)

    def _wait_line(self,predicate,timeout=8):
        deadline=time.monotonic()+timeout
        with self.rx_cv:
            while time.monotonic()<deadline:
                for i,(line,receive_ns) in enumerate(self.rx_queue):
                    if predicate(line):
                        self.rx_queue.remove((line,receive_ns))
                        return line,receive_ns
                    if line.startswith('ERROR,'): raise RuntimeError('Teensy: '+line)
                self.rx_cv.wait(min(.1,max(0,deadline-time.monotonic())))
        raise TimeoutError('Teensy response timed out')

    def _discard_stale_response(self,prefix):
        with self.rx_cv:
            self.rx_queue=deque((line,stamp) for line,stamp in self.rx_queue if not line.startswith(prefix))

    def _send(self,command,prefix,timeout=8):
        if self.ser is None: self.connect()
        with self.write_lock:
            self._discard_stale_response(prefix)
            self.ser.write((command+'\n').encode('ascii')); self.ser.flush()
        return self._wait_line(lambda s:s.startswith(prefix),timeout)[0]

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
        """Fetch only the finalized BACKDRV1 file, then validate and convert it."""
        fetch_script=ROOT.parent/'SDlog'/'fetch_log.ps1'
        if not self.stop_result or self.stop_result.get('sd_ok') != 1 or not self.stop_result.get('sd_file'):
            raise RuntimeError('SD finalization not confirmed; refusing serial reconnect')
        self._disconnect_teensy()
        command=['powershell','-NoProfile','-ExecutionPolicy','Bypass','-File',str(fetch_script),
                 '-Port',self.teensy_port,'-OutputDir',str(self.folder),'-PythonExe',sys.executable,'-ExpectedFile',self.stop_result['sd_file'],
                 '-ExpectedFirmware',FIRMWARE_ID,'-ExpectedSchema',SCHEMA_ID]
        result=subprocess.run(command,text=True,capture_output=True,timeout=900)
        fetch_log=self.folder/'fetch_log.txt'
        fetch_log.write_text(result.stdout+'\n'+result.stderr,encoding='utf-8')
        if result.returncode:
            raise RuntimeError(f'Teensy SD log transfer failed; see {self.folder / "fetch_log.txt"}')
        file_headers=re.findall(
            r'(?m)^DEVICE: LOG,1,FILE,([^,]+),([^,]+),([^,]+),([0-9]+),([0-9A-Fa-f]+),([0-9]+)\s*$',
            fetch_log.read_text(encoding='utf-8'))
        expected_name=(self.stop_result or {}).get('sd_file')
        if (len(file_headers)!=1 or file_headers[0][0]!=FIRMWARE_ID or
                file_headers[0][1]!=SCHEMA_ID or not expected_name or file_headers[0][2]!=expected_name):
            raise RuntimeError('Fetched SD identity/schema/file does not match the just-finalized Backdrive run.')
        binaries=list(self.folder.glob(FIRMWARE_ID+'_*.bin'))
        if len(binaries)!=1:
            raise RuntimeError(f'Expected one current Backdrive binary, found {len(binaries)}')
        if self.teensy_binary.exists():
            raise FileExistsError(f'Refusing to overwrite current-run SD binary: {self.teensy_binary}')
        binaries[0].replace(self.teensy_binary)
        if self.teensy_binary.stat().st_size!=int(file_headers[0][3]):
            raise RuntimeError('Fetched binary size differs from its Teensy SD file header.')
        converted=backdrive_sd.convert(self.teensy_binary,self.teensy_spool)
        converted.update({'binary_bytes':self.teensy_binary.stat().st_size,
                          'sd_file_name':file_headers[0][2],'sd_file_crc32':file_headers[0][4],
                          'sd_file_epoch':int(file_headers[0][5])})
        self.info['teensy_sd_log']={**converted,'binary_file':self.teensy_binary.name,
                                    'conversion_file':self.teensy_spool.name}
        if converted['schema'] in ('RFOB001','RFOB002'):
            self.info.update(rfob_model_metadata.read_model(self.folder))
        self.info['teensy_raw_samples_received']=int(converted['recorded_samples'])
        self.info['teensy_sd_dropped_samples']=int(converted['dropped_samples'])
        self._write_sync_info()
        try: self.connect()
        except Exception as exc: self.info['post_sd_transfer_reconnect_warning']=str(exc)
        return converted

    def _send_with_timestamps(self,command,prefix,timeout=8):
        if self.ser is None: self.connect()
        with self.write_lock:
            self._discard_stale_response(prefix)
            pc_write_ns=time.perf_counter_ns()
            self.ser.write((command+'\n').encode('ascii')); self.ser.flush()
        line,pc_receive_timestamp_ns=self._wait_line(lambda s:s.startswith(prefix),timeout)
        return line,pc_write_ns,pc_receive_timestamp_ns

    def _send_sync(self):
        line,pc_write_ns,pc_receive_timestamp_ns=self._send_with_timestamps('SYNC','SYNC,',3)
        return {'teensy_us':int(line.split(',')[1]),'pc_write_ns':pc_write_ns,
                'pc_receive_timestamp_ns':pc_receive_timestamp_ns}

    def zero_calibration(self):
        if self.lep is None: self.connect()
        if self.active: raise RuntimeError('Cannot tare while experiment acquisition is active.')
        return self.lep.tare()

    def _save_sync_trials(self, side):
        if not self.folder: return
        rows=self.pre_trials if side=='pre' else self.post_trials
        path=self.folder/f'sync_{side}.csv'
        with path.open('w',newline='',encoding='utf-8') as f:
            writer=csv.DictWriter(f,fieldnames=SYNC_FIELDS); writer.writeheader()
            writer.writerows(rows)

    def _write_sync_info(self):
        if not self.folder: return
        self.sync_info.update(self.info)
        self.sync_info['sync_complete'] = len(self.pre_trials)==SYNC_TRIALS and len(self.post_trials)==SYNC_TRIALS
        self.sync_info['sync_trials_pre']=len(self.pre_trials)
        self.sync_info['sync_trials_post']=len(self.post_trials)
        self.sync_info['saved_at_pc_perf_counter_ns']=time.perf_counter_ns()
        tmp=self.folder/'sync_info.json.tmp'
        tmp.write_text(json.dumps(self.sync_info,ensure_ascii=False,indent=2),encoding='utf-8')
        tmp.replace(self.folder/'sync_info.json')

    def _close_raw_files(self):
        if self.lep:
            try: self.lep.close_experiment_log()
            except Exception: pass

    def initiate_experiment(self):
        self.connect()
        if self.active: raise RuntimeError('An experiment is already active.')
        self.pre_trials=[]; self.post_trials=[]; self.pre_stats={}; self.post_stats={}; self.stop_result=None
        self.completed=False; self.finalized=False; self.acquisition_result_reported=False
        self.done_chirps=0; self.run_started_ns=None; self.run_ended_ns=None
        self.run_started_datetime=None; self.run_ended_datetime=None
        self.info={}; self.sync_info={}
        self.teensy_rx_stats={'data_lines':0,'valid_rows':0,'invalid_data_rows':0,'field_count_errors':0,
                              'numeric_errors':0,'partial_lines':0,'sample_index_gaps':0}
        with self.rx_cv: self.rx_queue.clear()
        self.output_dir.mkdir(parents=True,exist_ok=True)
        self.folder=self.output_dir/datetime.now().strftime('%Y%m%d_%H%M%S_%f'); self.folder.mkdir()
        self.teensy_binary=self.folder/'teensy_raw.bin'
        self.teensy_spool=self.folder/'teensy_raw.csv'; self.lep_spool=self.folder/'leptrino_raw.csv'
        self.info={'experiment_datetime':datetime.now().astimezone().isoformat(),
                   'firmware':FIRMWARE_ID,'teensy_port':self.teensy_port,'leptrino_port':self.leptrino_port,
                   'pc_clock':'time.perf_counter_ns','sync_method':'pre/post minimum RTT midpoint affine map',
                   'teensy_clock':'micros() uint32 rollover-unwrapped','sensor_clock_note':'Leptrino timestamp is PC parser time; USB/internal sensor latency is not measured.',
                   'leptrino_logging_policy':'continuous from GUI initiation through GUI end and post-run synchronization',
                   'teensy_logging_policy':f'fixed-size {SCHEMA_ID} records buffered in DMAMEM and written to SD in batches; no per-sample USB transfer',
                   'protocol':'manual external backdrive; MIT mode remains enabled; Kp=Kd=0; requested torque 0 Nm',
                   'power_off_keyword_note':'The filename keyword does not mean the motor power is disconnected; acquisition uses active MIT communication with zero-torque commands.',
                   'conditions':{**CONDITIONS,'motor_profile':self.motor_select,'control_mode':'AK80 MIT zero-torque command',
                                 'commanded_torque_nm':0.0,'kp':0.0,'kd':0.0},
                   'execution_result':'starting','sync_status':'pending','log_format_version':4,
                   'teensy_sd_schema':SCHEMA_ID,
                   'timestamp_definitions':{'timestamp_us':'Teensy control ISR entry micros()','feedback_rx_timestamp_us':'CAN receive poll processing time',
                       'feedback_age_us':'unsigned uint32 control entry minus CAN receive processing time',
                       'pc_receive_timestamp_ns':'empty for Teensy samples; data is logged locally to the Teensy SD card',
                       'leptrino_time_pc_ns':'host parse timestamp in FrameReader'}}
        zero_encoded=int((0.0+32.0)*4095.0/64.0)
        self.sync_info={'experiment_folder':str(self.folder),'experiment_start_pc_ns':time.perf_counter_ns(),
                        'motor_power_state':'MIT communication active; not electrically power-off',
                        'lep_product_info':getattr(self.lep.sensor,'product_info','') if self.lep and hasattr(self.lep,'sensor') else '',
                        'lep_rated_capacities':getattr(self.lep.sensor,'limits',()) if self.lep and hasattr(self.lep,'sensor') else (),
                        'zero_torque_command':{'requested_nm':0.0,'kp':0.0,'kd':0.0,'mit_torque_min_nm':-32.0,'mit_torque_max_nm':32.0,
                                               'encoded_raw':zero_encoded,'decoded_nm':(zero_encoded*64/4095)-32}}
        try:
            self.lep.open_experiment_log(self.lep_spool)
            self.lep.start_log()
            self.pre_trials=[]
            self.pre_trials,self.pre_stats=sync_trials(self._send_sync,rows_out=self.pre_trials)
            self._save_sync_trials('pre')
            self.run_started_ns=time.perf_counter_ns()
            self.run_started_datetime=datetime.now().astimezone().isoformat()
            self._before_acquisition_start()
            self._send('INIT_ACQUISITION','ACQUISITION_ACCEPTED')
            self.sync_info['measurement_start_pc_ns']=self.run_started_ns
        except Exception:
            self._save_sync_trials('pre')
            self.info.update({'execution_result':'initiation_failed','sync_status':'pre_sync_incomplete' if self.pre_trials else 'failed',
                              'failure_reason':str(sys.exc_info()[1])})
            self._close_raw_files(); self._write_sync_info()
            write_basic_sync_diagnostics(self.folder,'initiation_failed',lep_diag=self.lep.experiment_diagnostics() if self.lep else {})
            raise
        self.active=True; self.completed=False; self.done_chirps=0
        self.info.update({'leptrino_zero_offset':self.lep.snapshot()[3],'sync_pre':self.pre_stats,'execution_result':'running',
                          'sync_status':'pre_sync_complete'})
        self._write_sync_info()
        return str(self.folder)

    def _before_acquisition_start(self):
        pass

    def start_chirp(self):
        raise RuntimeError('This acquisition is controlled with End & Save in the GUI.')

    def stop_chirp_capture(self):
        if self.lep: self.lep.stop_log()

    def abort(self):
        if not self.active: return
        errors=[]
        try: self._send('ABORT','EXPERIMENT_ABORTED',timeout=5)
        except Exception as exc: errors.append(f'ABORT command: {exc}')
        if self.stop_result is None and self.ser is not None:
            try:
                line,_=self._wait_line(lambda s:s.startswith('ACQUISITION_RESULT,'),60)
                self.stop_result=parse_stop_result(line)
            except Exception as exc: errors.append(f'SD finalization response: {exc}')
        self.run_ended_ns=time.perf_counter_ns()
        self.run_ended_datetime=datetime.now().astimezone().isoformat()
        self._save_sync_trials('pre')
        if self.pre_trials and self.ser and self.ser.is_open:
            try:
                anchor=int(self.pre_stats['representative_teensy_us'])+max(
                    0,(self.run_ended_ns-(self.run_started_ns or self.run_ended_ns))//1000)
                self.post_trials,self.post_stats=sync_trials(self._send_sync,anchor=anchor,rows_out=self.post_trials)
            except Exception as exc: errors.append(f'post-SYNC: {exc}')
        if self.lep:
            try: self.lep.close_experiment_log()
            except Exception as exc: errors.append(f'Leptrino log close: {exc}')
        lep_diag=self.lep.experiment_diagnostics() if self.lep else {}
        if self.stop_result and self.stop_result.get('sd_ok')==1:
            try: self._download_teensy_sd_log()
            except Exception as exc: errors.append(f'SD log recovery: {exc}')
        else:
            errors.append('SD save was not confirmed; skipped fetch to avoid importing an older run.')
        self.active=False; self.finalized=True
        status_code=self.stop_result.get('status') if self.stop_result else None
        self.info.update({'experiment_end_pc_ns':self.run_ended_ns,
            'experiment_end_datetime':self.run_ended_datetime,
            'actual_duration_s':max(0,(self.run_ended_ns-(self.run_started_ns or self.run_ended_ns))/1e9),
            'execution_result':'aborted' if not errors else 'aborted_with_recovery_error',
            'stop_reason':'user_abort','stop_status_name':STOP_STATUS_NAMES.get(status_code,'UNKNOWN'),
            'normal_end_and_save':False,'data_integrity':'partial; raw logs retained',
            'teensy_stop_result':self.stop_result,'leptrino_experiment_diagnostics':lep_diag,
            'sync_pre':self.pre_stats,'sync_post':self.post_stats,'sync_status':'complete' if len(self.post_trials)==SYNC_TRIALS else 'incomplete',
            'recovery_errors':errors})
        self._save_sync_trials('post'); self._write_sync_info()
        write_basic_sync_diagnostics(self.folder,'user_abort: '+'; '.join(errors),{},self.stop_result,lep_diag)

    def poll_events(self):
        events=[]
        with self.rx_cv:
            pending=deque()
            while self.rx_queue:
                line,receive_ns=self.rx_queue.popleft()
                if line.startswith('CHIRP_DONE,'):
                    self.done_chirps=int(line.split(',')[1].split('/')[0])
                    events.append(('chirp_done',self.done_chirps))
                elif line=='EXPERIMENT_DONE': events.append(('experiment_done',self.done_chirps))
                elif line.startswith('EXPERIMENT_ERROR,'): events.append(('experiment_error',line.split(',',1)[1]))
                elif line.startswith('ACQUISITION_RESULT,'):
                    self.stop_result=parse_stop_result(line)
                    if not self.acquisition_result_reported:
                        events.append(('acquisition_stopped',self.stop_result))
                        self.acquisition_result_reported=True
                    pending.append((line,receive_ns))
                elif line.startswith('COMM_OFFLINE_DIAG,'):
                    self.sync_info['last_comm_offline_diag']=line
                elif line=='communication online':
                    self.communication_online=True; events.append(('communication_state',True))
                elif line=='communication offline':
                    self.communication_online=False; events.append(('communication_state',False))
                else: pending.append((line,receive_ns))
            self.rx_queue=pending
        return events

    def finish_experiment(self):
        if self.completed: return str(self.output_csv)
        if self.finalized: raise RuntimeError(f'Finalization already ended; retained acquisition files are in {self.folder}.')
        if not self.active and self.stop_result is None: raise RuntimeError('No active experiment can be finalized.')
        errors=[]
        if self.stop_result is None:
            try:
                line=self._send('END_ACQUISITION','ACQUISITION_RESULT,',timeout=60)
                self.stop_result=parse_stop_result(line)
            except Exception as exc:
                errors.append(f'End & Save / SD finalize: {exc}')
                if self.stop_result is None and self.ser and self.ser.is_open:
                    try:
                        line,_=self._wait_line(lambda s:s.startswith('ACQUISITION_RESULT,'),30)
                        self.stop_result=parse_stop_result(line)
                    except Exception as wait_exc: errors.append(f'Acquisition result: {wait_exc}')
        self.run_ended_ns=time.perf_counter_ns()
        self.run_ended_datetime=datetime.now().astimezone().isoformat()
        self._save_sync_trials('pre')
        if self.pre_trials and self.ser and self.ser.is_open:
            try:
                anchor=int(self.pre_stats['representative_teensy_us'])+max(
                    0,(self.run_ended_ns-(self.run_started_ns or self.run_ended_ns))//1000)
                self.post_trials,self.post_stats=sync_trials(self._send_sync,anchor=anchor,rows_out=self.post_trials)
            except Exception as exc: errors.append(f'post-SYNC failed: {exc}')
        else:
            errors.append('post-SYNC unavailable')
        if self.lep:
            try: self.lep.close_experiment_log()
            except Exception as exc: errors.append(f'Leptrino log close: {exc}')
        lep_diag=self.lep.experiment_diagnostics() if self.lep else {}
        converted=None
        if self.stop_result and self.stop_result.get('sd_ok')==1:
            try: converted=self._download_teensy_sd_log()
            except Exception as exc: errors.append(f'SD binary fetch/conversion failed: {exc}')
        else:
            errors.append('SD save was not confirmed; skipped fetch to avoid importing an older run.')
        self.active=False; self.finalized=True
        csv_identity=rfob_model_metadata.csv_prefix(self.info.get('rfob_model', {}),FIRMWARE_ID)
        self.output_csv=self.folder/f'{csv_identity}_{self.folder.name}.csv'
        sd=self.stop_result or {}
        generated=int(sd.get('generated',-1)); recorded=int(sd.get('recorded',-1)); dropped=int(sd.get('dropped',-1))
        integrity_error=None
        if not self.stop_result or self.stop_result.get('result')!='NORMAL':
            integrity_error='Teensy did not confirm a normal End & Save.'
        elif sd.get('sd_ok')!=1:
            integrity_error='Teensy did not confirm SD footer, sync, close, and rename.'
        elif generated!=recorded or dropped!=0:
            integrity_error=f'SD footer counts disagree: attempted={generated}, recorded={recorded}, dropped={dropped}.'
        elif converted is None:
            integrity_error='No CRC-verified BACKDRV1 binary was converted.'
        elif (int(converted['attempted_samples'])!=generated or int(converted['recorded_samples'])!=recorded or
              int(converted['dropped_samples'])!=0 or int(converted['sample_index_gaps'])!=0 or
              int(converted['stop_reason'])!=0):
            integrity_error='BACKDRV1 footer, counts, sample indices, or normal stop reason failed validation.'
        elif len(self.pre_trials)!=SYNC_TRIALS or len(self.post_trials)!=SYNC_TRIALS:
            integrity_error='Both 100-trial pre-SYNC and post-SYNC must complete.'
        elif self.teensy_rx_stats['data_lines']:
            integrity_error='Unexpected online Teensy DATA rows were received; the SD-only firmware is required.'
        elif lep_diag.get('logged_count',0)<2:
            integrity_error='Insufficient Leptrino samples were logged.'
        if errors and integrity_error is None: integrity_error='; '.join(errors)
        status_code=self.stop_result.get('status') if self.stop_result else None
        status_name=STOP_STATUS_NAMES.get(status_code,'UNKNOWN')
        self.info.update({'measurement_start_datetime':self.run_started_datetime,
            'experiment_end_datetime':self.run_ended_datetime,
            'experiment_end_pc_ns':self.run_ended_ns,
            'actual_duration_s':max(0,(self.run_ended_ns-(self.run_started_ns or self.run_ended_ns))/1e9),
            'sync_post':self.post_stats,'sync_status':'complete' if self.post_stats else 'incomplete',
            'teensy_stop_result':self.stop_result,'teensy_pc_receive_stats':self.teensy_rx_stats,
            'leptrino_experiment_diagnostics':lep_diag,
            'execution_result':'completed' if integrity_error is None else 'incomplete_or_faulted',
            'stop_reason':self.stop_result.get('result') if self.stop_result else 'unknown','stop_status_name':status_name,
            'normal_end_and_save':bool(self.stop_result and self.stop_result.get('result')=='NORMAL'),
            'data_integrity':'valid' if integrity_error is None else 'incomplete_or_faulted',
            'integrity_error':integrity_error,'failure_reason':'; '.join(errors) if errors else None})
        self._write_sync_info()
        if integrity_error:
            write_basic_sync_diagnostics(self.folder,integrity_error,self.teensy_rx_stats,self.stop_result,lep_diag)
            raise RuntimeError(f'{integrity_error} Raw logs were retained in {self.folder}.')
        try:
            self._align_and_save()
        except Exception as exc:
            self.info.update({'execution_result':'sync_failed','sync_status':'failed','failure_reason':str(exc)})
            self._write_sync_info()
            raise RuntimeError(f'Raw logs retained but synchronized CSV generation failed: {exc}') from exc
        self.completed=True
        return str(self.output_csv)

    def _align_and_save(self):
        result=resync_folder(self.folder,mode='parse',output_path=self.output_csv)
        self.info.update(result['metadata'])
        self._write_sync_info()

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
    p.add_argument('--output-dir',type=Path,default=DATA_DIR)
    p.add_argument('--resync',type=Path,help='Offline-regenerate synchronized output from an existing experiment folder.')
    p.add_argument('--leptrino-time-mode',choices=('parse','read_end','robust'),default='parse')
    p.add_argument('--feedback-time',action='store_true',help='Also generate one analysis row per unique CAN feedback sequence.')
    a=p.parse_args()
    if a.resync:
        try:
            result=resync_folder(a.resync,mode=a.leptrino_time_mode,feedback_time=a.feedback_time)
            print(f"Synchronized CSV: {result['output_csv']}")
            print(f"Rows written: {result['written']}; excluded Leptrino samples: {result['excluded']}")
            if result['metadata'].get('feedback_time_csv'): print(f"Feedback-time CSV: {result['metadata']['feedback_time_csv']}")
            return 0
        except Exception as exc:
            print(f'Offline resynchronization failed: {exc}',file=sys.stderr)
            return 1
    ex=Experiment(a.teensy_port,a.leptrino_port,a.output_dir)
    try:
        print('Connected:',ex.connect())
        gui_name='experiment_gui_RFOB_control.py' if SCHEMA_ID=='RFOB002' else 'experiment_gui_RFOB_test.py' if SCHEMA_ID=='RFOB001' else 'experiment_gui_backdrive_power-off.py'
        print(f'Use {gui_name} to record a manual backdrive experiment.')
    finally: ex.close()

if __name__=='__main__': main()
