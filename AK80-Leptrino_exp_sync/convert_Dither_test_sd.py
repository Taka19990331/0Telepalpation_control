"""Validate DITHER1 SD binaries without changing the source; export raw and decoded data."""
from __future__ import annotations
import argparse
import csv
import math
from pathlib import Path
import struct

HEADER=struct.Struct('<8s7I')
ROW=struct.Struct('<8I10H3f')
FOOTER=struct.Struct('<8s5I')
MAGIC=b'DITHSD01'
END_MAGIC=b'ENDDITH1'
PHASE_POSITIVE,TX_OK,FEEDBACK_NEW,WAVE_SINE=1,2,4,8
assert (HEADER.size,ROW.size,FOOTER.size)==(36,64,28)
FIELDS=('sample_index','timestamp_us','pc_receive_timestamp_ns','dither_tick','cycle_index','dither_phase',
 'feedback_rx_timestamp_us','feedback_sequence','feedback_age_us','position_center_raw','position_command_raw',
 'position_feedback_raw','velocity_command_raw','velocity_feedback_raw','kp_raw','kd_raw','torque_ff_raw','torque_feedback_raw',
 'position_center_rad','position_command_rad','position_rad','position_command_relative_deg','position_relative_deg',
 'velocity_command_rad_s','speed_rad_s','kp_actual','kd_actual','torque_ff_nm','tau_p_est_nm','tau_d_est_nm','tau_cmd_est_nm',
 'ak_output_torque_estimate_nm','flags')

def decode(raw,lo,hi,bits): return lo+raw*(hi-lo)/((1<<bits)-1)

def parse_metadata(text):
    result={}
    for line in text.splitlines():
        line=line.removeprefix('#').strip()
        if '=' in line:
            k,v=line.split('=',1)
            if k.strip() in result: raise ValueError('Duplicate metadata key')
            result[k.strip()]=v.strip()
    return result

def convert(source:Path,destination:Path)->dict:
    source,destination=Path(source),Path(destination)
    if source.resolve()==destination.resolve(): raise ValueError('Destination must differ from source binary')
    temp=destination.with_suffix(destination.suffix+'.partial')
    metadata_path=destination.with_name(destination.stem+'_metadata.txt')
    size=source.stat().st_size
    with source.open('rb') as f:
        head=f.read(HEADER.size)
        if len(head)!=HEADER.size: raise ValueError('Truncated DITHER1 header')
        magic,version,header_bytes,record_bytes,metadata_bytes,period_us,start_us,start_epoch=HEADER.unpack(head)
        if magic!=MAGIC or version!=1 or record_bytes!=ROW.size: raise ValueError('Unsupported DITHER1 header/version/record size')
        if period_us!=500 or header_bytes!=36+metadata_bytes or metadata_bytes>65536: raise ValueError('Invalid header dimensions')
        if size<header_bytes+FOOTER.size: raise ValueError('Truncated DITHER1 file')
        metadata_text=f.read(metadata_bytes).decode('utf-8','strict')
        meta=parse_metadata(metadata_text)
        if meta.get('schema')!='DITHER1' or meta.get('firmware')!='AK80_Leptrino_Dither_test' or meta.get('format_version')!='1':
            raise ValueError('Wrong firmware/schema metadata')
        try:
            period=int(meta['period_ticks']);amplitude=int(meta['amplitude_steps']);expected=int(meta['expected_samples'])
            wave=meta['waveform'];kp=int(meta['kp_raw']);kd=int(meta['kd_raw'])
        except (KeyError,ValueError) as exc: raise ValueError('Missing/invalid dither metadata') from exc
        if period<2 or period>0xfffffffe or period%2 or not 1<=amplitude<=32767 or not 1<=expected<=0xffffffff or wave not in ('SQUARE','SINE'):
            raise ValueError('Invalid dither conditions')
        kt=float(meta.get('kt_eq','0'))
        current=math.isfinite(kt) and kt>0 and meta.get('kt_eq_source','unverified') not in ('','unverified')
        f.seek(-FOOTER.size,2)
        end_magic,recorded,dropped,attempted,end_us,reason=FOOTER.unpack(f.read(FOOTER.size))
        if end_magic!=END_MAGIC: raise ValueError('Missing DITHER1 completion footer')
        if attempted!=recorded+dropped or attempted>expected: raise ValueError('Footer sample counts disagree')
        if size!=header_bytes+recorded*ROW.size+FOOTER.size: raise ValueError('File size disagrees with footer')
        f.seek(header_bytes)
        previous_index=previous_timestamp=previous_center=None
        gaps=wraps=0
        try:
            with temp.open('x',newline='',encoding='utf-8') as out:
                writer=csv.DictWriter(out,fieldnames=FIELDS+(('i_cmd_est_a','i_fb_est_a') if current else ()))
                writer.writeheader()
                for row_number in range(recorded):
                    row=ROW.unpack(f.read(ROW.size))
                    ts,index,tick,rx,seq,age,cycle,flags,center,pc,vc,kpr,kdr,ff,pf,vf,tf,reserved,tp,td,total=row
                    if index>=attempted or (previous_index is not None and index<=previous_index): raise ValueError('Non-increasing sample index')
                    gaps+=index-(previous_index+1 if previous_index is not None else 0)
                    if tick!=index or cycle!=tick//period or tick>=expected: raise ValueError('Dither tick/cycle mismatch')
                    if previous_timestamp is not None:
                        delta=(ts-previous_timestamp)&0xffffffff
                        if not 0<delta<0x80000000: raise ValueError('Non-monotonic timestamp')
                        wraps+=ts<previous_timestamp
                    if ((ts-rx)&0xffffffff)!=age or age>20000: raise ValueError('Invalid feedback timestamp/age')
                    if any(x>4095 for x in (vc,kpr,kdr,ff,vf,tf)) or reserved or flags&~15: raise ValueError('Invalid raw field/flags')
                    if (vc,ff,kpr,kdr)!=(2047,2047,kp,kd): raise ValueError('Command fields differ from prepared command')
                    if previous_center is not None and center!=previous_center: raise ValueError('Center changed during dither')
                    if center-amplitude<0 or center+amplitude>65535: raise ValueError('Center/amplitude overflow')
                    positive=tick%period<period//2
                    if bool(flags&PHASE_POSITIVE)!=positive or bool(flags&WAVE_SINE)!=(wave=='SINE'): raise ValueError('Dither phase flags mismatch')
                    if wave=='SQUARE': offset=amplitude if positive else -amplitude
                    else:
                        value=amplitude*math.sin(2*math.pi*(tick%period)/period)
                        offset=math.floor(value+.5) if value>=0 else math.ceil(value-.5)
                    if pc!=center+offset: raise ValueError('Position command/phase mismatch')
                    if not all(math.isfinite(x) for x in (tp,td,total)): raise ValueError('Nonfinite estimate')
                    q0=decode(center,-12.5,12.5,16);qr=decode(pc,-12.5,12.5,16);q=decode(pf,-12.5,12.5,16)
                    torque=decode(tf,-32,32,12)
                    values=(index,ts,'',tick,cycle,int(positive),rx,seq,age,center,pc,pf,vc,vf,kpr,kdr,ff,tf,
                            q0,qr,q,(pc-center)*25/65535*180/math.pi,(pf-center)*25/65535*180/math.pi,
                            decode(vc,-37.5,37.5,12),decode(vf,-37.5,37.5,12),decode(kpr,0,500,12),decode(kdr,0,5,12),
                            decode(ff,-32,32,12),tp,td,total,torque,flags)
                    data=dict(zip(FIELDS,values))
                    if current: data.update(i_cmd_est_a=total/kt,i_fb_est_a=torque/kt)
                    writer.writerow(data)
                    previous_index,previous_timestamp,previous_center=index,ts,center
            gaps+=attempted-(previous_index+1 if previous_index is not None else 0)
            if gaps!=dropped: raise ValueError('Index gaps disagree with dropped samples')
        except Exception:
            temp.unlink(missing_ok=True)
            raise
    temp.replace(destination)
    metadata_path.write_text(metadata_text,encoding='utf-8')
    return dict(schema='DITHER1',recorded_samples=recorded,dropped_samples=dropped,attempted_samples=attempted,
                sample_index_gaps=gaps,timestamp_wraps=wraps,stop_reason=reason,start_timestamp_us=start_us,
                start_epoch=start_epoch,end_timestamp_us=end_us,control_period_us=period_us,metadata_file=metadata_path.name,
                metadata=meta,complete=(reason==0 and dropped==0 and attempted==expected))

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('binary',type=Path);parser.add_argument('-o','--output',required=True,type=Path)
    args=parser.parse_args()
    try: result=convert(args.binary,args.output)
    except (OSError,ValueError,struct.error) as exc: parser.exit(1,f'ERROR: {exc}\n')
    print(f"Converted {result['recorded_samples']} samples; complete={result['complete']}, dropped={result['dropped_samples']}")
if __name__=='__main__': main()
