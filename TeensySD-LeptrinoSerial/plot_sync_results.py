"""Create dependency-free SVG diagnostics for a completed sync run."""
import csv, math
from pathlib import Path

W,H=1000,560
def csv_rows(path):
    with path.open(newline='',encoding='utf-8-sig') as f:
        return list(csv.DictReader(line for line in f if not line.startswith('#')))
def esc(s): return str(s).replace('&','&amp;').replace('<','&lt;').replace('>','&gt;')
def chart(path,title,xlabel,ylabel,series):
    good=[]
    for name,points,color in series:
        pts=[(float(x),float(y)) for x,y in points if math.isfinite(float(x)) and math.isfinite(float(y))]
        if pts: good.append((name,pts,color))
    if not good: return
    xs=[x for _,p,_ in good for x,_ in p]; ys=[y for _,p,_ in good for _,y in p]
    xmin,xmax=min(xs),max(xs); ymin,ymax=min(ys),max(ys)
    if xmin==xmax: xmax=xmin+1
    if ymin==ymax: ymin-=.5; ymax+=.5
    padx=(xmax-xmin)*.02; pady=(ymax-ymin)*.08; xmin-=padx;xmax+=padx;ymin-=pady;ymax+=pady
    left,right,top,bottom=90,35,75,90; pw,ph=W-left-right,H-top-bottom
    X=lambda x:left+(x-xmin)*pw/(xmax-xmin)
    Y=lambda y:top+ph-(y-ymin)*ph/(ymax-ymin)
    parts=[f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">',
           '<rect width="100%" height="100%" fill="white"/>',
           f'<text x="{W/2}" y="36" text-anchor="middle" font-family="sans-serif" font-size="22">{esc(title)}</text>']
    for i in range(6):
        v=ymin+(ymax-ymin)*i/5; y=Y(v)
        parts += [f'<line x1="{left}" y1="{y:.1f}" x2="{W-right}" y2="{y:.1f}" stroke="#ddd"/>',
                  f'<text x="{left-12}" y="{y+5:.1f}" text-anchor="end" font-family="sans-serif" font-size="12">{v:.4g}</text>']
        xv=xmin+(xmax-xmin)*i/5; x=X(xv)
        parts += [f'<line x1="{x:.1f}" y1="{top}" x2="{x:.1f}" y2="{H-bottom}" stroke="#eee"/>',
                  f'<text x="{x:.1f}" y="{H-bottom+22}" text-anchor="middle" font-family="sans-serif" font-size="12">{xv:.4g}</text>']
    parts += [f'<line x1="{left}" y1="{top}" x2="{left}" y2="{H-bottom}" stroke="#333"/>',
              f'<line x1="{left}" y1="{H-bottom}" x2="{W-right}" y2="{H-bottom}" stroke="#333"/>',
              f'<text x="{W/2}" y="{H-20}" text-anchor="middle" font-family="sans-serif" font-size="15">{esc(xlabel)}</text>',
              f'<text transform="translate(22 {H/2}) rotate(-90)" text-anchor="middle" font-family="sans-serif" font-size="15">{esc(ylabel)}</text>']
    ly=56
    for name,pts,color in good:
        coords=' '.join(f'{X(x):.1f},{Y(y):.1f}' for x,y in pts)
        parts.append(f'<polyline fill="none" stroke="{color}" stroke-width="1.5" points="{coords}"/>')
        parts.append(f'<text x="{left}" y="{ly}" font-family="sans-serif" font-size="13" fill="{color}">{esc(name)}</text>'); ly+=18
    parts.append('</svg>')
    path.write_text('\n'.join(parts),encoding='utf-8')

def generate(folder):
    folder=Path(folder); created=[]
    pre=csv_rows(folder/'sync_pre.csv'); post=csv_rows(folder/'sync_post.csv') if (folder/'sync_post.csv').exists() else []
    all_sync=[(name,rows) for name,rows in (('pre',pre),('post',post)) if rows]
    if pre:
        pts=[(int(r['trial_index']),int(r['rtt_ns'])/1e6) for r in pre]
        chart(folder/'sync_rtt.svg','SYNC round-trip time','Trial','RTT (ms)',[('pre',pts,'#1769aa')]);created.append('sync_rtt.svg')
        points=[(int(r['trial_index']),int(r['offset_ns'])/1e6) for r in pre]
        chart(folder/'sync_offset.svg','SYNC PC-Teensy offset','Trial','Offset (ms)',[('pre',points,'#8e44ad')]);created.append('sync_offset.svg')
        vals=[float(r['rtt_ns'])/1e6 for r in pre]; bins=20; lo=min(vals); hi=max(vals)
        if hi<=lo: hi=lo+1
        counts=[0]*bins
        for v in vals: counts[min(bins-1,int((v-lo)/(hi-lo)*bins))]+=1
        chart(folder/'sync_rtt_hist.svg','SYNC RTT distribution','RTT bin index','Trials',[('count',list(enumerate(counts)),'#d35400')]);created.append('sync_rtt_hist.svg')
    tpath=folder/'teensy_synced.csv'; lpath=folder/'leptrino_synced.csv'
    tr=csv_rows(tpath) if tpath.exists() else []; lr=csv_rows(lpath) if lpath.exists() else []
    if len(tr)>1:
        pts=[(i,(int(tr[i]['timestamp_us_unwrapped'])-int(tr[0]['timestamp_us_unwrapped']))/1000) for i in range(1,len(tr))]
        intervals=[(i, (int(tr[i]['timestamp_us_unwrapped'])-int(tr[i-1]['timestamp_us_unwrapped']))) for i in range(1,len(tr))]
        chart(folder/'teensy_sample_interval.svg','Teensy sample intervals','Sample','Interval (us)',[('Teensy',intervals,'#2e8b57')]);created.append('teensy_sample_interval.svg')
        signals=[]
        for field,color in [('sine_1Hz','#1769aa'),('sine_10Hz','#d35400'),('sine_50Hz','#8e44ad'),('square_1Hz','#2e8b57')]:
            signals.append((field,[(float(r['time_common_s']),float(r[field])) for r in tr],color))
        chart(folder/'teensy_signals.svg','Teensy synthetic signals','Common time (s)','Amplitude',signals);created.append('teensy_signals.svg')
    if len(lr)>1:
        li=[(i,(int(lr[i]['time_pc_ns'])-int(lr[i-1]['time_pc_ns']))/1000) for i in range(1,len(lr))]
        chart(folder/'leptrino_receive_interval.svg','Leptrino PC receive intervals','Sample','Interval (us)',[('Leptrino',li,'#1769aa')]);created.append('leptrino_receive_interval.svg')
        delta=[(float(r['time_common_s']),(int(r['time_pc_ns'])-int(r['timestamp_pc_est_ns']))/1e6) for r in lr]
        chart(folder/'leptrino_receive_sensor_delta.svg','Leptrino receive vs sensor estimate','Common time (s)','Receive - estimated (ms)',[('delta',delta,'#c0392b')]);created.append('leptrino_receive_sensor_delta.svg')
        force=[]
        for field,color in zip(('Fx_N','Fy_N','Fz_N','Mx_Nm','My_Nm','Mz_Nm'),('#1769aa','#d35400','#2e8b57','#8e44ad','#c0392b','#555')):
            force.append((field,[(float(r['time_common_s']),float(r[field])) for r in lr],color))
        chart(folder/'leptrino_axes.svg','Leptrino six-axis data','Common time (s)','Force (N) / moment (Nm)',force);created.append('leptrino_axes.svg')
    sync=csv_rows(folder/'synchronized.csv') if (folder/'synchronized.csv').exists() else []
    if sync:
        vals=[]
        for field,color in [('teensy_sine_1Hz','#1769aa'),('teensy_sine_10Hz','#d35400'),('teensy_sine_50Hz','#8e44ad'),('Fx_N','#2e8b57'),('Fy_N','#c0392b'),('Fz_N','#555')]:
            vals.append((field,[(float(r['time_common_s']),float(r[field])) for r in sync],color))
        chart(folder/'synchronized_series.svg','Synchronized sensor and Teensy signals','Common time (s)','Amplitude / force',vals);created.append('synchronized_series.svg')
    return created

if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('folder',type=Path);a=p.parse_args()
    print('Generated: '+', '.join(generate(a.folder)))
