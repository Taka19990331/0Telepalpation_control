#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Motor ID1 / three-run joint effective inertia and Stribeck identification.

Standalone reproducible analysis (requires numpy, pandas, scipy, matplotlib).

Usage:
  python MotorID1_three_run_joint_identification.py 1LSBfric2_20261105_124255.csv \
      1LSBfric2_20261105_145736.csv 1LSBfric2_20261105_152337.csv \
      --outdir MotorID1_joint_results

Physical interpretation:
    tau_fb = J_eff * acceleration + friction(omega) + model error

J_eff minimizes the squared outbound/return feedback-torque discrepancy at the
same measured motor speed (1-rad/s bins). Each *available paired run-bin* gets
one equal weight, not each of the ~300,000 autocorrelated 2-kHz samples.
J_global = sum(delta_alpha*delta_torque) / sum(delta_alpha^2).

A common Stribeck curve is subsequently fitted to the RETURN-MOTION branch
of ALL three runs in each rotational direction independently, using the same
J_global. Each returned run-bin observation contributes equally. Static Fs is
fixed to the MEDIAN last-stationary motor-feedback torque across three runs;
this is an empirical representative value, NOT constant physical breakaway.

Friction model per sign:
 tau_f = sign(omega) * (Fc + (Fs-Fc)*exp(-(abs(omega)/vs)^2) + B*abs(omega)).

The fit window, 0<=abs(speed)<21 rad/s, avoids the marked high-speed torque
rise. The region 21-25 and 25-33 rad/s is separately diagnosed, never silently
extrapolated. The <1 rad/s transition and vs are weakly identified with these
100-ms sweep data. The fit should not be used for compensation without tests.

Plots: outbound orange both signs; return blue both signs; purple static
breakaway marker common. The 1-rad/s medians are dotted, fits solid.
"""

from __future__ import annotations
import argparse
from pathlib import Path
import numpy as np
import pandas as pd
from scipy.signal import savgol_filter
from scipy.optimize import least_squares
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

J_INDEPENDENT = 0.0118484  # kg*m^2
SAVGOL_WINDOW_MS = 100
BIN_MIN_COUNT = 12
BIN_MIN = 1
BIN_MAX = 23  # inclusive for J matching
FIT_LOW, FIT_HIGH = 0, 21  # 0..20 bin inclusive, 21+ excluded
COLOR_OUT = '#E68600'
COLOR_RET = '#1976B8'
COLOR_BREAK = '#8C43A8'
COLOR_NOMINAL = '#595959'
RUN_MARKERS = ['o','s','^','D','v']


def load_csv(path: Path):
    d = pd.read_csv(path, comment='#', low_memory=False)
    required = ['time_us','phase','phase_step','speed_rad_s',
                'position_unwrapped_rad','feedback_torque_estimate_Nm',
                'target_torque_Nm']
    miss = [c for c in required if c not in d]
    if miss: raise ValueError(f'{path.name} missing columns {miss}')
    d = d.sort_values('time_us').drop_duplicates('time_us').reset_index(drop=True)
    dt = float(np.median(np.diff(d.time_us.to_numpy(float))) * 1e-6)
    if max(abs(np.diff(d.time_us)*1e-6 - dt)) > .05*dt:
        raise ValueError(f'{path.name}: irregular sampling interval')
    pos = d.position_unwrapped_rad.to_numpy(dtype=float)
    window = int(round((SAVGOL_WINDOW_MS*1e-3)/dt)) | 1
    if window<9 or window>len(d): raise ValueError('Invalid SG window')
    vsmooth = savgol_filter(pos,window,3,deriv=1,delta=dt)
    acc = savgol_filter(pos,window,3,deriv=2,delta=dt)
    return d, vsmooth, acc,dt


def get_breakaway(d,phase,sign):
    g=d[d.phase==phase].groupby('phase_step', sort=True)
    for k in range(1,64):
        if k not in g.groups or k+1 not in g.groups: continue
        z=g.get_group(k);next_z=g.get_group(k+1)
        disp=sign*(z.position_unwrapped_rad.iloc[-1]-z.position_unwrapped_rad.iloc[0])
        if np.rad2deg(disp)>1.0 and sign*next_z.speed_rad_s.median()>.5:
            prev=g.get_group(k-1)
            return {'static_step':k-1,'moving_step':k,
                    'last_static_command_Nm':float(prev.target_torque_Nm.median()),
                    'first_moving_command_Nm':float(z.target_torque_Nm.median()),
                    'last_static_feedback_abs_Nm':float(sign*prev.feedback_torque_estimate_Nm.median()),
                    'initial_angle_rad':float(prev.position_unwrapped_rad.iloc[0])}
    raise ValueError('Could not detect breakaway in phase '+str(phase))


def all_bins(paths, J_for_corrected_medians=None):
    out=[];breakaways=[];stats=[]
    for path in paths:
        run=path.stem[-6:]
        d,ws,alpha,dt=load_csv(path)
        speed=d.speed_rad_s.to_numpy(float)
        torque=d.feedback_torque_estimate_Nm.to_numpy(float)
        phase=d.phase.to_numpy()
        for direction,sign in [('positive',1),('negative',-1)]:
            bp=get_breakaway(d,1 if sign>0 else 5,sign)
            breakaways.append({'run':run,'direction':direction,**bp})
            masks={'outbound':np.isin(phase,[1,2] if sign>0 else [5,6]) &
                               (sign*ws>.45) & (sign*speed>0),
                   'return':np.isin(phase,[3,4,5] if sign>0 else [7,8]) &
                             (sign*ws>.45) & (sign*speed>0)}
            for sweep,mask in masks.items():
                for ibin in range(0,34):
                    sub=mask & (sign*speed>=ibin) & (sign*speed<ibin+1)
                    n=int(sub.sum())
                    if n<BIN_MIN_COUNT:continue
                    row={'run':run,'direction':direction,'sign':sign,
                         'sweep':sweep,'speed_bin':ibin,
                         'speed_abs_rad_s':float(np.median(sign*speed[sub])),
                         'feedback_abs_Nm':float(np.median(sign*torque[sub])),
                         'alpha_abs_rad_s2':float(np.median(sign*alpha[sub])),
                         'samples':n}
                    if J_for_corrected_medians is not None:
                        # Crucial distinction: median(tau - J*alpha), not
                        # median(tau) - J*median(alpha).
                        values = sign*(torque[sub]-J_for_corrected_medians*alpha[sub])
                        row['corrected_abs_Nm'] = float(np.median(values))
                    out.append(row)
        stats.append({'run':run,'filename':path.name,'samples':len(d),'period_us':dt*1e6,
                      'duration_s':float(d.time_us.iloc[-1]*1e-6),
                      'final_speed_rad_s':float(speed[-1]),
                      'motor_errors':int((d.motor_error!=0).sum())})
    return pd.DataFrame(out),pd.DataFrame(breakaways),pd.DataFrame(stats)


def paired_bins(bins):
    ix=['run','direction','sign','speed_bin']
    p=bins.pivot(index=ix,columns='sweep',values=['feedback_abs_Nm','alpha_abs_rad_s2'])
    p=p.dropna();p.columns=['_'.join(k) for k in p.columns]
    p=p.reset_index()
    p['delta_tau_Nm']=p.feedback_abs_Nm_outbound-p.feedback_abs_Nm_return
    p['delta_alpha_rad_s2']=p.alpha_abs_rad_s2_outbound-p.alpha_abs_rad_s2_return
    p['individual_J_eff_kg_m2']=p.delta_tau_Nm/p.delta_alpha_rad_s2
    return p


def Jleast(data):
    x=data.delta_alpha_rad_s2.to_numpy(float)
    y=data.delta_tau_Nm.to_numpy(float)
    return float(x@y/(x@x))


def Jstats(data,J):
    x=data.delta_alpha_rad_s2.to_numpy(float);y=data.delta_tau_Nm.to_numpy(float)
    return float(np.sqrt(np.mean((y-J*x)**2)))


def stribeck(v,p,Fs):
    Fc,B,vs=p
    return Fc+(Fs-Fc)*np.exp(-(np.asarray(v)/vs)**2)+B*np.asarray(v)


def fit_one(z,Fs,low=FIT_LOW,high=FIT_HIGH):
    q=z[(z.speed_bin>=low)&(z.speed_bin<high)].copy()
    if len(q)<15:raise ValueError('insufficient fit bins')
    x=q.speed_abs_rad_s.to_numpy(float)
    y=q.corrected_abs_Nm.to_numpy(float)
    # Only the dynamic points of the return sweeps appear here.
    lower=np.array([-.5,0.,.03]);upper=np.array([Fs,.15,20.])
    best=None
    for v0 in (.035,.07,.15,.3,.6,1,2,4,9):
        for fc0 in (.12,.16,.19,.24):
            p0=[min(Fs-1e-6,fc0),.0015,v0]
            op=least_squares(lambda p:stribeck(x,p,Fs)-y,p0,bounds=(lower,upper),
                             max_nfev=1800,xtol=1e-11,ftol=1e-11,gtol=1e-11)
            err=float(np.dot(op.fun,op.fun))
            if best is None or err<best[0]:best=(err,op)
    sse,op=best
    pred=stribeck(x,op.x,Fs)
    yy=float(np.sum((y-y.mean())**2))
    info={'Fs_Nm':Fs,'Fc_Nm':float(op.x[0]),'B_Nm_s_rad':float(op.x[1]),
          'vs_rad_s':float(op.x[2]),'n_run_bins':len(q),
          'RMSE_Nm':float(np.sqrt(sse/len(q))),
          'R2':float(1-sse/yy) if yy>0 else np.nan,
          'vs_low_resolution':bool(op.x[2]<0.5)}
    return op.x,info


def setup():
    plt.rcParams.update({'font.size':10.0,'axes.titlesize':11.7,'axes.labelsize':10.2,
                         'legend.fontsize':8.7,'axes.spines.top':False,'axes.spines.right':False,
                         'axes.grid':True,'grid.alpha':.22,'savefig.dpi':180})


def plot_J(paired,J,jcommon,out):
    fig,axes=plt.subplots(2,1,figsize=(10.6,8.2),sharex=True,constrained_layout=True)
    runs=sorted(paired.run.unique())
    for ax,direction in zip(axes,['positive','negative']):
        for i,r in enumerate(runs):
            z=paired[(paired.run==r)&(paired.direction==direction)].sort_values('speed_bin')
            ax.plot(z.speed_bin+.5,z.individual_J_eff_kg_m2,
                    marker=RUN_MARKERS[i],ms=4.4,lw=1.6,
                    color=[COLOR_OUT,COLOR_RET,'#638B66'][i],label=f'Run {r}')
        ax.axhline(J_INDEPENDENT,color=COLOR_NOMINAL,ls='--',lw=1.5,label='Prior J = 0.0118484')
        ax.axhline(J,color='#894A9F',ls='-',lw=1.8,label=f'All-bins J_eff = {J:.6f}')
        ax.axhline(jcommon,color='#3D8C8A',ls=':',lw=1.8,label=f'Common-range J_eff = {jcommon:.6f}')
        ax.set_ylabel('J_eff by 1 rad/s bin (kg m²)')
        ax.set_title(direction.capitalize()+' rotation',loc='left',weight='bold')
        ax.set_ylim(.0055,.0155)
    axes[0].legend(frameon=False,ncol=2,loc='upper left')
    axes[1].set_xlabel('Absolute measured speed |ω| (rad/s)')
    axes[1].set_xlim(1,24);axes[1].set_xticks(np.arange(1.5,24.5,2))
    fig.suptitle('Three-run matched-speed inertia estimation',fontsize=13,weight='bold')
    fig.savefig(out,bbox_inches='tight');plt.close(fig)


def plot_residual(paired,J,jcommon,out):
    fig,axes=plt.subplots(1,2,figsize=(13,4.9),constrained_layout=True)
    pairs=[(J_INDEPENDENT,'Prior mechanical J',COLOR_NOMINAL,'--'),
           (J,'Pooled J_eff','#894A9F','-'),
           (jcommon,'Common-range J_eff','#3D8C8A',':')]
    for ax,dr in zip(axes,['positive','negative']):
        z=paired[paired.direction==dr].copy()
        for jj,label,color,ls in pairs:
            z['res']=z.delta_tau_Nm-jj*z.delta_alpha_rad_s2
            means=z.groupby('speed_bin').res.apply(lambda v:np.sqrt(np.mean(v**2)))
            ax.plot(means.index+.5,means.to_numpy(),color=color,ls=ls,lw=2,
                    label=label)
        ax.set_xlabel('Absolute speed |ω| (rad/s)')
        ax.set_ylabel('RMS residual per speed bin (Nm)')
        ax.set_title(dr.capitalize()+' rotation',loc='left')
        ax.set_xlim(1,24)
    axes[0].legend(frameon=False)
    fig.suptitle('Outbound−return torque mismatch after inertia correction',fontsize=13)
    fig.savefig(out,bbox_inches='tight');plt.close(fig)


def plot_return(bins,bps,models,Fs,output,full=False):
    runs=sorted(bins.run.unique())
    fig,axes=plt.subplots(1,2,figsize=(14.8,5.7),constrained_layout=True)
    maxx=33 if full else 26
    for ax,dr in zip(axes,['positive','negative']):
        sub=bins[(bins.sweep=='return')&(bins.direction==dr)]
        for i,run in enumerate(runs):
            z=sub[sub.run==run].sort_values('speed_bin')
            ax.plot(z.speed_abs_rad_s,z.corrected_abs_Nm,
                    color=COLOR_RET,alpha=[.54,.78,1.][i],linestyle=':',
                    marker=RUN_MARKERS[i],markerfacecolor='white',markersize=4,
                    lw=1.9,label=f'Run {run}: 1 rad/s medians')
        sg=np.linspace(0,maxx,800)
        fstr=stribeck(sg,models[dr],Fs[dr])
        keep=sg<=FIT_HIGH
        ax.plot(sg[keep],fstr[keep],color=COLOR_RET,ls='-',lw=2.9,
                label='Joint Stribeck (fit 0−21 rad/s)')
        if full:ax.plot(sg[~keep],fstr[~keep],ls='--',alpha=.55,color=COLOR_RET,lw=1.7,label='Extrapolation (not fitted)')
        bs=bps[bps.direction==dr]
        ax.scatter(np.zeros(len(bs)),bs.last_static_feedback_abs_Nm.to_numpy(),
                   c=COLOR_BREAK,marker='D',s=40,zorder=9,label='Breakaway: 3 static feedback values')
        ax.axvspan(FIT_HIGH,maxx,color='#E68600',alpha=.06,label='High-speed, excluded')
        ax.set_xlabel('Absolute motor speed |ω| (rad/s)')
        ax.set_ylabel('Inertia-corrected friction magnitude (Nm)')
        ax.set_title(dr.capitalize()+ ' rotation',loc='left',weight='bold')
        ax.set_xlim(-.2,maxx)
        ax.set_ylim(0,.64 if not full else 1.8)
    axes[0].legend(frameon=False,fontsize=8.3,loc='upper left')
    fig.suptitle('Motor ID1 | return-branch common Stribeck fit (3 runs; J_eff pooled)',fontsize=13.2,weight='bold')
    fig.savefig(output,bbox_inches='tight');plt.close(fig)


def plot_signed(bins,bps,models,Fs,out):
    fig,ax=plt.subplots(figsize=(12.4,6.4),constrained_layout=True)
    runs=sorted(bins.run.unique())
    for dr,sign,style in [('positive',1,'o'),('negative',-1,'^')]:
        for i,run in enumerate(runs):
            z=bins[(bins.run==run)&(bins.direction==dr)&(bins.sweep=='return')].sort_values('speed_bin')
            ax.plot(sign*z.speed_abs_rad_s,sign*z.corrected_abs_Nm,
                    color=COLOR_RET,alpha=[.52,.76,1.0][i],lw=1.7,
                    marker=style,markerfacecolor='white',markersize=3.3,ls=':',
                    label=f'Return {dr} {run}: 1 rad/s bin medians')
        speed=np.linspace(.0001,FIT_HIGH,700)
        ax.plot(sign*speed,sign*stribeck(speed,models[dr],Fs[dr]),
                ls='-',lw=2.9,color=COLOR_RET,label=f'Stribeck {dr}')
        bs=bps[bps.direction==dr]
        ax.scatter(np.zeros(len(bs)),sign*bs.last_static_feedback_abs_Nm,
                   marker='D',s=41,c=COLOR_BREAK,zorder=10)
    ax.axvline(0,color='#666',lw=.9);ax.axhline(0,color='#666',lw=.9)
    ax.set_xlim(-26,26);ax.set_ylim(-.61,.61)
    ax.axvspan(21,26,color=COLOR_OUT,alpha=.07)
    ax.axvspan(-26,-21,color=COLOR_OUT,alpha=.07)
    ax.set_xlabel('Signed motor speed ω (rad/s)')
    ax.set_ylabel('Signed inertia-corrected feedback torque (Nm)')
    ax.set_title('One common model per rotation direction; 3 repeats',loc='left',weight='bold')
    ax.legend(ncol=2,fontsize=8.1,frameon=False,loc='upper left')
    fig.savefig(out,bbox_inches='tight');plt.close(fig)


def plot_compare_fit_regions(bins,bins_alt,bps,Fs,Js,out):
    fig,axs=plt.subplots(2,2,figsize=(13.5,9.0),constrained_layout=True)
    for row,dr in enumerate(['positive','negative']):
        sub=bins[(bins.sweep=='return')&(bins.direction==dr)]
        for col,(name,J) in enumerate(Js):
            ax=axs[row,col]
            x=sub.copy() if col==0 else bins_alt[(bins_alt.sweep=='return')&(bins_alt.direction==dr)].copy()
            for k,run in enumerate(sorted(x.run.unique())):
                z=x[x.run==run].sort_values('speed_bin')
                ax.plot(z.speed_abs_rad_s,z.corrected_abs_Nm,color=COLOR_RET,
                        linestyle=':',marker=RUN_MARKERS[k],markersize=3,
                        alpha=[.52,.76,1][k],lw=1.4,label=f'{run} medians')
            for high,c,ls in [(21,'#214A86','-'),(25,COLOR_OUT,'-')]:
                zz=x[x.speed_bin<high]
                p,_=fit_one(zz,Fs[dr],0,high)
                w=np.linspace(0,high,450)
                ax.plot(w,stribeck(w,p,Fs[dr]),color=c,ls=ls,lw=2.2,
                        label=f'Stribeck fit < {high} rad/s')
            ax.set_xlim(0,27);ax.set_ylim(0,.64)
            ax.set_xlabel('Absolute speed (rad/s)')
            ax.set_ylabel('Corrected return feedback (Nm)')
            ax.set_title(f'{dr.capitalize()} | {name}',loc='left')
            if row==0 and col==0:ax.legend(frameon=False,fontsize=7.7)
    fig.suptitle('Sensitivity: J correction and speed-fit ceiling alter the model',fontsize=13)
    fig.savefig(out,bbox_inches='tight');plt.close(fig)


def fit_symmetric_common(b,bp,vs_nominal=0.20,hi=FIT_HIGH):
    """ONE model shared by both signs AND all runs.

    Static Fs is six-run-direction breakaway median. vs is fixed as a nominal
    value: data cannot distinguish values appreciably below ~0.2 rad/s.
    """
    Fs=float(bp.last_static_feedback_abs_Nm.median())
    z=b[(b.sweep=='return')&(b.speed_bin<hi)].copy()
    x=z.speed_abs_rad_s.to_numpy(float);y=z.corrected_abs_Nm.to_numpy(float)
    e=np.exp(-(x/vs_nominal)**2)
    A=np.column_stack((1-e,x))
    from scipy.optimize import lsq_linear
    opt=lsq_linear(A,y-Fs*e,bounds=([-0.5,0],[Fs,0.15]))
    Fc,B=opt.x
    yh=Fc+(Fs-Fc)*e+B*x
    ss=np.sum((y-yh)**2);var=np.sum((y-y.mean())**2)
    return dict(model='symmetric_both_directions',Fs_Nm=Fs,Fc_Nm=float(Fc),
                B_Nm_s_rad=float(B),vs_rad_s=vs_nominal,
                vs_fixed_not_identifiable=True,fit_high_rad_s=hi,n_run_bins=len(z),
                RMSE_Nm=float(np.sqrt(ss/len(z))),R2=float(1-ss/var))


def plot_symmetric(b,bp,coeff,out):
    fig,ax=plt.subplots(figsize=(12.1,6.2),constrained_layout=True)
    runs=sorted(b.run.unique())
    for direction,sign,marker in [('positive',1,'o'),('negative',-1,'^')]:
        for i,r in enumerate(runs):
            z=b[(b.run==r)&(b.direction==direction)&(b.sweep=='return')].sort_values('speed_bin')
            ax.plot(sign*z.speed_abs_rad_s,sign*z.corrected_abs_Nm,ls=':',
                    color=COLOR_RET,alpha=[.50,.75,1.0][i],lw=1.6,
                    marker=marker,markersize=3.4,markerfacecolor='white',
                    label=f'Return {direction} {r} (1 rad/s medians)')
    om=np.linspace(.0001,FIT_HIGH,800)
    p=[coeff['Fc_Nm'],coeff['B_Nm_s_rad'],coeff['vs_rad_s']]
    curve=stribeck(om,p,coeff['Fs_Nm'])
    for sign in (1,-1):
        ax.plot(sign*om,sign*curve,color=COLOR_RET,lw=3.,ls='-',
                label='One symmetric Stribeck model' if sign==1 else None)
    for dr,sign in [('positive',1),('negative',-1)]:
        fs=bp[bp.direction==dr].last_static_feedback_abs_Nm.to_numpy()
        ax.scatter(np.zeros(len(fs)),sign*fs,marker='D',s=47,
                   c=COLOR_BREAK,zorder=8)
    ax.axvspan(-26,-21,color=COLOR_OUT,alpha=.07)
    ax.axvspan(21,26,color=COLOR_OUT,alpha=.07)
    ax.axhline(0,color='#777',lw=.7);ax.axvline(0,color='#777',lw=.7)
    ax.set_xlabel('Signed speed ω (rad/s)');ax.set_ylabel('Signed corrected feedback torque (Nm)')
    ax.set_xlim(-26,26);ax.set_ylim(-.62,.62)
    ax.set_title('Single symmetric Stribeck model for all three runs and both directions',loc='left')
    ax.legend(frameon=False,fontsize=8.0,ncol=2,loc='upper left')
    fig.savefig(out,bbox_inches='tight');plt.close(fig)


def profile_vs(b,bp,output):
    from scipy.optimize import lsq_linear
    ss=[]
    vs_grid=np.geomspace(.03,1.4,75)
    fig,ax=plt.subplots(figsize=(9.5,5.0),constrained_layout=True)
    styles=[('symmetric','black'),('positive',COLOR_RET),('negative',COLOR_OUT)]
    for dr,color in styles:
        q=b[(b.sweep=='return')&(b.speed_bin<FIT_HIGH)]
        if dr!='symmetric':q=q[q.direction==dr]
        Fs=float(bp.last_static_feedback_abs_Nm.median()) if dr=='symmetric' else float(bp[bp.direction==dr].last_static_feedback_abs_Nm.median())
        x=q.speed_abs_rad_s.to_numpy();y=q.corrected_abs_Nm.to_numpy()
        rms=[]
        for vs in vs_grid:
            e=np.exp(-(x/vs)**2)
            A=np.column_stack((1-e,x))
            opt=lsq_linear(A,y-Fs*e,bounds=([-0.5,0],[Fs,.15]))
            yh=A@opt.x+Fs*e
            err=float(np.sqrt(np.mean((y-yh)**2)))
            ss.append({'direction_scope':dr,'vs_test_rad_s':vs,'RMSE_Nm':err,
                       'Fc_Nm':opt.x[0],'B_Nm_s_rad':opt.x[1]})
            rms.append(err)
        ax.semilogx(vs_grid,np.asarray(rms)*1000,ls='-',lw=2.1,color=color,label=dr.capitalize())
    ax.axvline(.2,color='#888',ls=':',lw=1.3,label='0.2 rad/s nominal')
    ax.set_xlabel('Assumed Stribeck vs (rad/s), logarithmic')
    ax.set_ylabel('Best attainable fit RMSE (mNm)')
    ax.set_title('Transition speed is not identifiable: broad near-flat error plateau',loc='left')
    ax.legend(frameon=False)
    fig.savefig(output,bbox_inches='tight');plt.close(fig)
    return pd.DataFrame(ss)


def s_loco(b,bp):
    res=[]
    for run in sorted(b.run.unique()):
        for dr in ['positive','negative']:
            train=b[(b.sweep=='return')&(b.direction==dr)&(b.run!=run)]
            test=b[(b.sweep=='return')&(b.direction==dr)&(b.run==run)&(b.speed_bin<FIT_HIGH)]
            Fs=float(bp[(bp.direction==dr)&(bp.run!=run)].last_static_feedback_abs_Nm.median())
            pp,info=fit_one(train,Fs)
            pred=stribeck(test.speed_abs_rad_s.to_numpy(),pp,Fs)
            overlap=test[test.speed_bin>=max(FIT_LOW,int(train.speed_bin.min()))]
            pred_overlap=stribeck(overlap.speed_abs_rad_s.to_numpy(),pp,Fs)
            res.append({'heldout_run':run,'direction':dr,
                        'n_holdout_run_bins':len(test),'Fs_train_median_Nm':Fs,
                        'Fc_fit_Nm':pp[0],'B_fit_Nm_s_rad':pp[1],
                        'vs_fit_rad_s':pp[2],
                        'RMSE_holdout_all_Nm':float(np.sqrt(np.mean(np.square(pred-test.corrected_abs_Nm.to_numpy())))),
                        'n_overlap_bins':len(overlap),'overlap_min_bin':int(overlap.speed_bin.min()),
                        'RMSE_holdout_overlap_Nm':float(np.sqrt(np.mean(np.square(pred_overlap-overlap.corrected_abs_Nm.to_numpy()))))})
    return pd.DataFrame(res)


def main():
    ap=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('csv',type=Path,nargs='+',help='Three Motor ID1 CSV logs')
    ap.add_argument('--outdir',type=Path,default=Path('MotorID1_joint_results'))
    a=ap.parse_args()
    if len(a.csv)!=3:ap.error('Exactly 3 sweep CSVs required')
    a.outdir.mkdir(parents=True,exist_ok=True)
    setup()
    b,bp,info=all_bins(a.csv)
    p=paired_bins(b)
    valid=p[(p.speed_bin>=BIN_MIN)&(p.speed_bin<=BIN_MAX)].copy()
    common=valid[(valid.speed_bin>=12)&(valid.speed_bin<=23)].copy()
    J=Jleast(valid)
    Jcommon=Jleast(common)
    # Re-bin median of *samplewise* corrected torque for a nonlinear-robust estimate.
    b,bp,info=all_bins(a.csv,J_for_corrected_medians=J)
    b_alt,_,_=all_bins(a.csv,J_for_corrected_medians=Jcommon)
    Fs={di:float(bp[bp.direction.eq(di)].last_static_feedback_abs_Nm.median()) for di in ['positive','negative']}
    models={};fits=[]
    for dr in ['positive','negative']:
        z=b[(b.sweep=='return')&(b.direction==dr)].copy()
        for high in (FIT_HIGH,25,33):
            coeff,meta=fit_one(z,Fs[dr],FIT_LOW,high)
            fits.append({'direction':dr,'fit_low_rad_s':FIT_LOW,'fit_high_rad_s':high,
                         'J_correction_kg_m2':J,**meta})
            if high==FIT_HIGH:models[dr]=coeff
    pooled=[]
    for label,z in [('all_available_1_23',valid),('common_12_23',common)]:
        for grouping,zz in [('both',z)]+[(dr,z[z.direction.eq(dr)]) for dr in ['positive','negative']]:
            pooled.append({'set':label,'direction':grouping,'n_pairs':len(zz),
                           'J_LS_kg_m2':Jleast(zz),'rms_at_J_physical_Nm':Jstats(zz,J_INDEPENDENT),
                           'rms_at_J_global_Nm':Jstats(zz,J),'rms_at_J_common_Nm':Jstats(zz,Jcommon)})
    loocv=[]
    for run in sorted(valid.run.unique()):
        train=valid[valid.run.ne(run)];test=valid[valid.run.eq(run)]
        jtrain=Jleast(train)
        loocv.append({'heldout_run':run,'J_from_other_two_kg_m2':jtrain,
                      'heldout_rms_at_J_trained_Nm':Jstats(test,jtrain),
                      'heldout_rms_at_J_independent_Nm':Jstats(test,J_INDEPENDENT),
                      'heldout_n_pairs':len(test)})
    for name,df in [('all_binned_outbound_return.csv',b),('matched_pairs_J.csv',p),
                    ('breakaway_by_run.csv',bp),('log_summary.csv',info),
                    ('J_fit_summary.csv',pd.DataFrame(pooled)),
                    ('J_leave_one_trial_out.csv',pd.DataFrame(loocv)),
                    ('Stribeck_model_coefficients.csv',pd.DataFrame(fits))]:
        df.to_csv(a.outdir/name,index=False,float_format='%.9g')
    plot_J(valid,J,Jcommon,a.outdir/'01_J_eff_vs_speed.png')
    plot_residual(valid,J,Jcommon,a.outdir/'02_J_fit_residuals.png')
    plot_return(b,bp,models,Fs,a.outdir/'03_common_Stribeck_by_direction.png')
    plot_signed(b,bp,models,Fs,a.outdir/'04_common_Stribeck_signed.png')
    plot_return(b,bp,models,Fs,a.outdir/'05_high_speed_mismatch.png',full=True)
    plot_compare_fit_regions(b,b_alt,bp,Fs,[('Pooled J_eff',J),('Common-range J_eff',Jcommon)],a.outdir/'06_model_sensitivity.png')
    symmetric=fit_symmetric_common(b,bp,vs_nominal=.20)
    pd.DataFrame([symmetric]).to_csv(a.outdir/'Symmetric_Stribeck_model.csv',index=False)
    plot_symmetric(b,bp,symmetric,a.outdir/'07_symmetric_single_Stribeck.png')
    vprofile=profile_vs(b,bp,a.outdir/'08_vs_identifiability.png')
    vprofile.to_csv(a.outdir/'Stribeck_vs_profile.csv',index=False)
    s_loco(b,bp).to_csv(a.outdir/'Stribeck_leave_one_trial_out.csv',index=False)
    notes=[
        'Motor ID1 three-run joint analysis',
        f'J pooled 116? actual {len(valid)} usable run/direction/speed-bin pairs: {J:.9f} kg*m^2',
        f'J strictly common 12-23 rad/s {len(common)} pairs: {Jcommon:.9f} kg*m^2',
        f'J independent reference: {J_INDEPENDENT:.9f} kg*m^2',
        f'RMS hysteresis, prior J: {Jstats(valid,J_INDEPENDENT):.6f} Nm',
        f'RMS hysteresis, pooled J: {Jstats(valid,J):.6f} Nm',
        'Each paired speed bin is equally weighted; positive and negative have different low-speed coverage.',
        'Phase filters: + outbound [1,2], + return [3,4,5], - outbound [5,6], - return [7,8].',
        'Angle acceleration SG second derivative of unwrapped position, 100ms window.',
        'J is empirical torque-feedback scale, not necessarily physical inertia.',
        'Fs is median last stationary motor feedback, independent between + and - and varying among runs.',
        'Common Stribeck per rotation sign: F=Fc+(Fs-Fc)exp(-(v/vs)^2)+B*v, v=abs(omega).',
        f'Primary Stribeck fit on all 3 return sweeps, speed bins {FIT_LOW}..{FIT_HIGH-1} rad/s.',
        'Very low speed Stribeck transition not resolved; fitted vs <0.5 is not a precise physical estimate.',
        'High-speed (>20 rad/s) torque rises rapidly and does not behave as a simple Stribeck law.',
        'Run-to-run static friction differs significantly; a universal static Fs is a representative anchor, not law.',
        'Torque is the driver internal FEEDBACK estimate, not an external true torque sensor.',
        'Two runs end with STOP_UNCONFIRMED; no post-stop low speed samples for reverse direction.',
        '', 'Symmetric common Stribeck model (fixed vs engineering choice, not identified):',
        str(symmetric),
        '', 'Stribeck primary fit parameters:']
    for row in fits:
        if row['fit_high_rad_s']==FIT_HIGH:
            notes.append(f"{row['direction']}: Fs={row['Fs_Nm']:.6f} Fc={row['Fc_Nm']:.6f} B={row['B_Nm_s_rad']:.7f} vs={row['vs_rad_s']:.5f}, R2={row['R2']:.4f}, RMSE={row['RMSE_Nm']:.5f}, n={row['n_run_bins']}")
    notes+=['', 'Leave-one-trial-out J validation:']
    for row in loocv:
        notes.append(str(row))
    (a.outdir/'README_analysis.txt').write_text('\n'.join(notes)+'\n',encoding='utf-8')
    print('\n'.join(notes))
    return 0

if __name__=='__main__':
    raise SystemExit(main())
