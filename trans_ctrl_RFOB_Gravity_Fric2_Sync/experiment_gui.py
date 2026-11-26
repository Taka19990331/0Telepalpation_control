"""Tkinter front end for experiment.Experiment."""
from __future__ import annotations
import queue, threading, tkinter as tk
from tkinter import messagebox, ttk
from pathlib import Path
import experiment


class ExperimentGUI:
    def __init__(self, root):
        self.root=root; root.title('Teensy + Leptrino Experiment'); root.geometry('980x700')
        self.api=experiment.Experiment(); self.events=queue.Queue(); self.busy=False; self.closing=False
        self.completion_announced=False
        self.status=tk.StringVar(value='Connecting to Teensy and Leptrino…')
        self.detail=tk.StringVar(value='Motor communication is OFF. SD recording is OFF.')
        self.sensor=tk.StringVar(value='Leptrino: connecting…')
        self.output=tk.StringVar(value='Output: —')
        top=ttk.Frame(root,padding=12); top.pack(fill='both',expand=True)
        ttk.Label(top,text='Synchronized Experiment',font=('Segoe UI',18,'bold')).pack(anchor='w')
        ttk.Label(top,textvariable=self.status,font=('Segoe UI',12,'bold')).pack(anchor='w',pady=(10,2))
        ttk.Label(top,textvariable=self.detail).pack(anchor='w')
        buttons=ttk.Frame(top); buttons.pack(fill='x',pady=12)
        self.buttons=[]
        for label,callback in (
            ('Communication ON',self.communication_on),('Start Gravity Mode',self.gravity),
            ('Zero Calibration',self.tare),('Start Experiment',self.start),
            ('Controller & Communication OFF',self.stop_and_fetch)):
            b=ttk.Button(buttons,text=label,command=callback); b.pack(side='left',padx=(0,7)); self.buttons.append(b)
        ttk.Label(top,textvariable=self.sensor).pack(anchor='w',pady=(4,2))
        self.canvas=tk.Canvas(top,height=310,background='#111827',highlightthickness=0)
        self.canvas.pack(fill='both',expand=True,pady=5)
        ttk.Label(top,textvariable=self.output,wraplength=930).pack(anchor='w',pady=4)
        self.log=tk.Text(top,height=6,state='disabled',wrap='word'); self.log.pack(fill='x',pady=(3,0))
        self._action('Connect',self.api.connect,lambda r:self.status.set('Connected: Teensy RFOBFR3; Leptrino acquisition running'))
        root.protocol('WM_DELETE_WINDOW',self.close)
        root.after(200,self.poll)

    def message(self,text):
        self.log.configure(state='normal'); self.log.insert('end',str(text)+'\n'); self.log.see('end'); self.log.configure(state='disabled')

    def _action(self,name,fn,done=None):
        if self.busy: return
        self.busy=True; self.status.set(name+'…')
        for b in self.buttons: b.configure(state='disabled')
        def run():
            try: self.events.put((name,fn(),done,None))
            except Exception as exc: self.events.put((name,None,done,exc))
        threading.Thread(target=run,name='GUI action',daemon=True).start()

    def communication_on(self):
        self._action('Starting motor communication',self.api.communication_on,
                     lambda r:self.detail.set(f'Communication OK | M1 RX {r["m1_rx"]} | M2 RX {r["m2_rx"]} | motors enabled in zero-torque mode'))

    def gravity(self):
        self._action('Starting gravity-only control',self.api.start_gravity_mode,
                     lambda r:self.detail.set('Gravity mode active | KR1=0 KR2=0 KF1=0 KF2=0 | SD recording OFF'))

    def tare(self):
        self._action('Averaging recent Leptrino samples',self.api.zero_calibration,
                     lambda r:self.message('Zero offset (Fx,Fy,Fz,Mx,My,Mz): '+', '.join(f'{x:+.6g}' for x in r)))

    def start(self):
        self.completion_announced=False
        self._action('Starting synchronized experiment',self.api.start_experiment,
                     lambda r:(self.output.set('Output: '+r),self.message('Experiment started; Teensy controls the 15 s mode transitions.')))

    def stop_and_fetch(self):
        def work():
            stopped=self.api.stop_controller_and_communication()
            if self.api.completed: return stopped, self.api.fetch_and_process()
            return stopped, None
        def done(r):
            stopped,path=r; self.message(stopped)
            if path: self.output.set('Saved: '+path); self.status.set('Data fetch, CRC verification, conversion and synchronization complete')
            else: self.detail.set('Controller and motor communication stopped. Experiment data is not complete, so Fetch was skipped.')
        self._action('Stopping controller and processing data',work,done)

    def poll(self):
        if self.closing: return
        while True:
            try: name,result,done,error=self.events.get_nowait()
            except queue.Empty: break
            self.busy=False
            for b in self.buttons: b.configure(state='normal')
            if error:
                self.status.set('Error: '+str(error)); self.message(name+': '+str(error))
            else:
                if done: done(result)
                if name=='Connect': self.status.set('Connected; ready for Communication ON')
                elif name.startswith('Starting synchronized'): self.status.set('Experiment running | 3 × 15 s')
                else: self.status.set(name+' complete')
        if self.api.lep:
            history,rate,count,offset,logging=self.api.lep.snapshot()
            sensor_error=(' | ERROR: '+self.api.lep.error) if self.api.lep.error else ''
            self.sensor.set(f'Leptrino: {rate:.1f} Hz | {count:,} samples | tare '+', '.join(f'{x:+.3g}' for x in offset)+' | log '+('ON' if logging else 'OFF')+sensor_error)
            self.draw(history,offset)
        if self.api.ser and not self.busy and self.api.folder and not self.api.completed:
            try:
                s=self.api.get_status()
                if s.get('EXP_RUNNING')=='1' and s.get('EXP_DONE')=='0':
                    total=sum(round(t*experiment.TEENSY_FS) for _,t in experiment.EXPERIMENT_SEQUENCE)
                    cycle=max(0,min(total,int(s.get('EXP_CYCLE','0')))); mode=s.get('EXP_MODE','0')
                    elapsed=cycle/experiment.TEENSY_FS; remaining=max(0,total-cycle)/experiment.TEENSY_FS
                    self.status.set(f'Experiment running | mode {mode} | {elapsed:.1f} s elapsed')
                    self.detail.set(f'Experiment active | mode {mode} | {elapsed:.1f} / {total/experiment.TEENSY_FS:.1f} s | {remaining:.1f} s remaining | SD logging ON')
                elif s.get('EXP_DONE')=='1':
                    total=sum(round(t*experiment.TEENSY_FS) for _,t in experiment.EXPERIMENT_SEQUENCE)
                    elapsed=total/experiment.TEENSY_FS; mode=s.get('EXP_MODE','3')
                    self.status.set('Experiment Completed; mode 3 control remains active. Press OFF to stop and Fetch.')
                    self.detail.set(f'Experiment complete | mode {mode} | {elapsed:.1f} / {elapsed:.1f} s | SD logging OFF | mode 3 control remains active')
                    if not self.completion_announced:
                        self.message(f'Experiment Completed: {elapsed:.1f} s recorded. Mode 3 control remains active; press Controller & Communication OFF to stop and Fetch.')
                        self.completion_announced=True
            except Exception as e: self.status.set('Status: '+str(e))
        self.root.after(200,self.poll)

    def draw(self,history,offset):
        c=self.canvas; c.delete('all'); w=max(400,c.winfo_width()); h=max(200,c.winfo_height())
        c.create_text(12,12,anchor='nw',fill='white',text='Live Leptrino preview (tare corrected)')
        if len(history)<2: return
        rows=history[-min(len(history),900):]
        colors=('#38bdf8','#fb923c','#4ade80','#c084fc','#f472b6','#facc15')
        labels=('Fx N','Fy N','Fz N','Mx Nm','My Nm','Mz Nm')
        for i in range(6):
            vals=[r[i+1]-offset[i] for r in rows]; lo=min(vals); hi=max(vals); span=max(hi-lo,1e-9)
            y0=45+i*(h-65)/6; yc=y0+(h-65)/12
            points=[]
            for j,v in enumerate(vals):
                x=80+j*(w-100)/max(1,len(vals)-1); y=y0+(1-(v-lo)/span)*(h-65)/6
                points.extend((x,y))
            c.create_text(10,yc,anchor='w',fill=colors[i],text=labels[i],font=('Segoe UI',9))
            if len(points)>=4: c.create_line(*points,fill=colors[i],width=1.2)

    def close(self):
        if self.busy: return
        self.closing=True
        try:
            if self.api.ser: self.api.stop_controller_and_communication()
        except Exception as e: self.message('Stop on close failed: '+str(e))
        finally: self.api.close(); self.root.destroy()


def main():
    root=tk.Tk(); ExperimentGUI(root); root.mainloop()

if __name__=='__main__': main()
