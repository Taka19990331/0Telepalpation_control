"""Automatic 18-trial MIT torque chirp GUI for the AK80 + Leptrino experiment."""
from __future__ import annotations

import queue
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk
from pathlib import Path
import experiment_MIT_test as experiment


class ExperimentGUI:
    def __init__(self, root):
        self.root=root; root.title('AK80 MIT_test + Leptrino Experiment'); root.geometry('1040x720')
        self.api=experiment.Experiment(); self.events=queue.Queue(); self.busy=False; self.closing=False
        self.sensor_failure_reported=False
        self.status=tk.StringVar(value='Connecting to Teensy and Leptrino…')
        self.instruction=tk.StringVar(value='Waiting for the Teensy motor communication status…')
        self.teensy_comm=tk.StringVar(value='Teensy USB: connecting | AK communication: unknown')
        self.sensor=tk.StringVar(value='Leptrino: connecting…'); self.output=tk.StringVar(value='Output: —')
        top=ttk.Frame(root,padding=14); top.pack(fill='both',expand=True)
        ttk.Label(top,text='AK80 MIT Torque Chirp Test (18 trials)',font=('Segoe UI',18,'bold')).pack(anchor='w')
        ttk.Label(top,textvariable=self.status,font=('Segoe UI',12,'bold')).pack(anchor='w',pady=(12,3))
        ttk.Label(top,textvariable=self.instruction,font=('Segoe UI',13),wraplength=980).pack(anchor='w',pady=(0,8))
        ttk.Label(top,textvariable=self.teensy_comm).pack(anchor='w',pady=(0,7))
        self.progress=ttk.Progressbar(top,maximum=experiment.CHIRP_COUNT,length=750,mode='determinate')
        self.progress.pack(anchor='w',pady=(0,10))
        buttons=ttk.Frame(top); buttons.pack(fill='x',pady=5)
        self.init_button=ttk.Button(buttons,text='Initiate Experiment',command=self.initiate); self.init_button.pack(side='left',padx=(0,8))
        self.tare_button=ttk.Button(buttons,text='Zero Calibration',command=self.tare); self.tare_button.pack(side='left',padx=(0,8))
        self.abort_button=ttk.Button(buttons,text='Abort Experiment',command=self.abort,state='disabled'); self.abort_button.pack(side='left')
        ttk.Label(top,textvariable=self.sensor).pack(anchor='w',pady=(8,4))
        self.canvas=tk.Canvas(top,height=340,background='#111827',highlightthickness=0)
        self.canvas.pack(fill='both',expand=True,pady=6)
        ttk.Label(top,textvariable=self.output,wraplength=980).pack(anchor='w',pady=4)
        self.log=tk.Text(top,height=5,state='disabled',wrap='word'); self.log.pack(fill='x',pady=(3,0))
        self._action('Connect',self.api.connect,self._connected)
        root.protocol('WM_DELETE_WINDOW',self.close); root.after(200,self.poll)

    def message(self,text):
        self.log.configure(state='normal'); self.log.insert('end',str(text)+'\n'); self.log.see('end'); self.log.configure(state='disabled')

    def _action(self,name,fn,done=None):
        if self.busy: return
        self.busy=True; self.status.set(name+'…')
        for b in (self.init_button,self.tare_button,self.abort_button): b.configure(state='disabled')
        def run():
            try: self.events.put((name,fn(),done,None))
            except Exception as exc: self.events.put((name,None,done,exc))
        threading.Thread(target=run,name='GUI action',daemon=True).start()

    def _update_buttons(self):
        if self.busy: return
        online=self.api.communication_online is True
        if self.api.completed:
            self.init_button.configure(state='normal' if online else 'disabled')
            self.tare_button.configure(state='normal'); self.abort_button.configure(state='disabled')
        elif self.api.active:
            self.init_button.configure(state='disabled')
            self.tare_button.configure(state='disabled'); self.abort_button.configure(state='normal')
        else:
            self.init_button.configure(state='normal' if online else 'disabled')
            self.tare_button.configure(state='normal'); self.abort_button.configure(state='disabled')

    def _connected(self,_):
        self.teensy_comm.set(self._comm_text())
        if self.api.communication_online:
            self.instruction.set('Teensy motor communication is online. You can initiate the experiment.')
        else:
            self.instruction.set('Teensy USB is connected, but motor communication is offline. Wait for automatic reconnect.')

    def _comm_text(self):
        state='online' if self.api.communication_online is True else ('offline / reconnecting' if self.api.communication_online is False else 'waiting for status')
        return f'Teensy USB: connected | AK communication: {state}'

    def initiate(self):
        def done(path):
            self.sensor_failure_reported=False
            self.progress['value']=0; self.output.set('Output folder: '+path)
            self.instruction.set('All 18 trials are running automatically. Keep clear of the setup until completion.')
            self.message('Experiment initialized. Teensy SD logging and continuous Leptrino logging are active.')
        self._action('Initiating experiment and synchronizing clocks',self.api.initiate_experiment,done)

    def tare(self):
        self._action('Zeroing Leptrino',self.api.zero_calibration,
                     lambda r:self.message('Leptrino zero offset (Fx,Fy,Fz,Mx,My,Mz): '+', '.join(f'{x:+.6g}' for x in r)))

    def abort(self):
        if messagebox.askyesno('Abort experiment','Stop the active experiment and keep the raw logs as an incomplete run?'):
            self._action('Stopping and saving raw logs',
                lambda:self.api.abort('User aborted from GUI','aborted'),
                lambda _:self._aborted())

    def _aborted(self):
        folder=str(self.api.folder) if self.api.folder else 'unknown folder'
        self.instruction.set('Experiment stopped. Incomplete raw logs and status were saved.')
        self.output.set('Incomplete raw logs: '+folder)
        self.message('Experiment stopped; raw logs retained in '+folder)

    def poll(self):
        if self.closing: return
        while True:
            try: name,result,done,error=self.events.get_nowait()
            except queue.Empty: break
            self.busy=False
            if error:
                self.status.set('Error: '+str(error)); self.message(name+': '+str(error))
                if self.api.folder and not self.api.completed:
                    self.output.set('Incomplete raw logs: '+str(self.api.folder))
                    self.instruction.set('The run is incomplete. Any raw logs acquired so far are retained in the experiment folder.')
            else:
                self.status.set(name+' complete')
                if done: done(result)
            self._update_buttons()
        if self.api.lep:
            history,rate,count,offset,logging,logged,last_sample_ns=self.api.lep.snapshot()
            sensor_error=(' | ERROR: '+self.api.lep.error) if self.api.lep.error else ''
            self.sensor.set(f'Leptrino: {rate:.1f} Hz | {count:,} received | {logged:,} logged | log '+('ON' if logging else 'OFF')+sensor_error)
            self.draw(history)
            if self.api.active and self.api.run_started_ns:
                elapsed=max(0.0,(time.perf_counter_ns()-self.api.run_started_ns)/1e9)
                trials=min(experiment.CHIRP_COUNT,int(elapsed//22.0))
                self.progress['value']=min(experiment.CHIRP_COUNT,elapsed/396.0*experiment.CHIRP_COUNT)
                self.status.set(f'MIT_test running | {min(elapsed,396.0):.0f}/396 s | about {trials}/18 trials complete')
            if self.api.active and self.api.lep.error and not self.sensor_failure_reported:
                self.sensor_failure_reported=True
                detail=self.api.lep.error
                self.status.set('Leptrino acquisition error')
                self.instruction.set('Leptrino acquisition failed. Stopping the experiment: '+detail)
                self._action('Stopping after Leptrino acquisition error',
                             lambda:self.api.abort(detail,'leptrino_acquisition_error'),
                             lambda _:self._aborted())
            if self.api.active and self.api.error and not self.sensor_failure_reported:
                self.sensor_failure_reported=True
                detail='Teensy serial reader failed: '+self.api.error
                self.status.set('Teensy acquisition communication error')
                self.instruction.set(detail+' Stopping while preserving the raw logs.')
                self._action('Stopping after Teensy communication error',
                             lambda:self.api.abort(detail,'teensy_communication_error'),
                             lambda _:self._aborted())
            if self.api.active and not self.busy and logging and last_sample_ns and time.perf_counter_ns()-last_sample_ns>3_000_000_000:
                if not self.sensor_failure_reported:
                    self.sensor_failure_reported=True
                    detail='No Leptrino samples have been logged for over 3 seconds.'
                    self.status.set('Leptrino sample stream stalled')
                    self.instruction.set(detail+' Stopping the experiment; check the sensor USB connection and COM port.')
                    self._action('Stopping after Leptrino stream stalled',
                                 lambda:self.api.abort(detail,'leptrino_stream_stalled'),
                                 lambda _:self._aborted())
        for kind,value in self.api.poll_events():
            if kind=='communication_state':
                self.teensy_comm.set(self._comm_text())
                if self.api.active and value is False and self.api.run_started_ns and time.perf_counter_ns()-self.api.run_started_ns < 396_000_000_000:
                    self.instruction.set('AK communication is offline. The experiment has stopped; check the Teensy status.')
                elif not self.api.active and value is True and not self.api.completed:
                    self.instruction.set('Teensy motor communication is online. You can initiate the experiment.')
                self._update_buttons()
            elif kind=='chirp_done':
                self.progress['value']=value
                if value<experiment.CHIRP_COUNT:
                    self.status.set(f'{value}/18 trials done')
                    self.instruction.set('Continuous data collection is still running.')
                else:
                    self.status.set('18/18 trials done. Saving synchronized data…')
                    self.instruction.set('All trials finished. Synchronizing clocks and saving the experiment CSV…')
            elif kind=='experiment_done':
                self._action('Downloading Teensy SD log and synchronizing',self.api.finish_experiment,self._saved)
            elif kind=='experiment_error':
                self.status.set(f'Teensy stopped the experiment (fault {value}).')
                self.instruction.set('Acquisition stopped after a Teensy fault. The incomplete raw logs are being saved.')
                self._action('Saving incomplete acquisition',
                             lambda:self.api.abort(f'Teensy fault {value}','teensy_fault'),
                             lambda _:self._aborted())
        self.root.after(200,self.poll)

    def _saved(self,path):
        self.progress['value']=experiment.CHIRP_COUNT
        self.status.set('Experiment done. Data successfully saved.')
        self.instruction.set('Experiment done. SD binary, converted CSV, synchronized CSV, and sensor logs were saved ('+Path(path).name+').')
        self.output.set('Saved Teensy SD binary, raw logs, and synchronized CSV: '+path)
        self.message('Teensy SD binary, converted raw CSV, Leptrino raw log, SYNC trials, diagnostics, and synchronized CSV saved in '+str(Path(path).parent))

    def draw(self,history):
        c=self.canvas; c.delete('all'); w=max(400,c.winfo_width()); h=max(220,c.winfo_height())
        c.create_text(12,12,anchor='nw',fill='white',text='Live Leptrino preview')
        if len(history)<2: return
        rows=history[-min(len(history),900):]; colors=('#38bdf8','#fb923c','#4ade80','#c084fc','#f472b6','#facc15')
        labels=('Fx N','Fy N','Fz N','Mx Nm','My Nm','Mz Nm')
        for i in range(6):
            vals=[r[i+1] for r in rows]; lo=min(vals); hi=max(vals); span=max(hi-lo,1e-9)
            y0=40+i*(h-55)/6; yc=y0+(h-55)/12; points=[]
            for j,v in enumerate(vals):
                x=78+j*(w-95)/max(1,len(vals)-1); y=y0+(1-(v-lo)/span)*(h-55)/6; points.extend((x,y))
            c.create_text(8,yc,anchor='w',fill=colors[i],text=labels[i],font=('Segoe UI',9))
            if len(points)>=4: c.create_line(*points,fill=colors[i],width=1.2)

    def close(self):
        if self.busy: return
        self.closing=True; self.api.close(); self.root.destroy()


def main():
    root=tk.Tk(); ExperimentGUI(root); root.mainloop()

if __name__=='__main__': main()
