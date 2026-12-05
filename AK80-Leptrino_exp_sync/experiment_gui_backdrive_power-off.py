"""GUI-controlled zero-torque manual backdrive acquisition."""
from __future__ import annotations

import queue
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk
from pathlib import Path
import importlib.util

_EXPERIMENT_PATH=Path(__file__).with_name('experiment_backdrive_power-off.py')
_SPEC=importlib.util.spec_from_file_location('experiment_backdrive_power_off',_EXPERIMENT_PATH)
experiment=importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(experiment)


class ExperimentGUI:
    def __init__(self, root):
        self.root=root; root.title('AK80 backdrive_power-off + Leptrino Experiment'); root.geometry('1040x720')
        self.api=experiment.Experiment(); self.events=queue.Queue(); self.busy=False; self.closing=False
        self.sensor_failure_reported=False
        self.status=tk.StringVar(value='Connecting to Teensy and Leptrino…')
        self.instruction=tk.StringVar(value='Initiate from this GUI, manually backdrive the sensor, then end and save when measurement is complete.')
        self.teensy_comm=tk.StringVar(value='Teensy USB: connecting | AK communication: unknown')
        self.sensor=tk.StringVar(value='Leptrino: connecting…'); self.output=tk.StringVar(value='Output: —')
        top=ttk.Frame(root,padding=14); top.pack(fill='both',expand=True)
        ttk.Label(top,text='AK80 Manual Backdrive Measurement (Zero Torque)',font=('Segoe UI',18,'bold')).pack(anchor='w')
        ttk.Label(top,textvariable=self.status,font=('Segoe UI',12,'bold')).pack(anchor='w',pady=(12,3))
        ttk.Label(top,textvariable=self.instruction,font=('Segoe UI',13),wraplength=980).pack(anchor='w',pady=(0,8))
        ttk.Label(top,textvariable=self.teensy_comm).pack(anchor='w',pady=(0,7))
        self.progress=ttk.Progressbar(top,maximum=100,length=750,mode='indeterminate')
        self.progress.pack(anchor='w',pady=(0,10))
        buttons=ttk.Frame(top); buttons.pack(fill='x',pady=5)
        self.init_button=ttk.Button(buttons,text='Initiate Experiment',command=self.initiate); self.init_button.pack(side='left',padx=(0,8))
        self.end_button=ttk.Button(buttons,text='End & Save',command=self.finish,state='disabled'); self.end_button.pack(side='left',padx=(0,8))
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
        for b in (self.init_button,self.end_button,self.tare_button,self.abort_button): b.configure(state='disabled')
        def run():
            try: self.events.put((name,fn(),done,None))
            except Exception as exc: self.events.put((name,None,done,exc))
        threading.Thread(target=run,name='GUI action',daemon=True).start()

    def _update_buttons(self):
        if self.busy: return
        online=self.api.communication_online is True
        if self.api.completed:
            self.init_button.configure(state='normal' if online else 'disabled')
            self.end_button.configure(state='disabled'); self.tare_button.configure(state='normal'); self.abort_button.configure(state='disabled')
        elif self.api.active:
            self.init_button.configure(state='disabled')
            self.end_button.configure(state='normal'); self.tare_button.configure(state='disabled'); self.abort_button.configure(state='normal')
        else:
            self.init_button.configure(state='normal' if online else 'disabled')
            self.end_button.configure(state='disabled'); self.tare_button.configure(state='normal'); self.abort_button.configure(state='disabled')

    def _connected(self,_):
        self.teensy_comm.set(self._comm_text())
        if self.api.communication_online:
            self.instruction.set('Ready. The motor receives a zero-torque command throughout acquisition. Manually backdrive the sensor after initiating.')
        else:
            self.instruction.set('Teensy USB is connected, but AK communication is offline. Wait for reconnection before initiating.')

    def _comm_text(self):
        state='online' if self.api.communication_online is True else ('offline / reconnecting' if self.api.communication_online is False else 'waiting for status')
        return f'Teensy USB: connected | AK communication: {state}'

    def initiate(self):
        def done(path):
            self.sensor_failure_reported=False
            self.progress.start(12); self.output.set('Output folder: '+path)
            self.instruction.set('Acquisition is active with a zero-torque command. Manually backdrive the sensor; press End & Save whenever measurement is complete.')
            self.message('Acquisition started. Teensy and Leptrino are recording continuously.')
        self._action('Initiating experiment and synchronizing clocks',self.api.initiate_experiment,done)

    def finish(self):
        self._action('Ending acquisition and saving synchronized data',self.api.finish_experiment,self._saved)

    def tare(self):
        self._action('Zeroing Leptrino',self.api.zero_calibration,
                     lambda r:self.message('Leptrino zero offset (Fx,Fy,Fz,Mx,My,Mz): '+', '.join(f'{x:+.6g}' for x in r)))

    def abort(self):
        if messagebox.askyesno('Abort experiment','Stop acquisition and retain the partial raw logs? No synchronized CSV will be marked complete.'):
            def done(_):
                self.progress.stop()
                self.output.set('Partial raw logs retained: '+str(self.api.folder))
                self.instruction.set('Experiment interrupted. Partial raw logs were saved; no completed synchronized CSV was created.')
                self.message('Experiment aborted. Partial raw logs retained in '+str(self.api.folder))
            self._action('Stopping and preserving partial raw logs',self.api.abort,done)

    def poll(self):
        if self.closing: return
        while True:
            try: name,result,done,error=self.events.get_nowait()
            except queue.Empty: break
            self.busy=False
            if error:
                self.status.set('Error: '+str(error)); self.message(name+': '+str(error))
                if self.api.folder and self.api.folder.exists():
                    self.output.set('Raw logs retained: '+str(self.api.folder))
                    self.instruction.set('The run did not finalize normally. Raw logs and diagnostics were retained for offline review.')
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
                self.status.set(f'Backdrive acquisition active | {elapsed:.0f} s elapsed | zero torque')
            if self.api.active and self.api.lep.error and not self.sensor_failure_reported:
                self.sensor_failure_reported=True
                detail=self.api.lep.error
                self.status.set('Leptrino acquisition error')
                self.instruction.set('Leptrino acquisition failed. Stopping the experiment: '+detail)
                self._action('Stopping after Leptrino acquisition error',self.api.abort,
                             lambda _:self.message('Experiment aborted; partial raw logs retained in '+str(self.api.folder)+': '+detail))
            if self.api.active and not self.busy and logging and last_sample_ns and time.perf_counter_ns()-last_sample_ns>3_000_000_000:
                if not self.sensor_failure_reported:
                    self.sensor_failure_reported=True
                    detail='No Leptrino samples have been logged for over 3 seconds.'
                    self.status.set('Leptrino sample stream stalled')
                    self.instruction.set(detail+' Stopping the experiment; check the sensor USB connection and COM port.')
                    self._action('Stopping after Leptrino stream stalled',self.api.abort,
                                 lambda _:self.message(detail+' Experiment aborted; partial raw logs retained.'))
        for kind,value in self.api.poll_events():
            if kind=='communication_state':
                self.teensy_comm.set(self._comm_text())
                if self.api.active and value is False:
                    self.instruction.set('AK communication is offline. Check the Teensy and motor connection before continuing.')
                elif not self.api.active and value is True and not self.api.completed:
                    self.instruction.set('Ready. The motor receives a zero-torque command throughout acquisition. You can initiate measurement.')
                self._update_buttons()
            elif kind=='experiment_error':
                self.status.set(f'Teensy stopped the experiment (fault {value}).')
                self.instruction.set('Acquisition stopped after a Teensy fault. Preserving raw logs and diagnostics.')
                if self.api.active and not self.busy:
                    self._action('Finalizing faulted acquisition logs',self.api.finish_experiment)
            elif kind=='acquisition_stopped':
                result=value.get('result','UNKNOWN')
                if result!='NORMAL' and self.api.active and not self.busy:
                    self.status.set('Acquisition stopped abnormally: '+result)
                    self.instruction.set('Preserving partial raw logs and recording stop diagnostics.')
                    self._action('Finalizing abnormal acquisition logs',self.api.finish_experiment)
        self.root.after(200,self.poll)

    def _saved(self,path):
        self.progress.stop(); self.progress['value']=100
        self.status.set('Experiment done. Data successfully saved.')
        self.instruction.set('Acquisition ended by GUI command. Synchronized data has been saved.')
        self.output.set('Synchronized CSV: '+path+' | Raw logs: '+str(self.api.folder))
        self.message('Experiment done. Synchronized CSV and persistent raw logs saved.')
        for warning in self.api.info.get('rfob_model_warnings', []):
            self.message('Model identification warning: '+warning)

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
