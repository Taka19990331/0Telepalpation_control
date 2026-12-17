"""Configure and initiate one DITHER1 acquisition; no motor command is sent by field edits."""
from __future__ import annotations
import queue
import threading
import tkinter as tk
from tkinter import ttk, messagebox
import experiment_Dither_test as experiment

class ExperimentGUI:
    def __init__(self,root):
        self.root=root;root.title('AK80-8 / ID2 Dither + Leptrino');root.geometry('780x700')
        self.api=experiment.Experiment();self.events=queue.Queue();self.busy=False;self.connected=False;self.closing=False
        self.status=tk.StringVar(value='Disconnected');self.progress=tk.StringVar(value='Elapsed: 0 s | Cycles: 0 | CAN: unknown')
        self.preview=tk.StringVar();self.output=tk.StringVar(value='Output: —')
        form=ttk.Frame(root,padding=16);form.pack(fill='both',expand=True)
        ttk.Label(form,text='AK80-8 KV60 / ID2 / CAN2 (fixed)',font=('Segoe UI',16,'bold')).grid(row=0,column=0,columnspan=2,sticky='w',pady=8)
        self.vars={};self.fields=[]
        entries=[('Teensy COM port','teensy',experiment.TEENSY_PORT,None),('Leptrino COM port','leptrino',experiment.LEPTRINO_PORT,None),
          ('Waveform','waveform','SQUARE',('SQUARE','SINE')),('Amplitude [steps]','amplitude_steps','8',None),
          ('Dither frequency [Hz]','frequency_hz','2',None),('Gain setting mode','gain_mode','POLE',('POLE','DIRECT')),
          ('Natural frequency [Hz]','natural_frequency_hz','5',None),('Damping ratio','zeta','0.9',None),
          ('Kp (Direct mode)','kp','11.528',None),('Kd (Direct mode)','kd','0.6383',None)]
        for i,(label,key,default,choices) in enumerate(entries,1):
            ttk.Label(form,text=label).grid(row=i,column=0,sticky='w',pady=4)
            var=tk.StringVar(value=default);self.vars[key]=var
            widget=ttk.Combobox(form,textvariable=var,values=choices,state='readonly') if choices else ttk.Entry(form,textvariable=var)
            widget.grid(row=i,column=1,sticky='ew',pady=4);self.fields.append((key,widget,choices))
            var.trace_add('write',lambda *_:self.update_preview())
        ttk.Label(form,textvariable=self.preview,wraplength=720).grid(row=12,column=0,columnspan=2,sticky='w',pady=12)
        buttons=ttk.Frame(form);buttons.grid(row=13,column=0,columnspan=2,sticky='w',pady=10)
        self.buttons={}
        for label,fn in [('Connect',self.connect),('Zero Calibration',self.tare),('Initiate Experiment',self.initiate),('Abort',self.abort),('Disconnect',self.disconnect)]:
            b=ttk.Button(buttons,text=label,command=fn);b.pack(side='left',padx=3);self.buttons[label]=b
        ttk.Label(form,textvariable=self.status,wraplength=720).grid(row=14,column=0,columnspan=2,sticky='w',pady=8)
        ttk.Label(form,textvariable=self.progress).grid(row=15,column=0,columnspan=2,sticky='w')
        ttk.Label(form,textvariable=self.output,wraplength=720).grid(row=16,column=0,columnspan=2,sticky='w',pady=8)
        form.columnconfigure(1,weight=1);self.update_preview();self.refresh_buttons()
        root.protocol('WM_DELETE_WINDOW',self.close);root.after(200,self.poll)

    def settings(self):
        c={key:(v.get() if key in ('waveform','gain_mode') else float(v.get())) for key,v in self.vars.items() if key not in ('teensy','leptrino')}
        return experiment.validate_settings(c)

    def update_preview(self):
        try:
            c=self.settings()
            self.preview.set(f"Half amplitude: {c['amplitude_rad']:.12f} rad / {c['amplitude_deg']:.7f} deg | Backlash use: {c['backlash_utilization_percent']:.2f}%\n"
              f"Kp={c['kp']:.6f} → {c['kp_actual']:.6f} (raw {c['kp_raw']}); Kd={c['kd']:.6f} → {c['kd_actual']:.6f} (raw {c['kd_raw']})\n"
              f"Actual dither frequency: {c['actual_frequency_hz']:.9g} Hz | Runs until Abort")
        except (ValueError,OverflowError,ZeroDivisionError) as exc:self.preview.set('Invalid settings: '+str(exc))
        if hasattr(self,'buttons'):self.refresh_buttons()

    def refresh_buttons(self):
        enabled={'Connect':not self.connected,'Zero Calibration':self.connected and not self.api.active,
          'Initiate Experiment':self.connected and not self.api.active,'Abort':self.api.active,'Disconnect':self.connected}
        for name,b in self.buttons.items():b.configure(state='normal' if enabled[name] and not self.busy else 'disabled')
        direct=self.vars['gain_mode'].get()=='DIRECT'
        for key,widget,choices in self.fields:
            unused=(direct and key in ('natural_frequency_hz','zeta')) or (not direct and key in ('kp','kd'))
            widget.configure(state='disabled' if self.busy or self.api.active or unused else ('readonly' if choices else 'normal'))

    def action(self,name,fn,done=None):
        if self.busy:return
        self.busy=True
        if name!='Status':self.status.set(name+'…')
        self.refresh_buttons()
        def run():
            try:self.events.put((name,fn(),done,None))
            except Exception as exc:self.events.put((name,None,done,exc))
        threading.Thread(target=run,daemon=True).start()

    def connect(self):
        self.api.teensy_port=self.vars['teensy'].get();self.api.leptrino_port=self.vars['leptrino'].get()
        def done(result):self.connected=True;self.status.set(result)
        self.action('Connecting',self.api.connect,done)

    def tare(self):self.action('Zero calibration',self.api.zero_calibration)

    def initiate(self):
        try:self.api.settings=self.settings()
        except ValueError as exc:messagebox.showerror('Invalid settings',str(exc));return
        def done(folder):self.output.set('Output: '+folder);self.status.set('Running until Abort')
        self.action('Configuring and synchronizing',self.api.initiate_experiment,done)

    def abort(self):
        def done(path):
            if path:self.output.set('Saved: '+path)
            self.status.set('Stopped and saved');self.connected=False
        self.action('Stopping and saving',self.api.stop_experiment,done)

    def disconnect(self):
        def done(_):self.connected=False;self.status.set('Disconnected')
        self.action('Disconnecting',self.api.close,done)

    def close(self):
        if self.busy:return
        self.closing=True
        self.action('Closing and saving',self.api.close,lambda _:self.root.destroy())

    def poll(self):
        while True:
            try:name,result,done,error=self.events.get_nowait()
            except queue.Empty:break
            self.busy=False
            if error:
                self.status.set(name+': '+str(error));messagebox.showerror(name,str(error))
                if self.api.ser is None:self.connected=False
            elif done:done(result)
            elif name=='Status':
                self.progress.set(f"Elapsed: {int(result.get('TICK',0))/2000:.3f} s | Cycles: {result.get('CYCLE','?')} | CAN: {'online' if result.get('COMM')=='1' else 'offline'}")
            else:self.status.set(name+' completed')
            if self.closing and not error:return
        if not self.busy and self.connected:
            for kind,value in self.api.poll_events():
                if kind=='experiment_done' and self.api.active:
                    self.action('Finalizing SD log and synchronizing',self.api.finish_experiment,
                                lambda path:(self.output.set('Saved: '+path),self.status.set('Completed'),setattr(self,'connected',False)))
                    break
                if kind=='experiment_error' and self.api.active:self.action('Saving interrupted experiment',lambda:self.api.abort(str(value)));break
            if not self.busy and self.api.active and self.api.lep and self.api.lep.error:
                self.action('Saving sensor failure',lambda:self.api.abort(self.api.lep.error))
            if not self.busy and self.api.active:self.action('Status',self.api.status)
        self.refresh_buttons();self.root.after(1000,self.poll)

def main():
    root=tk.Tk();ExperimentGUI(root);root.mainloop()
if __name__=='__main__':main()
