"""Dedicated control settings around the shared Tkinter measurement GUI."""
from pathlib import Path
import importlib.util
import threading
import time
from experiment_RFOB_control import experiment

_spec = importlib.util.spec_from_file_location('control_gui', Path(__file__).with_name('experiment_gui_backdrive_power-off.py'))
gui = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(gui)
gui.experiment = experiment


class ExperimentGUI(gui.ExperimentGUI):
    def __init__(self, root):
        super().__init__(root)
        root.title('AK80 RFOB Control Experiment')
        root.geometry('1040x850')
        top = self.canvas.master
        for widget in top.winfo_children():
            if isinstance(widget, gui.ttk.Label) and widget.cget('text') == 'AK80 Manual Backdrive Measurement (Zero Torque)':
                widget.configure(text='AK80 RFOB Control Experiment')
        frame = gui.ttk.LabelFrame(top, text='Control Settings', padding=8)
        frame.pack(fill='x', before=self.canvas)
        self.gain = gui.tk.StringVar(value='0.5')
        self.feedback = gui.tk.BooleanVar(value=False)
<<<<<<< HEAD
        self.close_pending = False
=======
        self.model_choices = {'Legacy Stribeck-RFOB':'LEGACY', 'Optimized LuGre-RFOB (v2 Q2)':'LUGRE'}
        self.selected_model = gui.tk.StringVar(value='Optimized LuGre-RFOB (v2 Q2)')
        self.model_widget = gui.ttk.Combobox(frame, textvariable=self.selected_model,
            values=list(self.model_choices), state='readonly', width=32)
        self.model_widget.grid(row=0,column=1)
>>>>>>> c06eb7751a42e28d1bfaf975b7d04656dc34bb02
        self.model = gui.tk.StringVar(value='Waiting for verified configuration')
        self.limit = gui.tk.StringVar(value='—')
        gui.ttk.Label(frame, text='RFOB Model:').grid(row=0,column=0)
        gui.ttk.Label(frame, text='Verified model ID:').grid(row=2,column=0)
        gui.ttk.Label(frame, textvariable=self.model).grid(row=2,column=1)
        self.feedback_widget = gui.ttk.Checkbutton(frame,text='RFOB Feedback ON',variable=self.feedback)
        self.feedback_widget.grid(row=1,column=0)
        gui.ttk.Label(frame,text='RFOB Gain (KR, finite value):').grid(row=1,column=1)
        self.gain_widget = gui.ttk.Entry(frame,textvariable=self.gain,width=10)
        self.gain_widget.grid(row=1,column=2)
        gui.ttk.Label(frame,text='Torque Limit [Nm]:').grid(row=0,column=2)
        gui.ttk.Label(frame,textvariable=self.limit).grid(row=0,column=3)
        gui.ttk.Button(frame,text='Emergency OFF / Stop',command=self.abort).grid(row=1,column=3,padx=8)
        self.apply_widget = gui.ttk.Button(frame,text='Apply Live Settings',command=self.apply_control,state='disabled')
        self.apply_widget.grid(row=2,column=1,columnspan=2,pady=(6,0))
        self.instruction.set('Select feedback and KR before starting; use Apply Live Settings to change them during acquisition.')

    def initiate(self):
        try:
            self.api.configure(self.gain.get(), self.feedback.get(), self.model_choices[self.selected_model.get()])
        except (ValueError, RuntimeError) as exc:
            self.message(str(exc))
            return
        self._action('Starting verified control acquisition',self.api.initiate_experiment,
                     lambda path: (self.progress.start(12),self.output.set('Output folder: '+path)))

    def abort(self):
        self.api.emergency_stop('GUI emergency OFF / Abort')
        if not self.busy and self.api.active:
            self._action('Preserving aborted raw logs', self.api.abort)
        self.message('Emergency stop requested; feedback will not be automatically re-enabled.')

    def apply_control(self):
        if not self.api.active:
            self.message('Start acquisition before applying live settings.')
            return
        try:
            gain = self.gain.get()
            feedback = self.feedback.get()
            experiment.validate_gain(gain)
        except (ValueError, RuntimeError) as exc:
            self.message(str(exc))
            return
        def done(_):
            self.message(f'Live settings applied: KR={self.api.requested["kr"]}, feedback={self.api.requested["feedback"]}.')
        self._action('Applying live RFOB settings',lambda:self.api.update_control(gain,feedback),done)

    def _action(self, name, fn, done=None):
        super()._action(name, fn, done)
        if hasattr(self,'abort_button'):
            self.abort_button.configure(state='normal')

    def _connected(self, result):
        super()._connected(result)
        self.instruction.set('Ready. Feedback OFF or KR=0 provides a baseline; settings are verified on every start.')

    def poll(self):
        self.api.gui_heartbeat = time.monotonic()
        super().poll()
        if hasattr(self,'gain_widget'):
<<<<<<< HEAD
            state = 'disabled' if self.busy or self.api.starting else 'normal'
=======
            state = 'disabled' if self.busy or self.api.active or self.api.starting else 'normal'
            self.model_widget.configure(state='disabled' if state=='disabled' else 'readonly')
>>>>>>> c06eb7751a42e28d1bfaf975b7d04656dc34bb02
            self.gain_widget.configure(state=state)
            self.feedback_widget.configure(state=state)
            self.apply_widget.configure(state='normal' if self.api.active and not self.busy else 'disabled')
            self.abort_button.configure(state='normal')
            if self.api.accepted:
                self.model.set(self.api.accepted['model_id'])
                self.limit.set(str(self.api.accepted['torque_limit_nm']))
            if self.api.active:
                self.status.set(f'RFOB control acquisition | {(time.perf_counter_ns()-self.api.run_started_ns)/1e9:.0f} s | KR={self.api.requested["kr"]}, feedback={self.api.requested["feedback"]}')
            if not self.busy and not self.api.completed:
                self.instruction.set('Use Apply Live Settings to change KR or feedback during acquisition.' if self.api.active else 'Ready for verified control acquisition; OFF or KR=0 gives a baseline.')
            if self.api.cancelled.is_set() and self.api.active and not self.busy:
                self._action('Recovering stopped acquisition', self.api.abort)
        if self.close_pending and not self.busy:
            if self.api.active:
                self._action('Stopping before closing', self.api.abort)
            else:
                self.closing = True
                self.api.close()
                self.root.destroy()

    def close(self):
        if self.closing or self.close_pending:
            return
        self.close_pending = True
        if self.api.active or self.api.starting or self.busy:
            self.api.emergency_stop('Window closed during acquisition operation')
            if self.api.info.get('emergency_stop_transport_error'):
                self.message('Stop request could not be confirmed over USB. Teensy timeout monitoring remains active; verify the motor has stopped.')
        else:
            self.close_pending = False
            self.closing = True
            self.api.close()
            self.root.destroy()


if __name__ == '__main__':
    root = gui.tk.Tk()
    ExperimentGUI(root)
    root.mainloop()
