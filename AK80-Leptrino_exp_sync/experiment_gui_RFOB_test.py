"""Use the existing Leptrino/backdrive GUI with the RFOB recording identity."""
from pathlib import Path
import importlib.util
from experiment_RFOB_test import experiment
_spec=importlib.util.spec_from_file_location('rfob_gui',Path(__file__).with_name('experiment_gui_backdrive_power-off.py'))
gui=importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(gui)
gui.experiment=experiment
if __name__=='__main__':
    root=gui.tk.Tk()
    gui.ExperimentGUI(root)
    root.title("AK80 LuGre-RFOB v1 Q1 + Leptrino (Zero Torque)")
    root.mainloop()
