"""RFOB recording entry point; reuse backdrive synchronization and acquisition."""
from pathlib import Path
import importlib.util
_spec=importlib.util.spec_from_file_location('rfob_backdrive',Path(__file__).with_name('experiment_backdrive_power-off.py'))
experiment=importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(experiment)
experiment.FIRMWARE_ID='AK80_Leptrino_RFOB_test'
experiment.SCHEMA_ID='RFOB001'
Experiment=experiment.Experiment
if __name__=='__main__':
    experiment.main()
