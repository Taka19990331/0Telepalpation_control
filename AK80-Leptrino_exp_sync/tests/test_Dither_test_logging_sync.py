import csv
import hashlib
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock,patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import convert_Dither_test_sd as converter
import experiment_Dither_test as experiment
import test_MIT_test_logging_sync as mit_tests


def fixture(indices=(0,1,2),attempted=3,reason=0,start=1000,wave='SQUARE',mutate=None):
    c=experiment.validate_settings({'duration_s':.0015})
    meta={'firmware':'AK80_Leptrino_Dither_test','schema':'DITHER1','format_version':'1',
      'waveform':wave,'amplitude_steps':'8','period_ticks':'1000','expected_samples':'3',
      'kp_raw':str(c['kp_raw']),'kd_raw':str(c['kd_raw'])}
    text=''.join(f'# {k}={v}\n' for k,v in meta.items()).encode()
    data=converter.HEADER.pack(converter.MAGIC,1,36+len(text),64,len(text),500,start,0)+text
    for index in indices:
        ts=(start+index*500)&0xffffffff
        offset=8 if wave=='SQUARE' else math.floor(8*math.sin(2*math.pi*index/1000)+.5)
        row=[ts,index,index,ts,1+index,0,0,7|(8 if wave=='SINE' else 0),32768,32768+offset,2047,c['kp_raw'],c['kd_raw'],2047,32768,2047,2047,0,0.,0.,0.]
        if mutate:mutate(row)
        data+=converter.ROW.pack(*row)
    return data+converter.FOOTER.pack(converter.END_MAGIC,len(indices),attempted-len(indices),attempted,(start+attempted*500)&0xffffffff,reason)

class BinaryTests(unittest.TestCase):
    def setUp(self):self.temp=tempfile.TemporaryDirectory();self.folder=Path(self.temp.name)
    def tearDown(self):self.temp.cleanup()
    def convert(self,data):
        source=self.folder/'raw.bin';source.write_bytes(data);digest=hashlib.sha256(data).hexdigest()
        try:return converter.convert(source,self.folder/'raw.csv')
        finally:self.assertEqual(hashlib.sha256(source.read_bytes()).hexdigest(),digest)
    def test_valid(self):
        result=self.convert(fixture());self.assertTrue(result['complete']);self.assertEqual(result['recorded_samples'],3)
        with (self.folder/'raw.csv').open() as source: rows=list(csv.DictReader(source))
        self.assertAlmostEqual(float(rows[0]['position_command_relative_deg']),.1748555,places=6)
        self.assertNotIn('i_fb_est_a',rows[0]);self.assertNotIn('input_torque_nm',rows[0])
    def test_gaps_initial_middle_tail(self):
        for indices in ((1,2),(0,2),(0,1),()):
            result=self.convert(fixture(indices));self.assertFalse(result['complete']);self.assertEqual(result['sample_index_gaps'],3-len(indices))
    def test_wrap(self):self.assertEqual(self.convert(fixture(start=0xffffff00))['timestamp_wraps'],1)
    def test_partial_footer(self):
        with self.assertRaises(ValueError):self.convert(fixture()[:-1])
    def test_record_size(self):
        data=bytearray(fixture());data[16:20]=(44).to_bytes(4,'little')
        with self.assertRaises(ValueError):self.convert(data)
    def test_bad_magic(self):
        with self.assertRaises(ValueError):self.convert(b'BADMAGIC'+fixture()[8:])
    def test_phase_raw_center_and_age(self):
        for mutate in (lambda r:r.__setitem__(7,6),lambda r:r.__setitem__(10,4096),lambda r:r.__setitem__(9,32775),lambda r:r.__setitem__(5,1),lambda r:r.__setitem__(8,32768+r[1])):
            with self.assertRaises(ValueError):self.convert(fixture(mutate=mutate))
    def test_sine(self):self.assertTrue(self.convert(fixture(wave='SINE'))['complete'])
    def test_abort_footer(self):self.assertFalse(self.convert(fixture((0,1),attempted=2,reason=1))['complete'])
    def test_bad_timestamp(self):
        with self.assertRaises(ValueError):self.convert(fixture(mutate=lambda r:r.__setitem__(0,1000)))

class SettingsTests(unittest.TestCase):
    def test_defaults(self):
        c=experiment.validate_settings({});self.assertEqual(c['expected_samples'],40000);self.assertEqual(c['period_ticks'],1000)
        self.assertAlmostEqual(c['kp'],11.528,places=3);self.assertEqual(c['kp_raw'],94);self.assertEqual(c['kd_raw'],522)
    def test_invalid(self):
        for c in ({'frequency_hz':float('nan')},{'frequency_hz':0},{'duration_s':.0001},{'natural_frequency_hz':100},{'amplitude_steps':1.5}):
            with self.assertRaises(ValueError):experiment.validate_settings(c)
    def test_settings_mismatch_prevents_init(self):
        ex=experiment.Experiment();ex._send=Mock(return_value='OK');ex.status=Mock(return_value={})
        with self.assertRaises(RuntimeError):ex.configure({})
        self.assertFalse(any(call.args[0]=='INIT' for call in ex._send.call_args_list))
    def test_no_latest_only_download(self):
        ex=experiment.Experiment()
        with self.assertRaises(RuntimeError):ex._download_teensy_sd_log()
    def test_sensor_implementation_reused(self):
        import experiment_MIT_test
        self.assertIs(experiment.LepAcquisition,experiment_MIT_test.LepAcquisition)

class GUIConfigurationTests(unittest.TestCase):
    def test_hidden_gui_edits_never_connect_or_initiate(self):
        import tkinter as tk
        from experiment_gui_Dither_test import ExperimentGUI
        try:
            root=tk.Tk();root.withdraw()
        except tk.TclError as exc:
            self.skipTest(str(exc))
        try:
            gui=ExperimentGUI(root)
            fields={key:widget for key,widget,_ in gui.fields}
            self.assertEqual(str(fields['kp']['state']),'disabled')
            gui.vars['gain_mode'].set('DIRECT')
            self.assertEqual(str(fields['kp']['state']),'normal')
            self.assertEqual(str(fields['natural_frequency_hz']['state']),'disabled')
            gui.vars['amplitude_steps'].set('4')
            self.assertIn('0.0874278',gui.preview.get())
            self.assertIsNone(gui.api.ser)
            self.assertIsNone(gui.api.lep)
            self.assertFalse(gui.api.active)
        finally:
            root.destroy()

class OfflineSyncTests(mit_tests.OfflineSyncTests):
    def setUp(self):
        super().setUp()
        info=json.loads((self.folder/'sync_info.json').read_text());info['expected_teensy_sample_count']=6000
        info['synchronized_csv_filename']='AK80_Leptrino_Dither_test_synthetic.csv'
        (self.folder/'sync_info.json').write_text(json.dumps(info))
        path=self.folder/'teensy_raw.csv';text=path.read_text().replace('chirp_index','cycle_index').replace(',phase,',',dither_phase,').replace('input_torque_nm','tau_cmd_est_nm');path.write_text(text)
    def test_offline_resync_uses_saved_logs_and_reports_rollover_delay_and_gaps(self):
        digests={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in self.folder.glob('*raw.csv')}
        result=experiment.resynchronize_folder(self.folder)
        self.assertEqual(result['diagnostics']['teensy_expected_sample_count'],6000)
        self.assertEqual(result['diagnostics']['teensy_sample_index_missing_count'],16)
        self.assertAlmostEqual(result['sync_transform']['teensy_drift_ppm'],200,delta=2)
        for name,digest in digests.items():self.assertEqual(hashlib.sha256((self.folder/name).read_bytes()).hexdigest(),digest)
    def test_nominal_experiment_sample_count(self):self.assertEqual(experiment.validate_settings({})['expected_samples'],40000)

if __name__=='__main__':unittest.main()
