import csv
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import convert_backdrive_sd as binary
import experiment_RFOB_control as control


def config(**updates):
    values = dict(firmware=control.experiment.FIRMWARE_ID,model_id='v2_Q2',
                  parameter_sha256=control.PARAMETER_SHA256,schema='RFOB002',kr='.1',feedback='0',
                  torque_limit_nm='1',slew_nm_s='2',ramp_ms='1000',velocity_limit_rad_s='5',
                  position_limit_rad='6',keepalive_ms='2000',manual_limit_ms='30000',
                  feedback_timeout_us='20000',control_gap_us='2000',period_us='500',kp='0',kd='0',mode='IDLE')
    values.update(updates)
    return 'ACQ_CONFIG,'+','.join(str(x) for pair in values.items() for x in pair)


class ControlTests(unittest.TestCase):
    def test_gain_validation(self):
        for invalid in ('nan','inf','-inf','x','',-0.1,1.1):
            with self.subTest(invalid=invalid), self.assertRaises((ValueError,TypeError)):
                control.validate_gain(invalid)
        self.assertEqual(control.validate_gain('0'),0)
        self.assertEqual(control.validate_gain('1'),1)

    def test_identity_and_safety(self):
        self.assertEqual(control.parse_config(config())['kr'],.1)
        for key,value in (('firmware','other'),('model_id','v1'),('parameter_sha256','bad'),
                          ('schema','RFOB001'),('torque_limit_nm','nan'),('feedback','2'),
                          ('keepalive_ms','0'),('period_us','1000')):
            with self.subTest(key=key), self.assertRaises(ValueError):
                control.parse_config(config(**{key:value}))

    def test_partial_sync_rows_are_not_duplicated_or_lost(self):
        for count in (0, 17, 99):
            calls=iter(range(count))
            def send():
                try: return next(calls)*500
                except StopIteration: raise TimeoutError('lost SYNC')
            rows=[]
            with self.assertRaises(TimeoutError):
                control.experiment.sync_trials(send,rows_out=rows)
            self.assertEqual(len(rows),count)
        rows=[]
        result,stats=control.experiment.sync_trials(lambda:500,rows_out=rows)
        self.assertIs(result,rows)
        self.assertEqual(len(rows),100)

    def test_start_cancel_and_busy_settings(self):
        api=control.Experiment()
        api.ser=Mock(is_open=True)
        api.starting=True
        with self.assertRaises(RuntimeError): api.configure(.2,1)
        api.emergency_stop('test')
        api.ser.write.assert_called_with(b'ABORT\n')
        with self.assertRaises(RuntimeError): api._send('INIT_ACQUISITION','ACQUISITION_ACCEPTED')
        self.assertFalse(any(c.args==(b'INIT_ACQUISITION\n',) for c in api.ser.write.call_args_list))

    def test_readback_failure_does_not_start(self):
        api=control.Experiment()
        api.ser=Mock(is_open=True)
        api.communication_online=True
        api.lep=Mock(error=None)
        api.lep.snapshot.return_value=(None,1200,1,None,False,0,control.time.perf_counter_ns())
        def connect(): api.accepted=control.parse_config(config())
        api.connect=connect
        api._send=Mock(side_effect=lambda command,*args,**kwargs:'ACK,'+command.split()[0])
        api.read_config=lambda:control.parse_config(config(kr='.9'))
        with self.assertRaises(RuntimeError): api.initiate_experiment()
        self.assertFalse(any(c.args[0]=='INIT_ACQUISITION' for c in api._send.call_args_list))
        api.ser.write.assert_called_with(b'ABORT\n')

    def test_watchdog_failure_stops_without_gui(self):
        api=control.Experiment()
        api.accepted=control.parse_config(config())
        api.ser=Mock(is_open=True)
        api.lep=Mock(error=None)
        api.lep.snapshot.return_value=(None,1200,1,None,True,1,control.time.perf_counter_ns())
        api.watch_stop=Mock()
        api.watch_stop.wait.return_value=False
        api._send=Mock(side_effect=TimeoutError('keepalive lost'))
        api._watch()
        self.assertTrue(api.cancelled.is_set())
        api.ser.write.assert_called_with(b'ABORT\n')

    def test_start_timeout_recovers_and_preserves_raw(self):
        with tempfile.TemporaryDirectory() as temp:
            api=control.Experiment()
            api.ser=Mock(is_open=True)
            api.communication_online=True
            api.lep=Mock(error=None)
            api.lep.snapshot.return_value=(None,1200,1,None,False,0,control.time.perf_counter_ns())
            def connect(): api.accepted=control.parse_config(config())
            api.connect=connect
            api.read_config=lambda:control.parse_config(config())
            api._send=Mock(side_effect=lambda command,*args,**kwargs:'ACK,'+command.split()[0])
            api._watch=lambda:None
            def start():
                api.folder=Path(temp)
                (api.folder/'leptrino_raw.csv').write_text('raw remains')
                api.start_requested=True
                raise TimeoutError('accepted response lost')
            with patch.object(control.experiment.Experiment.__bases__[0],'initiate_experiment',side_effect=start), patch.object(control.experiment.Experiment.__bases__[0],'abort') as recover:
                with self.assertRaises(TimeoutError): api.initiate_experiment()
                recover.assert_called_once()
            self.assertEqual((Path(temp)/'leptrino_raw.csv').read_text(),'raw remains')
            self.assertTrue((Path(temp)/'sync_info.json').exists())


class BinaryTests(unittest.TestCase):
    def fixture(self, folder, schema, command=0, flags=(1,0,0), kr=.1, fault=0):
        control_log=schema=='RFOB002'; rfob=schema.startswith('RFOB')
        row_struct=binary.CONTROL_ROW if control_log else binary.RFOB_ROW if rfob else binary.ROW
        firmware=control.experiment.FIRMWARE_ID if control_log else 'AK80_Leptrino_RFOB_test' if rfob else 'AK80_Leptrino_backdrive_power-off'
        metadata=f'# firmware={firmware}\n# schema={schema}\n# torque_limit_nm=1\n'.encode()
        values=(500,0,0,490,1,10,123,0.,0.,command,0.,0)
        if rfob: values+=(.5,0.,0.,2,fault)
        if control_log: values+=(kr,command,command,*flags)
        path=folder/'log.bin'
        path.write_bytes(binary.HEADER.pack(b'RFOBSD02' if control_log else b'RFOBSD01' if rfob else binary.MAGIC,
                         1,binary.HEADER.size+len(metadata),row_struct.size,len(metadata),500,500,0)+metadata+
                         row_struct.pack(*values)+binary.FOOTER.pack(b'ENDRF002' if control_log else b'ENDRF001' if rfob else binary.END_MAGIC,1,0,1,1000,0))
        return path

    def test_all_schemas_and_nonzero_control_preserved(self):
        for schema in ('BACKDRV1','RFOB001','RFOB002'):
            with self.subTest(schema=schema),tempfile.TemporaryDirectory() as temp:
                folder=Path(temp); src=self.fixture(folder,schema,.25 if schema=='RFOB002' else 0)
                result=binary.convert(src,folder/'out.csv')
                self.assertEqual(result['schema'],schema)
                with (folder/'out.csv').open() as stream:
                    row=next(csv.DictReader(stream))
                if schema=='RFOB002':
                    self.assertEqual(float(row['input_torque_nm']),.25)
                    self.assertAlmostEqual(float(row['effective_kr']),.1)
                    self.assertEqual(row['rfob_feedback_enabled'],'1')

    def test_invalid_commands_flags_footer(self):
        cases=[('RFOB001',.1,{}),('RFOB002',1.1,{}),('RFOB002',math.nan,{}),
               ('RFOB002',.2,{'flags':(0,0,0)}),('RFOB002',0,{'flags':(1,2,0)}),
               ('RFOB002',.1,{'fault':1}),('RFOB002',0,{'kr':math.inf})]
        for schema,command,kw in cases:
            with self.subTest(schema=schema,command=command,kw=kw),tempfile.TemporaryDirectory() as temp:
                folder=Path(temp); src=self.fixture(folder,schema,command,**kw)
                with self.assertRaises(ValueError): binary.convert(src,folder/'out.csv')
                self.assertFalse((folder/'out.csv').exists())
        with tempfile.TemporaryDirectory() as temp:
            folder=Path(temp);src=self.fixture(folder,'RFOB002')
            src.write_bytes(src.read_bytes()[:-1])
            with self.assertRaises(ValueError): binary.convert(src,folder/'out.csv')


class IntegrationTests(unittest.TestCase):
    def test_offline_control_sync_keeps_same_cycle(self):
        from test_MIT_test_logging_sync import OfflineSyncTests
        fixture=OfflineSyncTests()
        fixture.setUp()
        try:
            folder=fixture.folder
            with (folder/'teensy_raw.csv').open() as stream: rows=list(csv.DictReader(stream))
            for i,row in enumerate(rows):
                row['feedback_raw']='0'
                row.update(dict(zip(binary.RFOB_FIELDS, ('0.5','0.1','0.2','2','0'))))
                row.update(dict(zip(binary.CONTROL_FIELDS, (str((i%10)/10),str(i%2),str(i%2),str(i%2),'0','1'))))
                row['input_torque_nm']=str(i%2)
            with (folder/'teensy_raw.csv').open('w',newline='') as stream:
                writer=csv.DictWriter(stream,fieldnames=rows[0]);writer.writeheader();writer.writerows(rows)
            (folder/'teensy_raw_metadata.txt').write_text('# firmware=AK80_Leptrino_RFOB_control_v2\n# schema=RFOB002\n# firmware_variant=AK80_Leptrino_RFOB_control_v2\n# model_id=v2_Q2\n')
            out=folder/'control.csv'
            control.experiment.resync_folder(folder,output_path=out)
            with out.open() as stream: synced=list(csv.DictReader(line for line in stream if not line.startswith('#')))
            self.assertGreater(len(synced),100)
            source={row['timestamp_us']:row for row in rows}
            for row in synced:
                original=source[row['teensy_timestamp_us']]
                self.assertEqual(row['teensy_input_torque_nm'],original['input_torque_nm'])
                for key in binary.CONTROL_FIELDS: self.assertEqual(row[key],original[key])
        finally: fixture.tearDown()

    def test_gui_settings_and_legacy_defaults(self):
        import tkinter as tk
        import experiment_gui_RFOB_control as ui
        root=tk.Tk();root.withdraw()
        try:
            with patch.object(ui.gui.ExperimentGUI,'_action'):
                screen=ui.ExperimentGUI(root)
            self.assertEqual(root.title(),'AK80 LuGre-RFOB Control Experiment')
            self.assertEqual(screen.gain.get(),'0.1')
            self.assertFalse(screen.feedback.get())
            self.assertEqual(screen.api.teensy_port,'COM4')
            self.assertEqual(screen.api.leptrino_port,'COM10')
            self.assertEqual(ui.gui.experiment.SCHEMA_ID,'RFOB002')
        finally: root.destroy()
        # Import the old GUI separately: its module still creates a BACKDRV1 API.
        import importlib.util
        spec=importlib.util.spec_from_file_location('legacy_gui_check',Path(control.__file__).with_name('experiment_gui_backdrive_power-off.py'))
        legacy=importlib.util.module_from_spec(spec);spec.loader.exec_module(legacy)
        self.assertEqual(legacy.experiment.SCHEMA_ID,'BACKDRV1')
        root=tk.Tk();root.withdraw()
        try:
            with patch.object(legacy.ExperimentGUI,'_action'): screen=legacy.ExperimentGUI(root)
            self.assertIn('Zero Torque',next(w.cget('text') for w in screen.canvas.master.winfo_children() if isinstance(w,legacy.ttk.Label) and 'Manual Backdrive' in str(w.cget('text'))))
        finally: root.destroy()

if __name__=='__main__': unittest.main()
