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
    values = dict(firmware=control.experiment.FIRMWARE_ID,
                  control_firmware_id=control.experiment.FIRMWARE_ID,
                  control_implementation_id='trans_controller_manual_v2',
                  estimator_implementation_id='sha256:d82b116964142ace660d22d05e58966a4c393649ba616d444d7fd2cdba005e49',model_id='v2_Q2',
                  parameter_sha256=control.PARAMETER_SHA256,schema='RFOB002',kr='.5',feedback='0',
                  torque_limit_nm='7.5',slew_nm_s='0',ramp_ms='1000',velocity_limit_rad_s='0',
                  position_limit_rad='0',keepalive_ms='2000',manual_limit_ms='0',
                  manual_feedback_limit_ms='0',
                  feedback_timeout_us='20000',control_gap_us='2000',period_us='500',kp='0',kd='0',mode='IDLE')
    if 'model_id' in updates and 'estimator_implementation_id' not in updates:
        values['estimator_implementation_id'] = control.ESTIMATOR_IDENTITIES.get(updates['model_id'], 'unknown')
    values.update(updates)
    return 'ACQ_CONFIG,'+','.join(str(x) for pair in values.items() for x in pair)


class ControlTests(unittest.TestCase):
    def test_gain_validation(self):
        for invalid in ('nan','inf','-inf','x',''):
            with self.subTest(invalid=invalid), self.assertRaises((ValueError,TypeError)):
                control.validate_gain(invalid)
        self.assertEqual(control.validate_gain('0'),0)
        self.assertEqual(control.validate_gain('1'),1)
        self.assertEqual(control.validate_gain('-1.5'),-1.5)
        self.assertEqual(control.validate_gain('2.0'),2.0)

    def test_identity_and_safety(self):
        self.assertEqual(control.parse_config(config())['kr'],.5)
        for key,value in (('firmware','other'),('model_id','v1'),('parameter_sha256','bad'),
                          ('schema','RFOB001'),('torque_limit_nm','nan'),('feedback','2'),
                          ('keepalive_ms','0'),('period_us','1000'),('torque_limit_nm','.31'),
                          ('manual_feedback_limit_ms','1'),('control_gap_us','nan')):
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

    def test_sync_wait_does_not_hold_serial_write_lock(self):
        api=control.Experiment(); api.ser=Mock(is_open=True)
        def wait(_predicate, _timeout):
            self.assertTrue(api.write_lock.acquire(blocking=False))
            api.write_lock.release()
            return 'SYNC,500', control.time.perf_counter_ns()
        api._wait_line=wait
        line,write_ns,receive_ns=api._send_with_timestamps('SYNC','SYNC,',3)
        self.assertEqual(line,'SYNC,500')
        self.assertLess(write_ns,receive_ns)

    def test_emergency_stop_write_lock_wait_is_bounded(self):
        api=control.Experiment(); api.ser=Mock(is_open=True)
        api.write_lock.acquire()
        try:
            started=control.time.monotonic()
            api.emergency_stop('busy writer')
            self.assertLess(control.time.monotonic()-started,.5)
            self.assertIn('watchdog',api.info['emergency_stop_transport_error'])
            api.ser.write.assert_not_called()
        finally:
            api.write_lock.release()

    def test_readback_failure_does_not_start(self):
        api=control.Experiment()
        api.ser=Mock(is_open=True)
        api.communication_online=True
        api.lep=Mock(error=None)
        api.lep.snapshot.return_value=(None,1200,1,None,False,0,control.time.perf_counter_ns())
        api.lep.stream_status.return_value=(control.time.perf_counter_ns(),None,False,1,0)
        def connect(): api.accepted=control.parse_config(config())
        api.connect=connect
        api._send=Mock(side_effect=lambda command,*args,**kwargs:'ACK,'+command.split()[0])
        api.verify_ready=Mock()
        api.read_config=lambda:control.parse_config(config(kr='.9'))
        with self.assertRaises(RuntimeError): api.initiate_experiment()
        self.assertFalse(any(c.args[0]=='INIT_ACQUISITION' for c in api._send.call_args_list))
        api.ser.write.assert_called_with(b'ABORT\n')

    def test_leptrino_liveness_uses_receive_not_file_timestamp(self):
        api=control.Experiment()
        api.ser=Mock(is_open=True)
        api.communication_online=True
        api.lep=Mock(error=None)
        api.lep.stream_status.return_value=(None,control.time.perf_counter_ns(),True,10,10)
        api.connect=lambda: setattr(api,'accepted',control.parse_config(config()))
        with self.assertRaisesRegex(RuntimeError,'Leptrino stream is not live'):
            api.initiate_experiment()
        self.assertFalse(api.start_requested)
        api.ser.write.assert_called_with(b'ABORT\n')

    def test_trans_controller_header_has_no_hardware_dependencies(self):
        header=Path(control.experiment.ROOT,'firmware','AK80_Leptrino_RFOB_control_v2','trans_controller.h').read_text()
        for forbidden in ('Arduino.h','FlexCAN','BackdriveSDLogger','Serial.'):
            self.assertNotIn(forbidden,header)
        for required in ('class TransController','setGain','setFeedback','faultStop','transTorqueCode','transTorqueFromCode'):
            self.assertIn(required,header)

    def test_manual_command_surface_and_sd_split_are_explicit(self):
        source=(Path(control.experiment.ROOT,'firmware','AK80_Leptrino_RFOB_control_v2',
                      'AK80_Leptrino_RFOB_control_v2.ino').read_text())
        for command in ('command=="S"','command=="ON"','command=="OFF"',
                        'command.startsWith("KR")','command=="X"','command == "ABORT"'):
            self.assertIn(command,source)
        self.assertNotIn('manualMode',source)
        self.assertNotIn('handleCommand(String("INIT_ACQUISITION"))',source)
        self.assertIn('estimator.update(fb.positionRad,fb.speedRadS,fb.torqueEstimateNm)',source)
        self.assertNotIn('fabsf(fb.positionRad-sessionStartPositionRad)>CONTROL_POSITION_LIMIT',source)
        self.assertIn('unwrapPosition(decoded.positionRad)',source)
        self.assertIn('next.positionRad=float(unwrapPosition(decoded.positionRad)-positionUnwrapOffsetRad)',source)
        self.assertIn('if(operationMode==OperationMode::ACQUISITION) BackdriveSDLogger::service()',source)
        self.assertIn('if (operationMode==OperationMode::ACQUISITION) {\n    BackdriveSDLogger::LogSample',source)
        self.assertIn('command.toUpperCase()',source)
        self.assertIn('COMMAND_IDLE_TIMEOUT_US',source)

    def test_sd_model_metadata_must_match_frozen_estimator_and_controller(self):
        base=control.experiment.Experiment.__bases__[0]
        with tempfile.TemporaryDirectory() as temp:
            api=control.Experiment(); api.folder=Path(temp); api.accepted=control.parse_config(config())
            identity={'firmware_variant':'AK80_Leptrino_RFOB_test_v2',
                      'control_firmware_id':control.experiment.FIRMWARE_ID,
                      'control_implementation_id':'trans_controller_manual_v2',
                      'implementation_id':'sha256:d82b116964142ace660d22d05e58966a4c393649ba616d444d7fd2cdba005e49',
                      'estimator_implementation_id':'sha256:d82b116964142ace660d22d05e58966a4c393649ba616d444d7fd2cdba005e49',
                      'estimator':'lugre-rfob-reference-zoh-v1','q_order':'2','parameter_dataset':'train_v2',
                      'n_trials':'10000','best_trial':'8356','numeric_precision':'mixed_float32_float64',
                      'control_period_us':'500'}
            identity.update(control.model_metadata('v2_Q2'))
            metadata={key:str(value) for key,value in api.accepted.items() if key!='mode'}
            metadata.update(identity)
            def write():
                (api.folder/'teensy_raw_metadata.txt').write_text(''.join(f'# {k}={v}\n' for k,v in metadata.items()))
            write()
            with patch.object(base,'_download_teensy_sd_log',return_value='ok'):
                self.assertEqual(api._download_teensy_sd_log(),'ok')
                metadata['control_implementation_id']='wrong-controller'
                write()
                with self.assertRaisesRegex(ValueError,'control identity mismatch'):
                    api._download_teensy_sd_log()

    def test_watchdog_failure_stops_without_gui(self):
        api=control.Experiment()
        api.accepted=control.parse_config(config())
        api.ser=Mock(is_open=True)
        api.lep=Mock(error=None)
        api.lep.snapshot.return_value=(None,1200,1,None,True,1,control.time.perf_counter_ns())
        api.lep.stream_status.return_value=(control.time.perf_counter_ns(),control.time.perf_counter_ns(),True,1,1)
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
            api.lep.stream_status.return_value=(control.time.perf_counter_ns(),None,False,1,0)
            def connect(): api.accepted=control.parse_config(config())
            api.connect=connect
            api.verify_ready=Mock()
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


class ModelSelectionTests(unittest.TestCase):
    def test_identity_pairs(self):
        for model_id,digest in control.MODEL_IDENTITIES.values():
            self.assertEqual(control.parse_config(config(model_id=model_id,parameter_sha256=digest))['model_id'],model_id)
            for wrong in ('bad', next(h for m,h in control.MODEL_IDENTITIES.values() if m!=model_id)):
                with self.assertRaises(ValueError): control.parse_config(config(model_id=model_id,parameter_sha256=wrong))

    def test_three_runs_select_verify_and_freeze(self):
        api=control.Experiment()
        api.ser=Mock(is_open=True); api.communication_online=True
        api.lep=Mock(error=None)
        api.lep.snapshot.return_value=(None,0,0,None,False,0,control.time.perf_counter_ns())
        api.lep.stream_status.return_value=(control.time.perf_counter_ns(),None,False,1,0)
        current={'model':'LUGRE','kr':.1,'feedback':0}
        commands=[]
        def read():
            mid,digest=control.MODEL_IDENTITIES[current['model']]
            return control.parse_config(config(model_id=mid,parameter_sha256=digest,kr=current['kr'],feedback=current['feedback']))
        def send(command,*args,**kwargs):
            commands.append(command)
            key,value=command.split()
            if key=='ACQ_MODEL': current['model']=value
            if key=='ACQ_KR': current['kr']=float(value)
            if key=='ACQ_RFOB': current['feedback']=int(value)
            return 'ACK,'+key
        api.connect=lambda:setattr(api,'accepted',read())
        api.read_config=read; api.verify_ready=Mock(); api._send=send; api._watch=lambda:None
        base=control.Experiment.__bases__[0]
        with patch.object(base,'initiate_experiment',return_value='offline'):
            for model in ('LUGRE','LEGACY','LUGRE'):
                for feedback in (0,1):
                    api.configure(0,feedback,model)
                    api.initiate_experiment()
                    self.assertEqual(commands[-4:],['ACQ_RFOB 0','ACQ_MODEL '+model,'ACQ_KR 0.0','ACQ_RFOB '+str(feedback)])
                    self.assertEqual(api.run_config['model_id'],control.MODEL_IDENTITIES[model][0])
                    frozen=dict(api.run_config)
                    api.accepted=control.parse_config(config())
                    self.assertEqual(api.run_config,frozen)
        api.watch_stop.set()

    def test_ready_requires_idle_and_correct_motor(self):
        api=control.Experiment();api.lep=Mock(error=None)
        api.lep.snapshot.return_value=(None,0,0,None,False,0,control.time.perf_counter_ns())
        api.lep.stream_status.return_value=(control.time.perf_counter_ns(),None,False,1,0)
        good='STATUS,ACTIVE,0,RUNNING,0,COMM,1,MOTOR,80B,CAN,2,ID,2'
        api._send=Mock(return_value=good);api.verify_ready()
        for old,new in (('ACTIVE,0','ACTIVE,1'),('RUNNING,0','RUNNING,1'),('COMM,1','COMM,0'),('ID,2','ID,1')):
            api._send=Mock(return_value=good.replace(old,new))
            with self.assertRaises(RuntimeError):api.verify_ready()

    def test_reconnect_does_not_replace_completed_run(self):
        with tempfile.TemporaryDirectory() as temp:
            api=control.Experiment();api.folder=Path(temp)
            model_id,digest=control.MODEL_IDENTITIES['LEGACY']
            api.run_config=control.parse_config(config(model_id=model_id,parameter_sha256=digest))
            api.run_requested={'kr':.1,'feedback':0,'model':'LEGACY'}
            api.accepted=dict(api.run_config)
            (api.folder/'teensy_raw_metadata.txt').write_text(''.join(f'# {k}={v}\n' for k,v in {**api.run_config, **control.model_metadata(model_id)}.items()))
            def reconnect():
                api.accepted=control.parse_config(config())
                api._write_sync_info()
                return 'recovered'
            with patch.object(control.Experiment.__bases__[0],'_download_teensy_sd_log',side_effect=reconnect):
                self.assertEqual(api._download_teensy_sd_log(),'recovered')
            self.assertEqual(api.accepted['model_id'],model_id)
            self.assertEqual(api.info['rfob_control']['accepted']['model_id'],model_id)
            self.assertIn(model_id,api.info['protocol'])

    def test_generated_header_and_lugre_preservation(self):
        import importlib.util, subprocess
        root=Path(control.__file__).parent
        spec=importlib.util.spec_from_file_location('legacy_generator',root/'verification/generate_stribeck_parameters.py')
        generator=importlib.util.module_from_spec(spec);spec.loader.exec_module(generator)
        firmware=root/'firmware/AK80_Leptrino_RFOB_control_v2'
        self.assertEqual((firmware/'stribeck_parameters.h').read_text(),generator.render())
        self.assertEqual((firmware/'lugre_model_metadata.h').read_text(),generator.render_lugre_metadata())
        for name in ('lugre_rfob.h','rfob_parameters.h'):
            relative=(firmware/name).relative_to(root.parent).as_posix()
            previous=subprocess.check_output(['git','show','HEAD:'+relative],cwd=root.parent).decode()
            self.assertEqual((firmware/name).read_text(),previous.replace('\r\n','\n'))

    def test_legacy_metadata_and_csv_name(self):
        import rfob_model_metadata as metadata
        with tempfile.TemporaryDirectory() as temp:
            folder=Path(temp)
            entries={'firmware':control.experiment.FIRMWARE_ID,'schema':'RFOB002','firmware_variant':control.experiment.FIRMWARE_ID,**control.LEGACY_PARAMETERS,'parameter_sha256':control.MODEL_IDENTITIES['LEGACY'][1]}
            (folder/'teensy_raw_metadata.txt').write_text(''.join(f'# {k}={v}\n' for k,v in entries.items()))
            model=metadata.read_model(folder)['rfob_model']
            self.assertEqual(model['q_order'],1)
            self.assertNotIn('parameter_dataset',model)
            self.assertEqual(model['parameter_sha256'],control.MODEL_IDENTITIES['LEGACY'][1])
            self.assertEqual(metadata.csv_prefix(model,'fallback'),'AK80_Leptrino_RFOB_control_v2_legacy_Stribeck_Q1')


class BinaryTests(unittest.TestCase):
    def fixture(self, folder, schema, command=0, flags=(1,0,0), kr=.1, fault=0, model_metadata=''):
        control_log=schema=='RFOB002'; rfob=schema.startswith('RFOB')
        row_struct=binary.CONTROL_ROW if control_log else binary.RFOB_ROW if rfob else binary.ROW
        firmware=control.experiment.FIRMWARE_ID if control_log else 'AK80_Leptrino_RFOB_test' if rfob else 'AK80_Leptrino_backdrive_power-off'
        metadata=(f'# firmware={firmware}\n# schema={schema}\n# torque_limit_nm=1\n'+model_metadata).encode()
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

    def test_both_models_convert_with_identity(self):
        import rfob_model_metadata as identity
        for model_id,digest in control.MODEL_IDENTITIES.values():
            for feedback in (0,1):
                with self.subTest(model=model_id,feedback=feedback),tempfile.TemporaryDirectory() as temp:
                    folder=Path(temp)
                    meta=f'# firmware_variant={control.experiment.FIRMWARE_ID}\n# model_id={model_id}\n# parameter_sha256={digest}\n'
                    src=self.fixture(folder,'RFOB002',command=0,kr=0,flags=(feedback,0,0),model_metadata=meta)
                    binary.convert(src,folder/'teensy_raw.csv')
                    model=identity.read_model(folder)['rfob_model']
                    self.assertEqual((model['model_id'],model['parameter_sha256']),(model_id,digest))
                    self.assertIn(model_id.split('_')[0],identity.csv_prefix(model,'fallback'))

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
            (folder/'teensy_raw_metadata.txt').write_text(
                '# firmware=AK80_Leptrino_RFOB_control_v2\n# schema=RFOB002\n'
                '# firmware_variant=AK80_Leptrino_RFOB_test_v2\n'
                '# control_firmware_id=AK80_Leptrino_RFOB_control_v2\n'
                '# control_implementation_id=trans_controller_manual_v2\n'
                '# implementation_id=sha256:d82b116964142ace660d22d05e58966a4c393649ba616d444d7fd2cdba005e49\n'
                '# estimator_implementation_id=sha256:d82b116964142ace660d22d05e58966a4c393649ba616d444d7fd2cdba005e49\n'
                '# model_id=v2_Q2\n')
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
        try:
            root=tk.Tk();root.withdraw()
        except tk.TclError as exc:
            self.skipTest('Tk runtime unavailable: '+str(exc).splitlines()[0])
        try:
            with patch.object(ui.gui.ExperimentGUI,'_action'):
                screen=ui.ExperimentGUI(root)
            self.assertEqual(root.title(),'AK80 RFOB Control Experiment')
            self.assertEqual(screen.gain.get(),'0.5')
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
