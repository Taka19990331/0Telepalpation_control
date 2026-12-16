"""Offline integration regressions; all serial/hardware operations are mocked."""
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch
from test_RFOB_control import config
import experiment_RFOB_control as control

class IntegratedControlTests(unittest.TestCase):
    def api(self, model='LUGRE'):
        api=control.Experiment();api.configure(.5,0,model)
        mid,digest=control.MODEL_IDENTITIES[model]
        api.run_config=control.parse_config(config(model_id=mid,parameter_sha256=digest))
        api.run_requested=dict(api.requested);api.accepted=dict(api.run_config)
        api.active=True;api.ser=Mock(is_open=True)
        return api

    def test_both_models_reject_wrong_implementation_and_controller(self):
        for model,(mid,digest) in control.MODEL_IDENTITIES.items():
            for key in ('control_firmware_id','control_implementation_id','estimator_implementation_id'):
                with self.subTest(model=model,key=key),self.assertRaises(ValueError):
                    control.parse_config(config(model_id=mid,parameter_sha256=digest,**{key:'bad'}))

    def test_legacy_implementation_digest_and_generated_metadata(self):
        import hashlib
        header=Path(control.__file__).parent/'firmware/AK80_Leptrino_RFOB_control_v2/stribeck_rfob.h'
        digest='sha256:'+hashlib.sha256(header.read_text(encoding='utf-8').encode('utf-8')).hexdigest()
        self.assertEqual(control.ESTIMATOR_IDENTITIES['legacy_Stribeck_Q1'],digest)
    def test_live_changes_preserve_start_and_model_and_save_history(self):
        for model in control.MODEL_IDENTITIES:
            with self.subTest(model=model),tempfile.TemporaryDirectory() as temp:
                api=self.api(model);api.folder=Path(temp)
                initial=dict(api.run_config);requested=dict(api.run_requested)
                api._send=Mock(return_value='ACK')
                for gain,feedback in ((-2.5,1),(10,0),(0,1)):
                    api.read_config=lambda: {**initial,'kr':gain,'feedback':feedback,'mode':'ACQUISITION'}
                    accepted=api.update_control(gain,feedback)
                    self.assertEqual(accepted['kr'],gain)
                    self.assertEqual(api.requested['model'],model)
                self.assertEqual(api.run_config,initial);self.assertEqual(api.run_requested,requested)
                record=json.loads((api.folder/'sync_info.json').read_text())['rfob_control']
                self.assertEqual(record['start_accepted'],initial)
                self.assertEqual(record['start_requested'],requested)
                self.assertEqual(len(record['control_history']),3)
                self.assertTrue(all(e['status']=='accepted' for e in record['control_history']))

    def test_live_failure_records_partial_change_and_stops(self):
        api=self.api();api._send=Mock(side_effect=[None,TimeoutError('lost ACK')])
        initial=dict(api.run_config)
        with self.assertRaises(TimeoutError):api.update_control(2,1)
        self.assertEqual(api.run_config,initial)
        self.assertEqual(api.control_history[0]['status'],'failed')
        api.ser.write.assert_called_with(b'ABORT\n')
        self.assertTrue(api.cancelled.is_set())

    def test_emergency_between_live_commands_never_enables_feedback(self):
        api=self.api()
        def send(*args,**kwargs):api.cancelled.set()
        api._send=Mock(side_effect=send)
        with self.assertRaisesRegex(RuntimeError,'cancelled'):api.update_control(2,1)
        self.assertEqual(api._send.call_count,1)
        api.ser.write.assert_called_with(b'ABORT\n')

    def test_cancelled_guard_on_actual_enable_writer(self):
        for command in ('ON','ACQ_RFOB 1','INIT_ACQUISITION'):
            api=self.api();api.cancelled.set()
            with self.assertRaises(RuntimeError):api._send(command,'ACK')
            api.ser.write.assert_not_called()

    def test_live_changes_blocked_during_stop_recovery_and_fault(self):
        for attr,value in (('starting',True),('finalizing',True),('stop_result',{'status':1}),('active',False)):
            api=self.api();setattr(api,attr,value);api._send=Mock()
            with self.assertRaises(RuntimeError):api.update_control(2,1)
            api._send.assert_not_called()

    def test_active_model_change_rejected(self):
        api=self.api()
        with self.assertRaises(RuntimeError):api.configure(.5,0,'LEGACY')
        self.assertEqual(api.requested['model'],'LUGRE')

    def test_recovery_success_and_failure_restore_latest_not_start(self):
        for model in control.MODEL_IDENTITIES:
            for fail in (False,True):
                with self.subTest(model=model,fail=fail),tempfile.TemporaryDirectory() as temp:
                    api=self.api(model);api.folder=Path(temp)
                    frozen=dict(api.run_config)
                    api.accepted={**frozen,'kr':-2,'feedback':0,'mode':'ACQUISITION'}
                    latest=dict(api.accepted)
                    entries={**frozen,**control.model_metadata(frozen['model_id'])}
                    (api.folder/'teensy_raw_metadata.txt').write_text(''.join(f'# {k}={v}\n' for k,v in entries.items()))
                    def transfer():
                        api.accepted=control.parse_config(config())
                        if fail:raise OSError('transfer failed')
                        return 'ok'
                    with patch.object(control.Experiment.__bases__[0],'_download_teensy_sd_log',side_effect=transfer):
                        if fail:
                            with self.assertRaises(OSError):api._download_teensy_sd_log()
                        else:self.assertEqual(api._download_teensy_sd_log(),'ok')
                    self.assertEqual(api.run_config,frozen);self.assertEqual(api.accepted,latest)
                    api.ser.write.assert_not_called()

    def test_final_config_saved_from_firmware_before_reset(self):
        with tempfile.TemporaryDirectory() as temp:
            api=self.api('LEGACY');api.folder=Path(temp)
            api.stop_result={'final_kr':'-1.75','final_feedback':0,'final_mode':'ACQUISITION'}
            api._write_sync_info()
            record=json.loads((api.folder/'sync_info.json').read_text())['rfob_control']
            self.assertEqual(record['start_accepted']['kr'],.5)
            self.assertEqual(record['final_config']['kr'],-1.75)
            self.assertEqual(record['final_config']['feedback'],0)

    def test_metadata_all_coefficients_and_historical_missing_fields(self):
        import rfob_model_metadata as metadata
        import warnings
        for model,(mid,digest) in control.MODEL_IDENTITIES.items():
            with tempfile.TemporaryDirectory() as temp:
                entries={'firmware':control.experiment.FIRMWARE_ID,**control.model_metadata(mid)}
                folder=Path(temp);path=folder/'teensy_raw_metadata.txt'
                path.write_text(''.join(f'# {k}={v}\n' for k,v in entries.items()))
                result=metadata.read_model(folder)['rfob_model']
                self.assertEqual(result['model_id'],mid)
                self.assertIn('inertia_kg_m2',result);self.assertIn('discretization',result)
                if model=='LUGRE':self.assertIn('coefficient_a00',result)
                else:self.assertIn('positive_tc',result)
                # Older model-comparison logs lack control/implementation IDs.
                path.write_text(f'# firmware={control.experiment.FIRMWARE_ID}\n# schema=RFOB002\n# firmware_variant={control.experiment.FIRMWARE_ID}\n# model_id={mid}\n# parameter_sha256={digest}\n')
                with warnings.catch_warnings(record=True):result=metadata.read_model(folder)['rfob_model']
                self.assertEqual(result['model_id'],mid)

class IntegratedGUITests(unittest.TestCase):
    def setUp(self):
        import tkinter as tk
        import experiment_gui_RFOB_control as ui
        self.ui=ui
        try:self.root=tk.Tk();self.root.withdraw()
        except tk.TclError as exc:self.skipTest(str(exc))
        with patch.object(ui.gui.ExperimentGUI,'_action'):self.screen=ui.ExperimentGUI(self.root)
        self.screen.api.run_started_ns=control.time.perf_counter_ns()
        self.screen.api.close=Mock();self.screen.api.emergency_stop=Mock()
    def tearDown(self):
        if hasattr(self,'root'):
            try:self.root.destroy()
            except Exception:pass
    def poll(self):
        with patch.object(self.ui.gui.ExperimentGUI,'poll'):self.screen.poll()
    def test_idle_active_busy_control_states(self):
        s=self.screen;s.busy=False;self.poll()
        self.assertEqual(s.selected_model.get(),'Optimized LuGre')
        self.assertEqual(str(s.model_widget['state']),'readonly')
        self.assertEqual(str(s.gain_widget['state']),'normal')
        s.api.active=True;self.poll()
        self.assertEqual(str(s.model_widget['state']),'disabled')
        self.assertEqual(str(s.gain_widget['state']),'normal')
        self.assertEqual(str(s.feedback_widget['state']),'normal')
        self.assertEqual(str(s.apply_widget['state']),'normal')
        for attr in ('busy','close_pending'):
            setattr(s,attr,True);self.poll()
            self.assertEqual(str(s.gain_widget['state']),'disabled')
            setattr(s,attr,False)
        s.api.finalizing=True;self.poll();self.assertEqual(str(s.gain_widget['state']),'disabled')
    def test_selected_and_verified_models_are_distinct(self):
        s=self.screen;s.busy=False;s.api.accepted=control.parse_config(config())
        s.selected_model.set('Legacy Stribeck');self.poll()
        self.assertEqual(s.selected_model.get(),'Legacy Stribeck');self.assertEqual(s.model.get(),'v2_Q2')
    def test_close_during_busy_requests_stop_then_waits(self):
        s=self.screen;s.busy=True;s.api.active=True
        s.close();self.assertTrue(s.close_pending);s.api.emergency_stop.assert_called_once()
        s.api.close.assert_not_called()
        s.busy=False;s.api.active=False;self.poll();s.api.close.assert_called_once()
    def test_apply_live_settings_calls_api_with_signed_gain(self):
        s=self.screen;s.api.active=True;s.gain.set('-2.5');s.feedback.set(True)
        s.api.update_control=Mock(return_value={})
        s._action=Mock(side_effect=lambda name,fn,done=None:fn())
        s.apply_control();s.api.update_control.assert_called_once_with('-2.5',True)
    def test_apply_rejects_nonfinite_without_sending(self):
        s=self.screen;s.api.active=True;s._action=Mock();s.message=Mock()
        for value in ('nan','inf','-inf'):
            s.gain.set(value);s.apply_control()
        s._action.assert_not_called();self.assertEqual(s.message.call_count,3)
    def test_close_idle_closes_without_emergency(self):
        s=self.screen;s.busy=False;s.close();s.api.close.assert_called_once();s.api.emergency_stop.assert_not_called()

if __name__=='__main__':unittest.main()
