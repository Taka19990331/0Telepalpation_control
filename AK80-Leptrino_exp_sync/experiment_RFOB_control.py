"""Control acquisition; shared SD recovery, Leptrino and synchronization implementation."""
from pathlib import Path
import importlib.util
import math
import hashlib
import json
import threading
import time

_spec = importlib.util.spec_from_file_location('control_backdrive', Path(__file__).with_name('experiment_backdrive_power-off.py'))
experiment = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(experiment)
experiment.FIRMWARE_ID = 'AK80_Leptrino_RFOB_control_v2'
experiment.SCHEMA_ID = 'RFOB002'
PARAMETER_SHA256 = '9700a1e46f4f42197f04cf513ebe4f2690320ae7a785220573ebbc4039458323'
EXPECTED_CONTROL_TORQUE_LIMIT_NM = 7.5
EXPECTED_SAFETY_CONFIG = {
    'slew_nm_s': 0.0, 'ramp_ms': 1000.0, 'velocity_limit_rad_s': 0.0,
    'position_limit_rad': 0.0, 'keepalive_ms': 2000.0,
    'feedback_timeout_us': 20000.0, 'control_gap_us': 2000.0,
}

LEGACY_PARAMETER_FILE = Path(__file__).parent/'firmware/AK80_Leptrino_RFOB_control_v2/stribeck_parameters.json'
LEGACY_PARAMETERS = json.loads(LEGACY_PARAMETER_FILE.read_bytes())
MODEL_IDENTITIES = {
    'LUGRE': ('v2_Q2', PARAMETER_SHA256),
    'LEGACY': ('legacy_Stribeck_Q1', hashlib.sha256(json.dumps(LEGACY_PARAMETERS, sort_keys=True, separators=(',', ':')).encode('utf-8')).hexdigest()),
}


def validate_gain(value):
    gain = float(value)
    if not math.isfinite(gain):
        raise ValueError('KR must be finite')
    return gain


def parse_config(line):
    parts = line.split(',')
    if parts[0] != 'ACQ_CONFIG' or len(parts) % 2 != 1:
        raise ValueError('Malformed ACQ_CONFIG')
    result = dict(zip(parts[1::2], parts[2::2]))
    if len(result) != (len(parts)-1)//2:
        raise ValueError('Duplicate configuration key')
<<<<<<< HEAD
    expected = {'firmware': experiment.FIRMWARE_ID, 'model_id': 'v2_Q2',
                'control_firmware_id': experiment.FIRMWARE_ID,
                'control_implementation_id':'trans_controller_manual_v2',
                'estimator_implementation_id':'sha256:d82b116964142ace660d22d05e58966a4c393649ba616d444d7fd2cdba005e49',
                'parameter_sha256': PARAMETER_SHA256, 'schema': 'RFOB002'}
=======
    expected = {'firmware': experiment.FIRMWARE_ID, 'schema': 'RFOB002'}
    if (result.get('model_id'), result.get('parameter_sha256')) not in MODEL_IDENTITIES.values():
        raise ValueError('Unknown model or mismatched parameter hash')
>>>>>>> c06eb7751a42e28d1bfaf975b7d04656dc34bb02
    for key, value in expected.items():
        if result.get(key) != value:
            raise ValueError('Unexpected firmware/model configuration: '+key)
    required = {'firmware','model_id','parameter_sha256','schema','kr','feedback',
                'torque_limit_nm','slew_nm_s','ramp_ms','velocity_limit_rad_s','position_limit_rad',
                'keepalive_ms','manual_limit_ms','manual_feedback_limit_ms','feedback_timeout_us',
                'control_gap_us','period_us','kp','kd','mode'}
    missing = required-result.keys()
    if missing:
        raise ValueError('Missing configuration key: '+sorted(missing)[0])
    result['kr'] = validate_gain(result['kr'])
    if result['feedback'] not in ('0', '1'):
        raise ValueError('Invalid feedback flag')
    result['feedback'] = int(result['feedback'])
    for key in ('torque_limit_nm', 'slew_nm_s', 'ramp_ms', 'velocity_limit_rad_s',
                'position_limit_rad', 'keepalive_ms', 'manual_limit_ms', 'manual_feedback_limit_ms',
                'feedback_timeout_us', 'control_gap_us', 'period_us', 'kp', 'kd'):
        result[key] = float(result[key])
        if not math.isfinite(result[key]) or result[key] < 0:
            raise ValueError('Invalid safety configuration: '+key)
    if (result['torque_limit_nm'] != EXPECTED_CONTROL_TORQUE_LIMIT_NM or result['period_us'] != 500
            or result['kp'] != 0 or result['kd'] != 0
            or result['ramp_ms'] != 1000
            or result['manual_limit_ms'] != 0 or result['manual_feedback_limit_ms'] != 0
            or any(result[k] <= 0 for k in ('feedback_timeout_us','control_gap_us'))
            or not 500 <= result['keepalive_ms'] <= 10000):
        raise ValueError('Unsupported safety configuration')
    for key, expected_value in EXPECTED_SAFETY_CONFIG.items():
        if result[key] != expected_value:
            raise ValueError('Unexpected safety configuration: '+key)
    if result['mode'] not in ('IDLE', 'ACQUISITION', 'MANUAL'):
        raise ValueError('Unknown operation mode')
    return result


class Experiment(experiment.Experiment):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
<<<<<<< HEAD
        self.requested = {'kr': 0.5, 'feedback': 0}
=======
        self.requested = {'kr': 0.1, 'feedback': 0, 'model': 'LUGRE'}
        self.run_config = None
        self.run_requested = None
>>>>>>> c06eb7751a42e28d1bfaf975b7d04656dc34bb02
        self.accepted = None
        self.starting = False
        self.start_requested = False
        self.cancelled = threading.Event()
        self.watch_stop = threading.Event()
        self.watch_thread = None
        self.gui_heartbeat = time.monotonic()
        self.log_config = None

    def configure(self, gain, feedback, model='LUGRE'):
        if self.active or self.starting:
            raise RuntimeError('Settings are fixed during acquisition')
        if feedback not in (0, 1, False, True):
            raise ValueError('Invalid feedback setting')
        if model not in MODEL_IDENTITIES:
            raise ValueError('Unknown RFOB model')
        self.requested = {'kr': validate_gain(gain), 'feedback': int(feedback), 'model': model}

    def update_control(self, gain, feedback):
        """Apply KR and feedback state during an active acquisition."""
        if not self.active or self.starting:
            raise RuntimeError('Live settings require an active acquisition')
        if feedback not in (0, 1, False, True):
            raise ValueError('Invalid feedback setting')
        requested = {'kr': validate_gain(gain), 'feedback': int(feedback)}
        self._send(f"ACQ_KR {requested['kr']:.9g}", 'ACK,ACQ_KR')
        self._send(f"ACQ_RFOB {requested['feedback']}", 'ACK,ACQ_RFOB')
        accepted = self.read_config()
        if abs(accepted['kr']-requested['kr']) > 1e-6 or accepted['feedback'] != requested['feedback']:
            raise RuntimeError('Live control setting readback does not match request')
        self.requested = requested
        self.accepted = accepted
        self.info.setdefault('rfob_control_history', []).append(
            {'pc_time_ns':time.perf_counter_ns(), **requested})
        return accepted

    def read_config(self):
        return parse_config(self._send('ACQ_CONFIG', 'ACQ_CONFIG,'))

    def connect(self):
        result = super().connect()
        self.accepted = self.read_config()
        return result

    def emergency_stop(self, reason='Emergency stop'):
        self.cancelled.set()
        self.watch_stop.set()
        self.info['control_fault'] = reason
        # Independent of GUI busy state and normal request/response waits.
        if self.ser and self.ser.is_open:
            try:
                if not self.write_lock.acquire(timeout=.1):
                    raise TimeoutError('Serial writer is busy; Teensy watchdog will stop the session')
                old_timeout = getattr(self.ser, 'write_timeout', None)
                try:
                    if old_timeout is not None: self.ser.write_timeout = .1
                    self.ser.write(b'ABORT\n')
                finally:
                    try:
                        if old_timeout is not None: self.ser.write_timeout = old_timeout
                    except Exception:
                        pass
                    self.write_lock.release()
            except Exception as exc:
                self.info['emergency_stop_transport_error'] = str(exc)

    def _send(self, command, prefix, timeout=8):
        if command == 'ABORT':
            prefix = 'ABORT_ACCEPTED'
        if command == 'INIT_ACQUISITION':
            with self.write_lock:
                if self.cancelled.is_set(): raise RuntimeError('Start cancelled')
                self._discard_stale_response(prefix)
                self.start_requested = True
                self.ser.write((command+'\n').encode('ascii'))
                self.ser.flush()
            return self._wait_line(lambda line: line.startswith(prefix), timeout)[0]
        return super()._send(command, prefix, timeout)

    def _send_sync(self):
        if self.cancelled.is_set():
            raise RuntimeError('Acquisition cancelled')
        return super()._send_sync()

    def _before_acquisition_start(self):
        if self.cancelled.is_set():
            raise RuntimeError('Acquisition cancelled before start')
        self.verify_ready()
        if self.read_config() != self.run_config:
            raise RuntimeError('Configuration changed before acquisition start')

    def verify_ready(self):
        line = self._send('STATUS', 'STATUS,')
        parts = line.split(',')
        state = dict(zip(parts[1::2], parts[2::2]))
        if (state.get('ACTIVE') != '0' or state.get('RUNNING') != '0' or
                state.get('COMM') != '1' or
                (state.get('MOTOR'), state.get('CAN'), state.get('ID')) != ('80B','2','2')):
            raise RuntimeError('Teensy is not idle with Motor ID2/CAN2 online')
        last = self.lep.snapshot()[6]
        if self.lep.error or not last or time.perf_counter_ns()-last > 1_000_000_000:
            raise RuntimeError('Leptrino stream is not live')

    def initiate_experiment(self):
        if self.active or self.starting:
            raise RuntimeError('Acquisition already active')
        self.cancelled.clear()
        self.folder = None
        self.start_requested = False
        self.run_config = None
        self.run_requested = dict(self.requested)
        self.starting = True
        try:
            self.connect()
            if self.accepted['mode'] != 'IDLE' or self.communication_online is not True:
                raise RuntimeError('Teensy must be IDLE and motor communication online')
            received_ns = self.lep.stream_status()[0]
            if self.lep.error or not received_ns or time.perf_counter_ns()-received_ns > 1_000_000_000:
                raise RuntimeError('Leptrino stream is not live')
            self.verify_ready()
            for command, value in (('ACQ_RFOB', 0), ('ACQ_MODEL', self.requested['model']), ('ACQ_KR', self.requested['kr']), ('ACQ_RFOB', self.requested['feedback'])):
                if self.cancelled.is_set(): raise RuntimeError('Acquisition cancelled')
                ack = self._send(f'{command} {value}', f'ACK,{command}')
                if ack != f'ACK,{command}': raise RuntimeError('Malformed configuration ACK')
            accepted = self.read_config()
            if (accepted['model_id'], accepted['parameter_sha256']) != MODEL_IDENTITIES[self.requested['model']]:
                raise RuntimeError('Model readback does not match request')
            if accepted['mode'] != 'IDLE' or abs(accepted['kr']-self.requested['kr']) > 1e-6 or accepted['feedback'] != self.requested['feedback']:
                raise RuntimeError('Configuration readback does not match request')
            if any(accepted[k] != self.accepted[k] for k in self.accepted if k not in ('kr','feedback','model_id','parameter_sha256')):
                raise RuntimeError('Safety configuration changed during setup')
            self.accepted = accepted
<<<<<<< HEAD
            self.log_config = dict(accepted)
=======
            self.run_config = dict(accepted)
            self.run_requested = dict(self.requested)
>>>>>>> c06eb7751a42e28d1bfaf975b7d04656dc34bb02
            self.stop_result = None
            self.watch_stop.set()
            if self.watch_thread and self.watch_thread.is_alive():
                self.watch_thread.join(timeout=1)
                if self.watch_thread.is_alive(): raise RuntimeError('Previous heartbeat has not stopped')
            self.watch_stop = threading.Event()
            self.gui_heartbeat = time.monotonic()
            self.watch_thread = threading.Thread(target=self._watch, daemon=True, name='Control safety heartbeat')
            self.watch_thread.start()
            return super().initiate_experiment()
        except Exception:
            self.emergency_stop('Acquisition initiation failed')
            if self.start_requested and self.folder:
                self.active = True
                try:
                    self.cancelled.clear()
                    super().abort()
                except Exception as recovery_error:
                    self.info['start_failure_recovery_error'] = str(recovery_error)
            self._close_raw_files()
            self._write_sync_info()
            raise
        finally:
            self.starting = False

    def _watch(self):
        interval = min(.2, self.accepted['keepalive_ms']/4000)
        while not self.watch_stop.wait(interval):
            if self.stop_result:
                self.watch_stop.set()
                return
            try:
                received_ns, logged_ns, logging, _, _ = self.lep.stream_status()
                if (self.error or self.lep.error or not received_ns or
                    time.perf_counter_ns()-received_ns > 1_000_000_000 or
                    (logging and (not logged_ns or time.perf_counter_ns()-logged_ns > 1_000_000_000)) or
                    time.monotonic()-self.gui_heartbeat > 1):
                    raise RuntimeError('GUI, serial or Leptrino heartbeat lost')
                self._send('KEEPALIVE', 'ACK,KEEPALIVE', timeout=min(.4, interval*2))
            except Exception as exc:
                self.emergency_stop(str(exc))
                return

    def _write_sync_info(self):
        if self.folder:
            self.info.pop('power_off_keyword_note', None)
            self.sync_info.pop('zero_torque_command', None)
<<<<<<< HEAD
            conditions={**self.info.get('conditions', {}), 'control_mode':'LuGre-RFOB feedback',
                        'kp':0, 'kd':0, 'control_torque_limit_nm':EXPECTED_CONTROL_TORQUE_LIMIT_NM}
            self.info.update(experiment_type='rfob_control', protocol='LuGre-RFOB torque feedback',
                             conditions=conditions,
                             rfob_control={'requested':dict(self.requested), 'accepted':self.accepted,
                               'log_config':self.log_config,
                               'control_history':self.info.get('rfob_control_history', []),
=======
            config = self.run_config or self.accepted
            model_id = config['model_id'] if config else 'unverified'
            self.info.update(experiment_type='rfob_control', protocol=f'{model_id} torque feedback',
                             conditions={'control_mode':f'{model_id} feedback', 'kp':0, 'kd':0},
                             rfob_control={'requested':dict(self.run_requested or self.requested), 'accepted':config,
>>>>>>> c06eb7751a42e28d1bfaf975b7d04656dc34bb02
                               'torque_sign':'command = +effective_kr * tau_ext_hat',
                               'quantization':'MIT unsigned 12 bit floor, [-32,32] Nm; encoded command is not measured torque',
                               'canonical_control_data':'teensy_raw.csv (2000 Hz)'})
        super()._write_sync_info()

    def _download_teensy_sd_log(self):
        self.watch_stop.set()
<<<<<<< HEAD
        run_config = dict(self.log_config or self.accepted)
        result = super()._download_teensy_sd_log()
        self.accepted = run_config
=======
        run_config = dict(self.run_config or self.accepted)
        try:
            result = super()._download_teensy_sd_log()
        finally:
            self.accepted = run_config
>>>>>>> c06eb7751a42e28d1bfaf975b7d04656dc34bb02
        entries = dict(line[1:].strip().split('=',1) for line in (self.folder/'teensy_raw_metadata.txt').read_text().splitlines() if line.startswith('#') and '=' in line)
        estimator_id='sha256:d82b116964142ace660d22d05e58966a4c393649ba616d444d7fd2cdba005e49'
        identity = {'firmware_variant':'AK80_Leptrino_RFOB_test_v2',
                    'control_firmware_id':experiment.FIRMWARE_ID,
                    'control_implementation_id':'trans_controller_manual_v2',
                    'implementation_id':estimator_id,'estimator_implementation_id':estimator_id,
                    'estimator':'lugre-rfob-reference-zoh-v1','model_id':'v2_Q2','q_order':'2',
                    'parameter_dataset':'train_v2','n_trials':'10000','best_trial':'8356',
                    'parameter_sha256':PARAMETER_SHA256,'numeric_precision':'mixed_float32_float64',
                    'schema':'RFOB002','control_period_us':'500'}
        for key, value in identity.items():
            if entries.get(key) != value:
                raise ValueError('SD model/control identity mismatch: '+key)
        for key, value in self.accepted.items():
            if key == 'mode': continue
            if key not in entries:
                raise ValueError('Missing SD control metadata: '+key)
            if isinstance(value, (float,int)):
                if not math.isclose(float(entries[key]), value, rel_tol=1e-6, abs_tol=1e-6):
                    raise ValueError('SD configuration mismatch: '+key)
            elif entries[key] != value:
                raise ValueError('SD identity mismatch: '+key)
        return result

    def abort(self):
        self.emergency_stop('Abort requested')
        if self.active:
            self.cancelled.clear()  # Permit post-stop diagnostic SYNC.
            return super().abort()

    def finish_experiment(self):
        try:
            return super().finish_experiment()
        except Exception:
            self.emergency_stop('Finalization failed')
            raise
        finally:
            if self.stop_result: self.watch_stop.set()

    def close(self):
        if self.active or self.starting: self.emergency_stop('Application closed')
        self.watch_stop.set()
        super().close()


experiment.Experiment = Experiment
if __name__ == '__main__':
    experiment.main()
