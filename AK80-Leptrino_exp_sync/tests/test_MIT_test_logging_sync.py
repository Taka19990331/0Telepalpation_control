import csv
import hashlib
import json
import sys
import tempfile
import unittest
from collections import deque
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import experiment_MIT_test as experiment
import leptrino_logger as lep


class ChunkSerial:
    def __init__(self, chunks):
        self.chunks = deque(chunks)

    @property
    def in_waiting(self):
        return len(self.chunks[0]) if self.chunks else 0

    def read(self, count):
        if not self.chunks:
            return b''
        chunk = self.chunks.popleft()
        if len(chunk) > count:
            self.chunks.appendleft(chunk[count:])
            return chunk[:count]
        return chunk


def wire_frame(payload):
    body = bytes((len(payload) + 1,)) + payload
    bcc = 0x03
    for value in body:
        bcc ^= value
    return b'\x10\x02' + body + b'\x10\x03' + bytes((bcc,))


class FrameBatchTests(unittest.TestCase):
    def test_two_frames_share_one_read_timestamp_and_have_distinct_indices(self):
        data = wire_frame(bytes((0x32, 1, 2))) + wire_frame(bytes((0x32, 3, 4)))
        reader = lep.FrameReader(ChunkSerial([data]), lep.Diagnostics())
        first, first_meta = reader.read()
        second, second_meta = reader.read()
        self.assertNotEqual(first, second)
        self.assertEqual(first_meta['read_batch_id'], second_meta['read_batch_id'])
        self.assertEqual(first_meta['read_batch_bytes'], len(data))
        self.assertEqual(first_meta['pc_read_end_ns'], second_meta['pc_read_end_ns'])
        self.assertEqual([first_meta['frame_index_in_batch'], second_meta['frame_index_in_batch']], [0, 1])

    def test_frame_split_across_reads_uses_terminating_batch_metadata(self):
        data = wire_frame(bytes((0x32, 5, 6)))
        reader = lep.FrameReader(ChunkSerial([data[:4], data[4:]]), lep.Diagnostics())
        packet, metadata = reader.read()
        self.assertIsNotNone(packet)
        self.assertEqual(metadata['read_batch_id'], 1)
        self.assertEqual(metadata['read_batch_bytes'], len(data) - 4)
        self.assertEqual(metadata['frame_index_in_batch'], 0)


class OfflineSyncTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.folder = Path(self.temp.name)
        self.wrap = experiment.WRAP
        self.base_teensy_us = self.wrap - 100_000
        self.pc_base_ns = 5_000_000_000_000_000
        self.true_ns_per_us = 1000.2
        self.teensy_count = 6000
        self.dropped = set(range(2000, 2016))
        self._write_sync_rows('pre', self.base_teensy_us - 50000)
        self._write_sync_rows('post', self.base_teensy_us + self.teensy_count * 500 + 50000)
        self._write_teensy()
        self._write_leptrino()
        info = {
            'execution_status': 'aborted',
            'conditions': {'teensy_sampling_frequency_hz': 2000.0},
            'leptrino_zero_offset': [0.0] * 6,
            'leptrino_logged_samples': 3600,
            'invalid_teensy_data_rows': 0,
            'teensy_sample_queue_overruns': 0,
            'leptrino_diagnostics_start': {'valid_frames': 10, 'bcc_errors': 2, 'length_errors': 1,
                                           'framing_errors': 0, 'rejected_samples': 1},
            'leptrino_diagnostics_end': {'valid_frames': 3610, 'bcc_errors': 3, 'length_errors': 1,
                                         'framing_errors': 2, 'rejected_samples': 4},
            'synchronized_csv_filename': 'AK80_Leptrino_MIT_test_synthetic.csv',
        }
        (self.folder / 'sync_info.json').write_text(json.dumps(info), encoding='utf-8')

    def tearDown(self):
        self.temp.cleanup()

    def _pc_for(self, teensy_us):
        return int(self.pc_base_ns + self.true_ns_per_us * (teensy_us - self.base_teensy_us))

    def _write_sync_rows(self, label, anchor_us):
        rows = []
        for i in range(experiment.SYNC_TRIALS):
            t_us = anchor_us + i - 50
            mid = self._pc_for(t_us)
            rtt = 10000 + i * 100
            rows.append({'trial_index': i, 't0_ns': mid - rtt // 2, 't1_ns': mid + rtt // 2,
                         'teensy_us': t_us & 0xffffffff, 'teensy_us_unwrapped': t_us,
                         'rtt_ns': rtt, 'pc_mid_ns': mid, 'sync_response_pc_ns': mid + 200})
        experiment.write_sync_trials(self.folder, label, rows)

    def _write_teensy(self):
        fields = ('sample_index', 'timestamp_us', 'pc_receive_timestamp_ns', 'chirp_index', 'phase',
                  'position_rad', 'speed_rad_s', 'input_torque_nm', 'ak_output_torque_estimate_nm',
                  'feedback_rx_timestamp_us', 'feedback_sequence', 'feedback_age_us')
        with (self.folder / 'teensy_raw.csv').open('w', newline='', encoding='utf-8') as f:
            writer = csv.DictWriter(f, fieldnames=fields)
            writer.writeheader()
            for i in range(self.teensy_count):
                if i in self.dropped:
                    continue
                t_us_abs = self.base_teensy_us + i * 500
                t_raw = t_us_abs & 0xffffffff
                mapped = self._pc_for(t_us_abs)
                seq = i // 10
                fb_abs = self.base_teensy_us + seq * 5000
                writer.writerow({'sample_index': i, 'timestamp_us': t_raw,
                    'pc_receive_timestamp_ns': mapped + (i % 8) * 100000,
                    'chirp_index': min(18, i // 500 + 1), 'phase': 1,
                    'position_rad': i * 0.001, 'speed_rad_s': 0.1,
                    'input_torque_nm': 0.3, 'ak_output_torque_estimate_nm': 0.25,
                    'feedback_rx_timestamp_us': fb_abs & 0xffffffff,
                    'feedback_sequence': seq, 'feedback_age_us': t_us_abs - fb_abs})

    def _write_leptrino(self):
        fields = (*lep.CSV_HEADER, *(f'{axis}_tare' for axis in lep.AXES))
        sample_period_ns = 1e9 / 1200.0 * 1.0001
        with (self.folder / 'leptrino_raw.csv').open('w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerow(fields)
            for i in range(3600):
                batch = i // 4
                frame = i % 4
                ideal = self.pc_base_ns + int(i * sample_period_ns)
                read_end = self.pc_base_ns + int((batch * 4 + 4) * sample_period_ns) + 1500000
                parse_ns = read_end + frame * 100
                read_start = read_end - 3000000
                values = [f'{i + axis / 10:.6f}' for axis in range(6)]
                writer.writerow((i, f'{i / 1200:.9f}', f'{(parse_ns-self.pc_base_ns)/1e9:.9f}',
                    parse_ns, read_start, read_end, parse_ns, batch, 128, frame,
                    *values, *values))

    def test_offline_resync_uses_saved_logs_and_reports_rollover_delay_and_gaps(self):
        raw_digests = {name: hashlib.sha256((self.folder / name).read_bytes()).hexdigest()
                       for name in ('teensy_raw.csv', 'leptrino_raw.csv')}
        info = experiment.resynchronize_folder(self.folder)
        self.assertEqual(info['execution_status'], 'aborted')
        self.assertAlmostEqual(info['sync_transform']['teensy_drift_ppm'], 200.0, delta=2.0)
        self.assertGreater(info['diagnostics']['teensy_sample_index_missing_count'], len(self.dropped))
        self.assertGreater(info['diagnostics']['teensy_pc_receive_minus_affine_sample_time_ns']['max'], 0)
        self.assertAlmostEqual(info['diagnostics']['teensy_control_period_us']['mean'], 500.0, delta=0.01)
        self.assertGreater(info['diagnostics']['teensy_observed_record_interval_us']['max'], 8000.0)
        self.assertEqual(info['diagnostics']['leptrino_error_counter_delta']['bcc_errors'], 1)
        self.assertEqual(info['diagnostics']['teensy_expected_sample_count'], 792000)
        self.assertGreater(info['diagnostics']['leptrino_samples_excluded'], 0)
        self.assertTrue((self.folder / 'teensy_raw.csv').exists())
        self.assertTrue((self.folder / 'leptrino_raw.csv').exists())
        self.assertEqual(raw_digests['teensy_raw.csv'], hashlib.sha256((self.folder / 'teensy_raw.csv').read_bytes()).hexdigest())
        self.assertEqual(raw_digests['leptrino_raw.csv'], hashlib.sha256((self.folder / 'leptrino_raw.csv').read_bytes()).hexdigest())
        self.assertEqual(len(experiment.read_sync_trials(self.folder, 'pre')), experiment.SYNC_TRIALS)
        self.assertEqual(len(experiment.read_sync_trials(self.folder, 'post')), experiment.SYNC_TRIALS)
        with (self.folder / 'sync_diagnostics.csv').open(newline='', encoding='utf-8') as f:
            excluded = list(csv.DictReader(f))
        self.assertTrue(any(row['reason'] == 'teensy_interval_exceeds_3ms' for row in excluded))
        with (self.folder / 'AK80_Leptrino_MIT_test_synthetic.csv').open(newline='', encoding='utf-8') as f:
            header = next(line for line in f if not line.startswith('#'))
        self.assertTrue(header.startswith('time_common_s,chirp_index,phase,teensy_timestamp_us'))
        self.assertIn('leptrino_pc_read_end_ns', header)

    def test_nominal_experiment_sample_count(self):
        self.assertEqual(experiment.EXPECTED_TEENSY_SAMPLES, 792000)


if __name__ == '__main__':
    unittest.main()
