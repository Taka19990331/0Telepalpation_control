"""Convert and validate the Teensy BACKDRV1 binary log to teensy_raw.csv."""
from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path
import struct

HEADER = struct.Struct('<8s7I')
ROW = struct.Struct('<7I4fB3x')
FOOTER = struct.Struct('<8s5I')
MAGIC = b'BACKSD01'
END_MAGIC = b'ENDBD001'
RFOB_ROW = struct.Struct('<7I4fB3x3f2I')
CONTROL_ROW = struct.Struct('<7I4fB3x3f2I3f3B1x')
assert RFOB_ROW.size == 68 and CONTROL_ROW.size == 84
CONTROL_FIELDS = ('effective_kr', 'torque_unlimited_nm', 'mit_encoded_torque_nm',
                  'rfob_feedback_enabled', 'torque_saturated', 'torque_slew_limited')
RFOB_FIELDS = ('tau_ext_hat_nm','velocity_hat_rad_s','tau_friction_hat_nm',
               'estimator_execution_time_us','estimator_fault')
FIELDS = ('sample_index', 'timestamp_us', 'pc_receive_timestamp_ns', 'chirp_index', 'phase',
          'position_rad', 'speed_rad_s', 'input_torque_nm', 'ak_output_torque_estimate_nm',
          'feedback_rx_timestamp_us', 'feedback_sequence', 'feedback_age_us', 'feedback_raw')


def convert(source: Path, destination: Path) -> dict:
    source, destination = Path(source), Path(destination)
    temp = destination.with_suffix(destination.suffix + '.partial')
    metadata_path = destination.with_name(destination.stem + '_metadata.txt')
    size = source.stat().st_size
    with source.open('rb') as f:
        raw_header = f.read(HEADER.size)
        if len(raw_header) != HEADER.size:
            raise ValueError('Truncated BACKDRV1 header')
        magic, version, header_bytes, record_bytes, metadata_bytes, period_us, start_us, start_epoch = HEADER.unpack(raw_header)
        control = magic == b'RFOBSD02'
        rfob = magic in (b'RFOBSD01', b'RFOBSD02')
        row_struct = CONTROL_ROW if control else RFOB_ROW if rfob else ROW
        schema = 'RFOB002' if control else 'RFOB001' if rfob else 'BACKDRV1'
        firmware = 'AK80_Leptrino_RFOB_control_v2' if control else 'AK80_Leptrino_RFOB_test' if rfob else 'AK80_Leptrino_backdrive_power-off'
        if magic not in (MAGIC,b'RFOBSD01',b'RFOBSD02') or version != 1 or record_bytes != row_struct.size:
            raise ValueError('Unsupported BACKDRV1 schema or record size')
        if period_us != 500 or header_bytes != HEADER.size + metadata_bytes:
            raise ValueError('Invalid BACKDRV1 header dimensions or control period')
        if size < header_bytes + FOOTER.size:
            raise ValueError('Truncated BACKDRV1 log')
        metadata = f.read(metadata_bytes)
        if len(metadata) != metadata_bytes:
            raise ValueError('Truncated BACKDRV1 metadata')
        f.seek(-FOOTER.size, 2)
        end_magic, recorded, dropped, attempted, end_us, stop_reason = FOOTER.unpack(f.read(FOOTER.size))
        if end_magic != (b'ENDRF002' if control else b'ENDRF001' if rfob else END_MAGIC):
            raise ValueError('Missing BACKDRV1 completion footer')
        if attempted != recorded + dropped:
            raise ValueError('BACKDRV1 attempted, recorded, and dropped counts disagree')
        if size != header_bytes + recorded * row_struct.size + FOOTER.size:
            raise ValueError('BACKDRV1 file size does not match its footer')

        f.seek(HEADER.size)
        metadata = f.read(metadata_bytes)
        metadata_text = metadata.decode('utf-8', 'strict')
        if f'firmware={firmware}\n' not in metadata_text or f'schema={schema}\n' not in metadata_text:
            raise ValueError('BACKDRV1 firmware or schema metadata mismatch')

        safety_limit = None
        if control:
            entries = {}
            for line in metadata_text.splitlines():
                if line.startswith('#') and '=' in line:
                    key, value = line[1:].strip().split('=', 1)
                    if key in entries: raise ValueError('Duplicate SD metadata key')
                    entries[key] = value
            safety_limit = float(entries['torque_limit_nm'])
            if not math.isfinite(safety_limit) or not 0 < safety_limit <= 32:
                raise ValueError('Invalid torque safety limit')

        f.seek(header_bytes)
        previous_timestamp = previous_index = None
        index_gaps = 0
        try:
            with temp.open('x', newline='', encoding='utf-8') as out:
                writer = csv.writer(out, lineterminator='\n')
                writer.writerow(FIELDS + ((RFOB_FIELDS + CONTROL_FIELDS if control else RFOB_FIELDS) if rfob else ()))
                for row_number in range(recorded):
                    raw = f.read(row_struct.size)
                    if len(raw) != row_struct.size:
                        raise ValueError(f'Truncated BACKDRV1 record {row_number}')
                    values = row_struct.unpack(raw)
                    extras = values[12:]
                    (timestamp, index, chirp, feedback_us, sequence, age, feedback_raw,
                     position, speed, command, torque, phase) = values[:12]
                    if index >= attempted or (previous_index is not None and index <= previous_index):
                        raise ValueError(f'Invalid or non-increasing sample index at row {row_number}: got {index}')
                    flagged = rfob and extras[4] == 1
                    if rfob and (extras[4] not in (0,1) or (not control and command != 0)):
                        raise ValueError('Invalid RFOB fault flag or nonzero torque command')
                    if control:
                        kr, unlimited, encoded, enabled, saturated, slew = extras[5:]
                        if not all(math.isfinite(v) for v in (command, kr, unlimited, encoded)):
                            raise ValueError('Nonfinite control command')
                        if not 0 <= kr <= 1 or any(v not in (0, 1) for v in (enabled, saturated, slew)):
                            raise ValueError('Invalid control gain or flag')
                        if abs(command) > safety_limit + 1e-6 or abs(encoded-command) > 64/4095 + 1e-6:
                            raise ValueError('Command exceeds safety/quantization bounds')
                        if (not enabled or kr == 0 or flagged) and command != 0:
                            raise ValueError('Nonzero command while feedback is disabled or faulted')
                    if rfob and not flagged and not all(math.isfinite(v) for v in extras[:3]):
                        raise ValueError('Unflagged nonfinite estimator output')
                    if not flagged and not all(math.isfinite(v) for v in (position, speed, command, torque)):
                        raise ValueError(f'Non-finite value in BACKDRV1 record {row_number}')
                    if previous_index is None:
                        index_gaps += index
                    else:
                        index_gaps += index - previous_index - 1
                    if previous_timestamp is not None:
                        delta = (timestamp - previous_timestamp) & 0xffffffff
                        if delta == 0 or delta >= 0x80000000:
                            raise ValueError(f'Non-monotonic Teensy timestamp at row {row_number}')
                    previous_timestamp = timestamp
                    previous_index = index
                    writer.writerow((index, timestamp, '', chirp, phase, position, speed, command, torque,
                                     feedback_us, sequence, age, feedback_raw) + extras)
        except Exception:
            temp.unlink(missing_ok=True)
            raise

        index_gaps += attempted - (previous_index + 1 if previous_index is not None else 0)
        if index_gaps != dropped:
            temp.unlink(missing_ok=True)
            raise ValueError(f'Sample-index gaps ({index_gaps}) do not match dropped count ({dropped})')

    temp.replace(destination)
    metadata_tmp = metadata_path.with_suffix(metadata_path.suffix + '.partial')
    metadata_tmp.write_text(metadata_text, encoding='utf-8')
    metadata_tmp.replace(metadata_path)
    return {'schema': schema, 'recorded_samples': recorded, 'dropped_samples': dropped,
            'sample_index_gaps': index_gaps,
            'attempted_samples': attempted, 'stop_reason': stop_reason, 'start_timestamp_us': start_us,
            'start_epoch': start_epoch, 'end_timestamp_us': end_us, 'control_period_us': period_us,
            'metadata_file': metadata_path.name}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('binary', type=Path)
    parser.add_argument('-o', '--output', type=Path, required=True)
    args = parser.parse_args()
    try:
        result = convert(args.binary, args.output)
    except (OSError, ValueError, struct.error, UnicodeDecodeError) as exc:
        parser.exit(1, f'ERROR: {exc}\n')
    print(f"PASS: {result['recorded_samples']} rows, dropped={result['dropped_samples']} -> {args.output}")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
