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
        if magic != MAGIC or version != 1 or record_bytes != ROW.size:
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
        if end_magic != END_MAGIC:
            raise ValueError('Missing BACKDRV1 completion footer')
        if attempted != recorded + dropped:
            raise ValueError('BACKDRV1 attempted, recorded, and dropped counts disagree')
        if size != header_bytes + recorded * ROW.size + FOOTER.size:
            raise ValueError('BACKDRV1 file size does not match its footer')

        f.seek(HEADER.size)
        metadata = f.read(metadata_bytes)
        metadata_text = metadata.decode('utf-8', 'strict')
        if 'firmware=AK80_Leptrino_backdrive_power-off' not in metadata_text or 'schema=BACKDRV1' not in metadata_text:
            raise ValueError('BACKDRV1 firmware or schema metadata mismatch')

        f.seek(header_bytes)
        previous_timestamp = previous_index = None
        index_gaps = 0
        try:
            with temp.open('x', newline='', encoding='utf-8') as out:
                writer = csv.writer(out, lineterminator='\n')
                writer.writerow(FIELDS)
                for row_number in range(recorded):
                    raw = f.read(ROW.size)
                    if len(raw) != ROW.size:
                        raise ValueError(f'Truncated BACKDRV1 record {row_number}')
                    (timestamp, index, chirp, feedback_us, sequence, age, feedback_raw,
                     position, speed, command, torque, phase) = ROW.unpack(raw)
                    if index >= attempted or (previous_index is None and index != 0) or (previous_index is not None and index <= previous_index):
                        raise ValueError(f'Invalid or non-increasing sample index at row {row_number}: got {index}')
                    if not all(math.isfinite(v) for v in (position, speed, command, torque)):
                        raise ValueError(f'Non-finite value in BACKDRV1 record {row_number}')
                    if previous_index is not None:
                        index_gaps += index - previous_index - 1
                    if previous_timestamp is not None:
                        delta = (timestamp - previous_timestamp) & 0xffffffff
                        if delta == 0 or delta >= 0x80000000:
                            raise ValueError(f'Non-monotonic Teensy timestamp at row {row_number}')
                    previous_timestamp = timestamp
                    previous_index = index
                    writer.writerow((index, timestamp, '', chirp, phase, position, speed, command, torque,
                                     feedback_us, sequence, age, feedback_raw))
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
    return {'schema': 'BACKDRV1', 'recorded_samples': recorded, 'dropped_samples': dropped,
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
