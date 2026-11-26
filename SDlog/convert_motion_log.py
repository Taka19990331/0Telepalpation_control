"""Convert ConstVel1, StepTor1, and VelRamp1 raw SD logs to CSV (stdlib only)."""
import argparse
import csv
from pathlib import Path
import struct
from datetime import datetime, timezone, timedelta

HEADERS = {
    b'CONSTVL1': (60, b'ENDCV001', 'constvel',
        'timestamp_us,command_rad_s,position_rad,velocity_rad_s,torque_estimate_nm,i_torque_command_nm,stage,error_code,feedback_valid'),
    b'STEPTOR1': (60, b'ENDST001', 'steptor',
        'timestamp_us,command_torque_nm,position_rad,velocity_rad_s,torque_estimate_nm,feedforward_torque_command_nm,stage,error_code,feedback_valid'),
    b'VELRAMP1': (68, b'ENDVR001', 'velramp',
        'timestamp_us,command_rad_s,position_rad,velocity_rad_s,torque_estimate_nm,i_torque_command_nm,stage,error_code,feedback_valid'),
}
ROW = struct.Struct('<I5f4B')
FOOTER = struct.Struct('<8sII')

RFOB_MAGIC = b'RFOBFR2\x00'
RFOB_END_MAGIC = b'ENDRFR2\x00'
RFOB_HEADER = struct.Struct('<8s7I')
RFOB_ROW = struct.Struct('<II11fII11fII4f4B')
RFOB_FOOTER = struct.Struct('<8s5I')
assert RFOB_HEADER.size == 36
assert RFOB_ROW.size == 132
assert RFOB_FOOTER.size == 28
RFOB3_MAGIC = b'RFOBFR3\x00'
RFOB3_END_MAGIC = b'ENDRFR3\x00'
RFOB3_ROW = struct.Struct('<II11fII11fII4f5B3x')
assert RFOB3_ROW.size == 136
JST = timezone(timedelta(hours=9))

MOTOR_COLUMNS = [
    'position_rad', 'velocity_rad_s', 'torque_feedback_nm',
    'rfob_external_nm', 'rfob_friction_nm', 'rfob_gravity_nm',
    'tau_R_nm', 'tau_G_nm', 'tau_friction_ff_nm', 'tau_command_nm',
    'torque_bias_nm', 'rx_sequence', 'rx_age_us',
]
RFOB_COLUMNS = (['timestamp_us', 'sample_index']
    + ['M1_' + c for c in MOTOR_COLUMNS]
    + ['M2_' + c for c in MOTOR_COLUMNS]
    + ['KR1', 'KR2', 'KF1', 'KF2', 'enabled', 'run_state', 'fault_reason', 'flags'])
RFOB3_COLUMNS = RFOB_COLUMNS + ['mode_id']


def convert_rfob(source, destination, version3=False):
    source, destination = Path(source), Path(destination)
    temp = destination.with_suffix(destination.suffix + '.partial')
    try:
        size = source.stat().st_size
        with source.open('rb') as f:
            raw = f.read(RFOB_HEADER.size)
            if len(raw) != RFOB_HEADER.size:
                raise ValueError('Truncated RFOB header')
            (magic, version, header_bytes, record_bytes, metadata_bytes,
             period_us, start_us, start_epoch) = RFOB_HEADER.unpack(raw)
            expected_magic = RFOB3_MAGIC if version3 else RFOB_MAGIC
            expected_end_magic = RFOB3_END_MAGIC if version3 else RFOB_END_MAGIC
            row_struct = RFOB3_ROW if version3 else RFOB_ROW
            columns = RFOB3_COLUMNS if version3 else RFOB_COLUMNS
            if magic != expected_magic:
                raise ValueError('Invalid RFOB magic')
            if version != 1 or record_bytes != row_struct.size:
                raise ValueError('Unsupported RFOB version or record size')
            if period_us == 0:
                raise ValueError('Invalid RFOB control period')
            if header_bytes != RFOB_HEADER.size + metadata_bytes:
                raise ValueError('Invalid RFOB metadata length')
            if size < header_bytes + RFOB_FOOTER.size:
                raise ValueError('Truncated RFOB log')
            metadata_raw = f.read(metadata_bytes)
            if len(metadata_raw) != metadata_bytes:
                raise ValueError('Truncated RFOB metadata')
            try:
                metadata = metadata_raw.decode('utf-8')
            except UnicodeDecodeError as exc:
                raise ValueError('Invalid UTF-8 RFOB metadata') from exc
            f.seek(-RFOB_FOOTER.size, 2)
            footer_raw = f.read(RFOB_FOOTER.size)
            end_magic, rows, dropped, attempted, end_us, reason = RFOB_FOOTER.unpack(footer_raw)
            if end_magic != expected_end_magic:
                raise ValueError('Missing RFOB completion footer')
            if size != header_bytes + rows * row_struct.size + RFOB_FOOTER.size:
                raise ValueError('RFOB footer or row count mismatch')
            if attempted != rows + dropped:
                raise ValueError('RFOB attempted/dropped count mismatch')
            f.seek(header_bytes)
            stamp = datetime.fromtimestamp(start_epoch, JST).isoformat(timespec='seconds') if start_epoch else 'unknown'
            generated = {'firmware', 'schema', 'format_version', 'start_datetime',
                         'start_timestamp_us', 'control_period_us', 'sample_frequency_hz'}
            try:
                with temp.open('x', newline='', encoding='utf-8') as out:
                    firmware = 'trans_ctrl_RFOB_Gravity_Fric2_Sync' if version3 else 'trans_ctrl_RFOB_Gravity_Fric2_SD'
                    schema = 'RFOBFR3' if version3 else 'RFOBFR2'
                    out.write(f'# firmware={firmware}\n# schema={schema}\n# format_version={version}\n')
                    out.write(f'# start_datetime={stamp}\n# start_timestamp_us={start_us}\n')
                    out.write(f'# control_period_us={period_us}\n# sample_frequency_hz={1000000 / period_us:g}\n')
                    for line in metadata.splitlines():
                        if not line.startswith('# ') or '=' not in line:
                            continue
                        key = line[2:].split('=', 1)[0]
                        if key not in generated:
                            out.write(line + '\n')
                    out.write(f'# recorded_samples={rows}\n# dropped_samples={dropped}\n# attempted_samples={attempted}\n# stop_reason={reason}\n# end_timestamp_us={end_us}\n\n')
                    out.write(','.join(columns) + '\n')
                    writer = csv.writer(out, lineterminator='\n')
                    for index in range(rows):
                        row = f.read(row_struct.size)
                        if len(row) != row_struct.size:
                            raise ValueError(f'Truncated RFOB row {index}')
                        writer.writerow(row_struct.unpack(row)[:len(columns)])
                temp.replace(destination)
            except Exception:
                temp.unlink(missing_ok=True)
                raise
    except OSError:
        temp.unlink(missing_ok=True)
        raise
    return rows, dropped


def convert(source, destination):
    source = Path(source)
    with source.open('rb') as f:
        magic = f.read(8)
    if magic == RFOB_MAGIC:
        return convert_rfob(source, destination)
    if magic == RFOB3_MAGIC:
        return convert_rfob(source, destination, version3=True)
    with source.open('rb') as f:
        magic = f.read(8)
        if magic not in HEADERS:
            raise ValueError(f'unsupported motion log magic: {magic!r}')
        header_size, footer_magic, name, columns = HEADERS[magic]
        f.seek(0)
        header = f.read(header_size)
        if len(header) != header_size or struct.unpack_from('<I', header, 24)[0] != ROW.size:
            raise ValueError('invalid or truncated header')
        if source.stat().st_size < header_size + FOOTER.size:
            raise ValueError('truncated log')
        f.seek(-FOOTER.size, 2)
        end_magic, rows, status = FOOTER.unpack(f.read(FOOTER.size))
        header_rows = struct.unpack_from('<I', header, 28)[0]
        if (end_magic != footer_magic or header_rows != rows or
                source.stat().st_size != header_size + rows * ROW.size + FOOTER.size):
            raise ValueError('footer or row count mismatch')
        f.seek(header_size)
        output = Path(destination)
        temp = output.with_suffix(output.suffix + '.partial')
        try:
            with temp.open('x', newline='', encoding='utf-8') as out:
                out.write(f'# source_format={name},status={status},rows={rows}\n')
                out.write('# source_header_hex=' + header.hex() + '\n')
                out.write(columns + '\n')
                writer = csv.writer(out, lineterminator='\n')
                for index in range(rows):
                    raw = f.read(ROW.size)
                    if len(raw) != ROW.size:
                        raise ValueError(f'truncated row {index}')
                    timestamp, *values = ROW.unpack(raw)
                    writer.writerow([timestamp, *values[:5], *values[5:8]])
            temp.replace(output)
        except Exception:
            temp.unlink(missing_ok=True)
            raise
    return rows, status


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('binary', type=Path)
    p.add_argument('-o', '--output', type=Path, required=True)
    args = p.parse_args()
    try:
        with args.binary.open('rb') as source_file:
            is_rfob = source_file.read(8) in (RFOB_MAGIC, RFOB3_MAGIC)
        rows, status = convert(args.binary, args.output)
    except (OSError, ValueError, struct.error) as exc:
        p.exit(1, f'ERROR: {exc}\n')
    if is_rfob:
        print(f'{args.output}: {rows} rows, dropped={status}')
    else:
        print(f'{args.output}: {rows} rows, status={status}')
