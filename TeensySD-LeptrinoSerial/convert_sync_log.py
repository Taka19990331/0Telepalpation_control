"""Convert and validate a Teensy SYNC0001 binary log."""
import argparse
import csv
import math
import struct
from pathlib import Path

HEADER = struct.Struct('<8sIIII10I')
RECORD = struct.Struct('<IIffffI')
FOOTER = struct.Struct('<8sII')
MASK32 = 0xFFFFFFFF

def crc32(data):
    crc = MASK32
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xEDB88320 if crc & 1 else 0)
    return crc ^ MASK32

def convert(source, destination):
    source, destination = Path(source), Path(destination)
    raw = source.read_bytes()
    if len(raw) < HEADER.size + FOOTER.size:
        raise ValueError('log is truncated')
    magic, version, record_bytes, rate, start_us, *_ = HEADER.unpack_from(raw)
    if magic != b'SYNC0001' or version != 1 or record_bytes != RECORD.size or rate != 2000:
        raise ValueError('unsupported or invalid SYNC0001 header')
    footer_magic, rows, status = FOOTER.unpack_from(raw, len(raw)-FOOTER.size)
    expected = HEADER.size + rows * RECORD.size + FOOTER.size
    if footer_magic != b'ENDSYNC1' or expected != len(raw):
        raise ValueError('footer, row count, or file length mismatch')
    gaps = 0
    previous_index = None
    temp = destination.with_suffix(destination.suffix + '.partial')
    with temp.open('x', newline='', encoding='utf-8') as out:
        writer = csv.writer(out, lineterminator='\n')
        writer.writerow(('sample_index','timestamp_us','sine_1Hz','sine_10Hz','sine_50Hz','square_1Hz'))
        for i in range(rows):
            start = HEADER.size + i*RECORD.size
            rec = raw[start:start+RECORD.size]
            idx, ts, s1, s10, s50, sq, check = RECORD.unpack(rec)
            if (previous_index is not None and idx <= previous_index) or crc32(rec[:-4]) != check:
                temp.unlink(missing_ok=True)
                raise ValueError(f'invalid sample index or CRC at row {i}')
            if previous_index is not None: gaps += max(0,idx-previous_index-1)
            previous_index=idx
            if not all(math.isfinite(v) for v in (s1,s10,s50,sq)) or sq not in (0.0,1.0):
                temp.unlink(missing_ok=True)
                raise ValueError(f'invalid sample values at row {i}')
            writer.writerow((idx,ts,f'{s1:.9g}',f'{s10:.9g}',f'{s50:.9g}',f'{sq:.1f}'))
    # Keep diagnostics in a comment ahead of the CSV header.
    body = temp.read_text(encoding='utf-8')
    temp.write_text(f'#schema=SYNC0001,rows={rows},status={status},sample_index_gaps={gaps},start_us={start_us},rate_hz={rate}\n'+body,encoding='utf-8')
    temp.replace(destination)
    return rows, status, start_us, gaps

if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('binary',type=Path); p.add_argument('-o','--output',type=Path,required=True)
    a=p.parse_args()
    try:
        n,status,t0,gaps=convert(a.binary,a.output)
    except (OSError,ValueError,struct.error) as exc:
        p.exit(1,f'ERROR: {exc}\n')
    print(f'{a.output}: {n} rows, start_us={t0}, status={status}, sample_index_gaps={gaps}')
