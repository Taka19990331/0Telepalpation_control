"""Leptrino PFS080YS102U6 USB logger (Windows, Python 3).

CLI: python leptrino_logger.py [--duration 10] [--port COM10]
Module: with Leptrino() as sensor: sensor.start(); sample = sensor.read_sample()
Requires: pip install pyserial
"""

from __future__ import annotations

import argparse
import csv
import math
import struct
import sys
import time
from dataclasses import dataclass
from datetime import datetime
from functools import reduce
from operator import xor
from pathlib import Path

PORT = "COM10"
BAUD = 460800
FS = 1200.0  # Confirmed on the current sensor; nominal sample rate [Hz]
OUTPUT_DIR = Path(r"C:\0Telepalpation_control\data_Leptrino")
AXES = ("Fx_N", "Fy_N", "Fz_N", "Mx_Nm", "My_Nm", "Mz_Nm")
CSV_HEADER = ("sample_index", "time_sensor_s", "time_pc_s", "time_pc_ns",
              "pc_read_start_ns", "pc_read_end_ns", "pc_parse_timestamp_ns",
              "read_batch_id", "read_batch_bytes", "frame_index_in_batch", *AXES)


def command(cmd: int) -> bytes:
    body = bytes((4, 0xFF, cmd, 0))
    bcc = reduce(xor, body, 0x03)
    return b"\x10\x02" + body.replace(b"\x10", b"\x10\x10") + b"\x10\x03" + bytes((bcc,))


@dataclass
class Diagnostics:
    read_calls: int = 0
    read_bytes: int = 0
    valid_frames: int = 0
    bcc_errors: int = 0
    length_errors: int = 0
    framing_errors: int = 0
    rejected_samples: int = 0


class FrameReader:
    """Incremental DLE/STX/ETX parser; retains partial frames across reads."""

    def __init__(self, ser, diagnostics: Diagnostics):
        self.ser = ser
        self.diagnostics = diagnostics
        self.frames = self._iter_frames()

    def read(self):
        """Return (body, timing/batch metadata), or None on read timeout."""
        return next(self.frames)

    def _iter_frames(self):
        state = 0
        body = bytearray()
        read_batch_id = 0
        while True:
            pc_read_start_ns = time.perf_counter_ns()
            chunk = self.ser.read(min(self.ser.in_waiting or 1, 65536))
            pc_read_end_ns = time.perf_counter_ns()
            self.diagnostics.read_calls += 1
            self.diagnostics.read_bytes += len(chunk)
            this_batch_id = read_batch_id
            read_batch_id += 1
            read_batch_bytes = len(chunk)
            frame_index_in_batch = 0
            if not chunk:
                yield None
                continue
            for b in chunk:
                if state == 0:
                    if b == 0x10:
                        state = 1
                elif state == 1:
                    if b == 0x02:
                        body.clear()
                        state = 2
                    elif b != 0x10:
                        state = 0
                elif state == 2:
                    if b == 0x10:
                        state = 3
                    else:
                        body.append(b)
                elif state == 3:
                    if b == 0x10:
                        body.append(b)
                        state = 2
                    elif b == 0x03:
                        state = 4
                    elif b == 0x02:
                        self.diagnostics.framing_errors += 1
                        body.clear()
                        state = 2
                    else:
                        self.diagnostics.framing_errors += 1
                        state = 0
                elif state == 4:
                    state = 0
                    frame_index = frame_index_in_batch
                    frame_index_in_batch += 1
                    if not body or body[0] != len(body):
                        self.diagnostics.length_errors += 1
                    elif reduce(xor, body, 0x03) != b:
                        self.diagnostics.bcc_errors += 1
                    else:
                        self.diagnostics.valid_frames += 1
                        pc_parse_timestamp_ns = time.perf_counter_ns()
                        metadata = {
                            "pc_read_start_ns": pc_read_start_ns,
                            "pc_read_end_ns": pc_read_end_ns,
                            "pc_parse_timestamp_ns": pc_parse_timestamp_ns,
                            "read_batch_id": this_batch_id,
                            "read_batch_bytes": read_batch_bytes,
                            "frame_index_in_batch": frame_index,
                        }
                        yield bytes(body), metadata
                if state in (2, 3) and len(body) > 255:
                    self.diagnostics.length_errors += 1
                    state = 0
                    body.clear()


@dataclass(frozen=True)
class Sample:
    sample_index: int
    time_sensor_s: float
    time_pc_s: float
    time_pc_ns: int
    pc_read_start_ns: int
    pc_read_end_ns: int
    pc_parse_timestamp_ns: int
    read_batch_id: int
    read_batch_bytes: int
    frame_index_in_batch: int
    values: tuple[float, ...]

    def csv_row(self):
        return (self.sample_index, f"{self.time_sensor_s:.9f}",
                f"{self.time_pc_s:.9f}", self.time_pc_ns,
                self.pc_read_start_ns, self.pc_read_end_ns, self.pc_parse_timestamp_ns,
                self.read_batch_id, self.read_batch_bytes, self.frame_index_in_batch,
                *(f"{v:.6f}" for v in self.values))


class Leptrino:
    """Single-owner synchronous serial acquisition module; no filtering/tare."""

    def __init__(self, port: str = PORT, baud: int = BAUD, fs: float = FS):
        if not math.isfinite(fs) or fs <= 0:
            raise ValueError("fs must be positive and finite")
        self.port, self.baud, self.fs = port, baud, fs
        self.ser = None
        self.reader = None
        self.diagnostics = Diagnostics()
        self.product_info = ""
        self.limits = ()
        self.scale = ()
        self.streaming = False
        self.sample_index = 0
        self.t0_ns = 0

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, exc_type, exc, tb):
        try:
            self.close()
        except Exception as err:
            if exc_type is None:
                raise
            print(f"Warning: cleanup failed: {err}", file=sys.stderr)

    def open(self):
        if self.ser is not None:
            raise RuntimeError("Serial port already open")
        import serial
        from serial.tools import list_ports
        # The tested sensor is STM USB CDC. Guard against sending binary
        # commands to the Teensy or a Bluetooth port if COM numbers change.
        ports = [p for p in list_ports.comports() if p.device.upper() == self.port.upper()]
        if not ports or (ports[0].vid, ports[0].pid) != (0x0483, 0x5740):
            raise RuntimeError(f"{self.port} is not the expected STM USB device (0483:5740). Check list_ports.")
        self.ser = serial.Serial(self.port, self.baud, bytesize=8, parity="N",
                                 stopbits=1, timeout=0.1, write_timeout=1.0)
        try:
            time.sleep(0.2)
            self.ser.write(command(0x33))  # stop any pre-existing stream
            time.sleep(0.2)
            self.ser.reset_input_buffer()
            self.diagnostics = Diagnostics()
            self.reader = FrameReader(self.ser, self.diagnostics)
            info = self._request(0x2A, 4)
            self.product_info = info[4:].decode("ascii", errors="replace").strip()
            if not self.product_info.startswith(
                ("PFS080YS102U6", "CFS018CA101")
            ):
                raise RuntimeError(f"Unexpected sensor: {self.product_info!r}")
            p = self._request(0x2B, 28)
            self.limits = struct.unpack_from("<6f", p, 4)
            if not all(math.isfinite(v) and v > 0 for v in self.limits):
                raise RuntimeError(f"Invalid rated capacities: {self.limits}")
            self.scale = tuple(v / 10000.0 for v in self.limits)
        except BaseException:
            self.ser.close()
            self.ser = None
            raise

    def _request(self, cmd: int, min_length: int, timeout: float = 2.0, attempts: int = 2):
        for attempt in range(attempts):
            self.ser.write(command(cmd))
            deadline = time.perf_counter() + timeout
            while time.perf_counter() < deadline:
                packet = self.reader.read()
                if packet is None:
                    continue
                p, _metadata = packet
                if len(p) >= 4 and p[2] == cmd:
                    if p[3] != 0:
                        raise RuntimeError(f"Command 0x{cmd:02X} failed: status 0x{p[3]:02X}")
                    if len(p) >= min_length:
                        return p
            if attempt + 1 < attempts:
                time.sleep(0.1)
        d = self.diagnostics
        raise TimeoutError(
            f"No valid reply for command 0x{cmd:02X} after {attempts} attempts "
            f"(read_calls={d.read_calls}, read_bytes={d.read_bytes}, valid_frames={d.valid_frames}, "
            f"BCC_errors={d.bcc_errors}, length_errors={d.length_errors}, framing_errors={d.framing_errors}). "
            "Check that the selected COM port is the Leptrino sensor and that no other program has it open."
        )

    def start(self):
        if self.ser is None or self.streaming:
            raise RuntimeError("Open an idle sensor before starting")
        self.ser.reset_input_buffer()
        self.diagnostics = Diagnostics()
        self.reader = FrameReader(self.ser, self.diagnostics)
        self.sample_index = 0
        self.t0_ns = time.perf_counter_ns()
        self.streaming = True
        self.ser.write(command(0x32))

    def read_sample(self) -> Sample | None:
        """Return one valid six-axis sample, or None after a timeout/rejected frame."""
        if not self.streaming:
            raise RuntimeError("Start measurement before reading")
        packet = self.reader.read()
        if packet is None:
            return None
        p, timing = packet
        if len(p) < 3 or p[2] != 0x32:
            return None
        if len(p) < 20 or p[3] != 0:
            self.diagnostics.rejected_samples += 1
            return None
        raw = struct.unpack_from("<6h", p, 4)
        k = self.sample_index
        self.sample_index += 1
        parse_ns = timing["pc_parse_timestamp_ns"]
        return Sample(k, k / self.fs, (parse_ns - self.t0_ns) / 1e9, parse_ns,
                      timing["pc_read_start_ns"], timing["pc_read_end_ns"], parse_ns,
                      timing["read_batch_id"], timing["read_batch_bytes"],
                      timing["frame_index_in_batch"],
                      tuple(r * s for r, s in zip(raw, self.scale)))

    def stop(self):
        if self.ser is not None and self.streaming:
            try:
                self.ser.write(command(0x33))
                self.ser.flush()
            finally:
                self.streaming = False

    def close(self):
        if self.ser is not None:
            try:
                self.stop()
            finally:
                self.ser.close()
                self.ser = None


def record(port: str, output_dir: Path, duration: float | None = None) -> Path:
    output_dir.mkdir(parents=True, exist_ok=True)
    path = output_dir / f"leptrino_{datetime.now():%Y%m%d_%H%M%S_%f}.csv"
    count = 0
    first_ns = last_ns = None
    with Leptrino(port=port) as sensor:
        print(f"Sensor: {sensor.product_info}")
        print("Rated capacities: " + ", ".join(f"{a}={v:g}" for a, v in zip(AXES, sensor.limits)))
        print(f"Output: {path}")
        print("Recording at nominal 1200 Hz. Press Ctrl+C to stop.")
        # Buffered output; no disk flush or console print per sample.
        with path.open("x", newline="", encoding="utf-8", buffering=1024 * 1024) as f:
            writer = csv.writer(f)
            writer.writerow(CSV_HEADER)
            try:
                sensor.start()
                last_rx = last_report = sensor.t0_ns
                while True:
                    now_ns = time.perf_counter_ns()
                    if duration is not None and (now_ns - sensor.t0_ns) / 1e9 >= duration:
                        break
                    sample = sensor.read_sample()
                    if sample is not None:
                        if first_ns is None:
                            first_ns = sample.time_pc_ns
                        last_ns = last_rx = sample.time_pc_ns
                        writer.writerow(sample.csv_row())
                        count += 1
                        if last_ns - last_report >= 1_000_000_000:
                            last_report = last_ns
                            rate = (count - 1) * 1e9 / (last_ns - first_ns) if last_ns > first_ns else 0
                            print(f"{sample.time_pc_s:7.2f} s | {count:8d} samples | {rate:7.2f} Hz | " +
                                  "  ".join(f"{a}={v:+.3f}" for a, v in zip(AXES, sample.values)))
                    if time.perf_counter_ns() - last_rx > 2_000_000_000:
                        raise TimeoutError("No valid measurement data for 2 seconds")
            except KeyboardInterrupt:
                print("\nStopped by user.")
            finally:
                try:
                    sensor.stop()
                finally:
                    f.flush()
                    print(f"Saved: {path}")
                    print(f"Samples written: {count}")
                    if count > 1 and last_ns > first_ns:
                        print(f"Effective host receive rate: {(count-1)*1e9/(last_ns-first_ns):.2f} Hz")
                    d = sensor.diagnostics
                    print(f"BCC errors: {d.bcc_errors}; length errors: {d.length_errors}; "
                          f"framing errors: {d.framing_errors}; rejected samples: {d.rejected_samples}")
    return path


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default=PORT)
    parser.add_argument("--duration", type=float, default=None, help="Seconds; omit to record until Ctrl+C")
    parser.add_argument("--output-dir", type=Path, default=OUTPUT_DIR)
    args = parser.parse_args()
    if args.duration is not None and (not math.isfinite(args.duration) or args.duration <= 0):
        parser.error("--duration must be positive and finite")
    try:
        record(args.port, args.output_dir, args.duration)
    except ImportError:
        print("Install pyserial: python -m pip install pyserial", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("Cancelled.", file=sys.stderr)
        return 130
    except Exception as err:
        print(f"Error: {err}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
