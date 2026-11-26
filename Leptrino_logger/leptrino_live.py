"""Live six-axis Leptrino plot using the existing leptrino_logger module.

Requires Python's Tkinter and pyserial; no plotting packages required.
Start/stop CSV logging from the GUI without interrupting acquisition.
Run: python leptrino_live.py [--record] [--window 5] [--port COM10]
"""
from __future__ import annotations

import argparse
import csv
import math
import threading
import time
import tkinter as tk
from collections import deque
from datetime import datetime
from pathlib import Path
from tkinter import ttk

from leptrino_logger import Leptrino, FS, PORT, OUTPUT_DIR, CSV_HEADER

COLORS = ('#0072B2', '#D55E00', '#009E73')


class Acquisition:
    def __init__(self, port, seconds, record, output_dir):
        self.port = port
        self.log_requested = record
        self.logging = False
        self.log_count = 0
        self.log_error = None
        self.output_dir = output_dir
        self.history = deque(maxlen=math.ceil(seconds * FS) + 1)
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.status = 'Connecting...'
        self.error = None
        self.path = None
        self.rate = 0.0
        self.count = 0
        self.errors = 0
        self.tare_offset = (0.0,) * 6
        self.tare_id = 0
        self.tare_remaining = 0
        self.tare_sum = [0.0] * 6
        self.tare_n = round(0.5 * FS)
        self.thread = threading.Thread(target=self.run, name='Leptrino acquisition')

    def request_logging(self, enabled):
        with self.lock:
            if not self.stop.is_set() and self.status.startswith('Acquiring'):
                self.log_requested = bool(enabled)
                if enabled:
                    self.log_error = None

    def run(self):
        file = writer = None
        first_ns = last_ns = None
        count = 0
        log_count = 0

        def close_log():
            nonlocal file, writer
            closing_file, file = file, None
            writer = None
            error = None
            if closing_file is not None:
                try:
                    closing_file.close()
                except Exception as exc:
                    error = f'CSV close failed: {exc}'
            with self.lock:
                self.logging = False
                self.log_count = log_count
                if error:
                    self.log_error = error
                    self.log_requested = False

        def fail_log(exc):
            close_log()
            with self.lock:
                self.log_requested = False
                self.log_error = f'CSV logging failed: {exc}'

        try:
            with Leptrino(port=self.port) as sensor:
                if self.stop.is_set():
                    return
                sensor.start()
                with self.lock:
                    self.status = 'Acquiring'
                last_valid = time.monotonic()
                last_report = last_valid
                while not self.stop.is_set():
                    # The acquisition thread alone owns the CSV file. GUI only
                    # requests a transition; no serial restart or history reset.
                    with self.lock:
                        requested = self.log_requested
                    if requested and writer is None:
                        try:
                            self.output_dir.mkdir(parents=True, exist_ok=True)
                            path = self.output_dir / f'leptrino_{datetime.now():%Y%m%d_%H%M%S_%f}.csv'
                            file = path.open('x', encoding='utf-8', newline='', buffering=1024*1024)
                            log_count = 0
                            with self.lock:
                                self.path = path
                                self.log_count = 0
                            writer = csv.writer(file)
                            writer.writerow((*CSV_HEADER, *(f"{axis}_tare" for axis in CSV_HEADER[4:]), 'tare_id'))
                            file.flush()
                            with self.lock:
                                self.logging = True
                        except Exception as exc:
                            fail_log(exc)
                    elif not requested and writer is not None:
                        close_log()

                    sample = sensor.read_sample()
                    now = time.monotonic()
                    if sample is None:
                        if now - last_valid > 2.0:
                            raise TimeoutError('No valid samples for 2 seconds')
                        continue
                    last_valid = now
                    count += 1
                    if first_ns is None:
                        first_ns = sample.time_pc_ns
                    last_ns = sample.time_pc_ns
                    with self.lock:
                        if self.tare_remaining:
                            for i, v in enumerate(sample.values):
                                self.tare_sum[i] += v
                            self.tare_remaining -= 1
                            if self.tare_remaining == 0:
                                self.tare_offset = tuple(v / self.tare_n for v in self.tare_sum)
                                self.tare_id += 1
                                self.history.clear()
                        corrected = tuple(v - z for v, z in zip(sample.values, self.tare_offset))
                        tare_id = self.tare_id
                        self.history.append((sample.time_sensor_s, *corrected))
                        self.count = count
                        self.log_count = log_count
                        if now - last_report >= 0.5:
                            self.rate = (count - 1) * 1e9 / max(1, last_ns - first_ns)
                            d = sensor.diagnostics
                            self.errors = d.bcc_errors + d.length_errors + d.framing_errors + d.rejected_samples
                            last_report = now
                    if writer is not None:
                        try:
                            writer.writerow((*sample.csv_row(), *(f"{v:.9f}" for v in corrected), tare_id))
                            log_count += 1
                            if log_count % 1200 == 0:
                                file.flush()
                        except Exception as exc:
                            fail_log(exc)
                with self.lock:
                    d = sensor.diagnostics
                    self.errors = d.bcc_errors + d.length_errors + d.framing_errors + d.rejected_samples
        except Exception as exc:
            with self.lock:
                self.error = str(exc)
        finally:
            close_log()
            with self.lock:
                self.log_requested = False
                if count > 1 and last_ns > first_ns:
                    self.rate = (count - 1) * 1e9 / (last_ns - first_ns)
                self.status = 'Error' if self.error else 'Stopped'

    def request_tare(self):
        with self.lock:
            if self.count and not self.stop.is_set() and self.status.startswith('Acquiring'):
                self.tare_sum = [0.0] * 6
                self.tare_remaining = self.tare_n

    def clear_tare(self):
        with self.lock:
            if self.count and not self.stop.is_set() and self.status.startswith('Acquiring'):
                self.tare_remaining = 0
                self.tare_offset = (0.0,) * 6
                self.tare_id += 1
                self.history.clear()

    def snapshot(self):
        with self.lock:
            return list(self.history), self.status, self.error, self.count, self.rate, self.errors, self.path, self.tare_id, self.tare_remaining, self.tare_offset, self.log_requested, self.logging, self.log_count, self.log_error


def envelope(rows, column, buckets):
    """Retain both extrema in chronological order for each display bucket."""
    step = max(1, math.ceil(len(rows) / buckets))
    for start in range(0, len(rows), step):
        block = rows[start:start+step]
        lo = min(range(len(block)), key=lambda i: block[i][column])
        hi = max(range(len(block)), key=lambda i: block[i][column])
        for i in sorted({lo, hi}):
            yield block[i][0], block[i][column]


class LivePlot:
    def __init__(self, root, acquisition, seconds, refresh):
        self.root, self.acq, self.seconds = root, acquisition, seconds
        self.interval = max(1, round(1000 / refresh))
        self.closing = False
        root.title('Leptrino | 6-axis live monitor')
        root.geometry('1100x760')
        root.minsize(640, 450)
        toolbar = ttk.Frame(root, padding=8)
        toolbar.pack(fill='x')
        self.status = ttk.Label(toolbar, text='Connecting...')
        self.status.pack(side='left')
        self.stop_button = ttk.Button(toolbar, text='Stop acquisition', command=self.stop)
        self.stop_button.pack(side='right')
        ttk.Button(toolbar, text='Close', command=self.close).pack(side='right', padx=6)
        self.tare_button = ttk.Button(toolbar, text='Tare (zero)', command=self.acq.request_tare, state='disabled')
        self.tare_button.pack(side='right', padx=6)
        self.clear_button = ttk.Button(toolbar, text='Clear tare', command=self.acq.clear_tare, state='disabled')
        self.clear_button.pack(side='right')
        logging_bar = ttk.Frame(root, padding=(8, 0, 8, 4))
        logging_bar.pack(fill='x')
        self.start_log_button = ttk.Button(logging_bar, text='Start logging', command=lambda: self.acq.request_logging(True), state='disabled')
        self.start_log_button.pack(side='left')
        self.stop_log_button = ttk.Button(logging_bar, text='Stop logging', command=lambda: self.acq.request_logging(False), state='disabled')
        self.stop_log_button.pack(side='left', padx=6)
        self.log_label = ttk.Label(logging_bar, text='Logging: OFF')
        self.log_label.pack(side='left', padx=8)
        self.tare_label = ttk.Label(root, padding=(8, 0, 8, 4), text='Tare: OFF')
        self.tare_label.pack(fill='x')
        self.detail = ttk.Label(root, padding=(8, 0, 8, 6), wraplength=1000)
        self.detail.pack(fill='x')
        self.canvases = [tk.Canvas(root, bg='white', highlightthickness=0) for _ in range(2)]
        for canvas in self.canvases:
            canvas.pack(fill='both', expand=True, padx=8, pady=4)
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.acq.thread.start()
        self.root.after(0, self.update)

    def stop(self):
        self.acq.stop.set()
        self.stop_button.configure(state='disabled')

    def close(self):
        self.closing = True
        self.stop()

    def draw(self, c, rows, offset, names, unit, min_span):
        c.delete('all')
        w, h = c.winfo_width(), c.winfo_height()
        if w < 200 or h < 100:
            return
        left, right, top, bottom = 75, w-22, 43, h-38
        c.create_text(left, 8, text=f'{"Force" if offset == 1 else "Moment"} [{unit}]', anchor='nw', font=('Arial', 11, 'bold'))
        end = max(self.seconds, rows[-1][0]) if rows else self.seconds
        begin = end - self.seconds
        if rows:
            rows = [r for r in rows if r[0] >= begin]
        if rows:
            lo = min(min(r[offset:offset+3]) for r in rows)
            hi = max(max(r[offset:offset+3]) for r in rows)
        else:
            lo, hi = -min_span/2, min_span/2
        mid = (lo+hi)/2
        span = max(min_span, (hi-lo)*1.12)
        lo, hi = mid-span/2, mid+span/2
        def xp(t): return left + (t-begin)/self.seconds*(right-left)
        def yp(v): return bottom - (v-lo)/(hi-lo)*(bottom-top)
        for i in range(5):
            v = lo+(hi-lo)*i/4
            y = yp(v)
            c.create_line(left,y,right,y,fill='#e2e8f0')
            c.create_text(left-7,y,text=f'{v:.3f}' if offset==4 else f'{v:.2f}',anchor='e',font=('Arial',9))
        for i in range(6):
            t = begin + self.seconds*i/5
            x = xp(t)
            c.create_line(x,top,x,bottom,fill='#e2e8f0')
            c.create_text(x,bottom+12,text=f'{t:.2f}',font=('Arial',9))
        if lo <= 0 <= hi:
            c.create_line(left,yp(0),right,yp(0),fill='#a0aec0',dash=(3,3))
        c.create_rectangle(left,top,right,bottom,outline='#94a3b8')
        c.create_text((left+right)/2,h-6,text='Estimated sensor time [s]',anchor='s',font=('Arial',9))
        for j,(name,color) in enumerate(zip(names,COLORS)):
            column = offset+j
            text = f'{name}: {rows[-1][column]:+.3f}' if rows else name
            c.create_text(left+j*(right-left)/3,30,text=text,fill=color,anchor='w',font=('Arial',10,'bold'))
            coords = [coord for t,v in envelope(rows,column,max(1,(right-left)//2)) for coord in (xp(t),yp(v))]
            if len(coords)>=4:
                c.create_line(*coords,fill=color,width=1)
            elif coords:
                x,y=coords
                c.create_oval(x-2,y-2,x+2,y+2,fill=color,outline=color)

    def update(self):
        rows, status, error, count, rate, errors, path, tare_id, remaining, offset, requested, logging, log_count, log_error = self.acq.snapshot()
        active = bool(count and status.startswith('Acquiring') and not self.acq.stop.is_set())
        self.tare_button.configure(state='normal' if active and not remaining else 'disabled')
        self.clear_button.configure(state='normal' if active and (remaining or any(offset)) else 'disabled')
        if remaining:
            tare_text = f'Tare: averaging ({self.acq.tare_n - remaining}/{self.acq.tare_n}) - keep unloaded and still'
        elif any(offset):
            tare_text = f'Tare: ON (event {tare_id}) | F offset: ' + ', '.join(f'{v:+.3f}' for v in offset[:3]) + ' N | M offset: ' + ', '.join(f'{v:+.4f}' for v in offset[3:]) + ' Nm'
        else:
            tare_text = 'Tare: OFF (raw values)'
        self.tare_label.configure(text=tare_text)
        self.status.configure(text=f'{status}  |  {rate:7.2f} Hz  |  {count:,} samples  |  {errors} frame/reject errors')
        pending = requested != logging
        self.start_log_button.configure(state='normal' if active and not pending and not logging else 'disabled')
        self.stop_log_button.configure(state='normal' if active and not pending and logging else 'disabled')
        if pending:
            log_text = 'Logging: starting...' if requested else 'Logging: saving...'
        elif logging:
            log_text = f'Logging: ON | {log_count:,} samples | {log_count / FS:.2f} s'
        elif log_error:
            log_text = f'Logging: ERROR | {log_count:,} rows written'
        elif path:
            log_text = f'Logging: OFF | Saved {log_count:,} samples ({log_count / FS:.2f} s)'
        else:
            log_text = 'Logging: OFF (preview only)'
        self.log_label.configure(text=log_text, foreground='#B91C1C' if log_error or logging else '#475569')
        self.detail.configure(text=error or log_error or (f'CSV: {path}' if path else f'Output: {self.acq.output_dir}'))
        self.draw(self.canvases[0],rows,1,('Fx','Fy','Fz'),'N',0.5)
        self.draw(self.canvases[1],rows,4,('Mx','My','Mz'),'Nm',0.02)
        alive = self.acq.thread.is_alive()
        if not alive:
            self.stop_button.configure(state='disabled')
        if self.closing and not alive:
            self.root.destroy()
            return
        self.root.after(self.interval if alive else 200, self.update)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default=PORT)
    parser.add_argument('--window', type=float, default=5.0, help='display history in seconds')
    parser.add_argument('--refresh', type=float, default=20.0, help='maximum GUI updates per second')
    parser.add_argument('--record', action='store_true', help='start CSV logging automatically; can stop/restart from GUI')
    parser.add_argument('--output-dir', type=Path, default=OUTPUT_DIR)
    args = parser.parse_args()
    if not math.isfinite(args.window) or not 0.5 <= args.window <= 30:
        parser.error('--window must be 0.5 to 30 seconds')
    if not math.isfinite(args.refresh) or not 1 <= args.refresh <= 60:
        parser.error('--refresh must be 1 to 60 Hz')
    root = tk.Tk()
    acq = Acquisition(args.port,args.window,args.record,args.output_dir)
    LivePlot(root,acq,args.window,args.refresh)
    try:
        root.mainloop()
    finally:
        acq.stop.set()
        acq.thread.join()
    if acq.error:
        print(f'Error: {acq.error}')
    if acq.log_error:
        print(f'Logging error: {acq.log_error}')
    if acq.path:
        print(f'Last CSV: {acq.path}')
    print(f'Samples: {acq.count}, effective rate: {acq.rate:.2f} Hz, frame/reject errors: {acq.errors}')
    return 1 if acq.error or acq.log_error else 0


if __name__ == '__main__':
    raise SystemExit(main())
