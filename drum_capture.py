#!/usr/bin/env python3
"""Drum strike recorder for DrumCaptureReduced.ino (protocol version 3).

Detect events using per-buffer population standard deviation > 30 mV on
any enabled ADC. Keep the triggering packet and next four consecutive
packets. Ignore triggers during capture. Display original voltages in
stacked plots with nominal inter-buffer gaps and clickable event history.
History is retained in memory until the application closes.
"""
import argparse
import struct
import threading
import queue
from dataclasses import dataclass
from datetime import datetime

import numpy as np
import serial
import tkinter as tk
from tkinter import ttk
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk

MAGIC = b'ADC1'
HEADER = struct.Struct('<4sBBHIII')
VERSION = 3
VREF = 3.3
TRIGGER_MV = 30.0
EVENT_BUFFERS = 5
PINS = {1: 'A0', 2: 'A10', 3: 'A8'}

@dataclass
class Packet:
    mask: int
    n: int
    rate: int
    seq: int
    period: int
    volts: np.ndarray

    @property
    def channels(self):
        return [i + 1 for i in range(3) if self.mask & (1 << i)]

    @property
    def config(self):
        return self.mask, self.n, self.rate, self.period

@dataclass
class Event:
    time: str
    packets: list
    trigger_channels: list
    trigger_std_mv: np.ndarray

class Decoder:
    def __init__(self):
        self.buf = bytearray()

    def feed(self, chunk):
        self.buf.extend(chunk)
        while True:
            pos = self.buf.find(MAGIC)
            if pos < 0:
                del self.buf[:max(0, len(self.buf) - 3)]
                return
            del self.buf[:pos]
            if len(self.buf) < HEADER.size:
                return
            _, version, mask, n, rate, seq, period = HEADER.unpack_from(self.buf)
            if (version != VERSION or not 1 <= mask <= 7 or not n or
                    not 1 <= rate <= 10000000 or not period or
                    n * 1000 > rate * period):
                del self.buf[0]
                continue
            channels = mask.bit_count()
            size = HEADER.size + 2 * n * channels
            if len(self.buf) < size:
                return
            raw = bytes(self.buf[HEADER.size:size])
            del self.buf[:size]
            volts = np.frombuffer(raw, dtype='<u2').reshape(n, channels).astype(float)
            volts *= VREF / 65535.0
            yield Packet(mask, n, rate, seq, period, volts)

class Detector:
    def __init__(self, threshold):
        self.threshold = threshold
        self.pending = None

    def feed(self, p):
        if self.pending is not None:
            last = self.pending.packets[-1]
            if p.config != last.config or p.seq != (last.seq + 1) & 0xffffffff:
                self.pending = None
                return None, 'Incomplete event discarded (packet gap or configuration change)'
            self.pending.packets.append(p)
            if len(self.pending.packets) == EVENT_BUFFERS:
                event = self.pending
                self.pending = None
                return event, 'Event recorded; armed'
            return None, f'Capturing {len(self.pending.packets)}/{EVENT_BUFFERS}'
        std = np.std(p.volts, axis=0) * 1000
        triggers = [ch for ch, s in zip(p.channels, std) if s > self.threshold]
        if triggers:
            self.pending = Event(datetime.now().strftime('%H:%M:%S.%f')[:-3], [p], triggers, std)
            return None, 'Triggered: ADC ' + ', '.join(map(str, triggers))
        return None, 'Armed | ' + '  '.join(f'ADC{ch}: {s:.1f} mV SD' for ch, s in zip(p.channels, std))

def reader(args, messages, stop):
    decoder = Decoder()
    detector = Detector(args.threshold)
    try:
        with serial.Serial(args.port, args.baud, timeout=0.1) as ser:
            ser.reset_input_buffer()
            messages.put(('status', 'Connected; waiting for packets'))
            while not stop.is_set():
                chunk = ser.read(min(65536, max(1, ser.in_waiting)))
                for packet in decoder.feed(chunk):
                    event, status = detector.feed(packet)
                    if event is not None:
                        messages.put(('event', event))
                    messages.put(('status', status))
    except (serial.SerialException, OSError) as exc:
        messages.put(('status', f'Serial error: {exc}'))

class App:
    def __init__(self, root, args):
        self.root = root
        self.events = []
        self.messages = queue.Queue()
        self.stop = threading.Event()
        root.title('Drum strike recorder')
        root.geometry('1200x750')
        panel = ttk.Frame(root, padding=8)
        panel.pack(side=tk.LEFT, fill=tk.Y)
        ttk.Label(panel, text='Recorded events').pack(anchor='w')
        history_frame = ttk.Frame(panel)
        history_frame.pack(fill=tk.BOTH, expand=True)
        self.history = tk.Listbox(history_frame, width=32, exportselection=False)
        scroll = ttk.Scrollbar(history_frame, command=self.history.yview)
        self.history.configure(yscrollcommand=scroll.set)
        scroll.pack(side=tk.RIGHT, fill=tk.Y)
        self.history.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.history.bind('<<ListboxSelect>>', self.select)
        self.follow = tk.BooleanVar(value=True)
        ttk.Checkbutton(panel, text='Follow newest event', variable=self.follow, command=self.follow_latest).pack(anchor='w')
        self.status = tk.StringVar(value='Connecting...')
        ttk.Label(root, textvariable=self.status, padding=8).pack(side=tk.BOTTOM, fill=tk.X)
        plot = ttk.Frame(root)
        plot.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)
        self.fig = Figure(figsize=(9, 6), layout='constrained')
        self.canvas = FigureCanvasTkAgg(self.fig, master=plot)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        NavigationToolbar2Tk(self.canvas, plot).update()
        ax = self.fig.add_subplot(111)
        ax.set_title('Waiting for a drum strike')
        ax.set_axis_off()
        self.canvas.draw()
        self.worker = threading.Thread(target=reader, args=(args, self.messages, self.stop), daemon=True)
        self.worker.start()
        root.protocol('WM_DELETE_WINDOW', self.close)
        root.after(50, self.poll)

    def poll(self):
        newest = False
        for _ in range(2000):
            try:
                kind, data = self.messages.get_nowait()
            except queue.Empty:
                break
            if kind == 'status':
                self.status.set(data)
            else:
                self.events.append(data)
                channels = ','.join(str(c) for c in data.trigger_channels)
                self.history.insert(tk.END, f'{len(self.events):04d}  {data.time}  ADC {channels}')
                newest = True
        if newest and (self.follow.get() or len(self.events) == 1):
            self.show_index(len(self.events) - 1)
        self.root.after(50, self.poll)

    def show_index(self, index):
        self.history.selection_clear(0, tk.END)
        self.history.selection_set(index)
        self.history.see(index)
        self.draw_event(index)

    def follow_latest(self):
        if self.follow.get() and self.events:
            self.show_index(len(self.events) - 1)

    def select(self, _):
        selected = self.history.curselection()
        if selected:
            self.follow.set(False)
            self.draw_event(selected[0])

    def draw_event(self, index):
        event = self.events[index]
        first = event.packets[0]
        self.fig.clear()
        axes = self.fig.subplots(len(first.channels), 1, sharex=True, squeeze=False)[:, 0]
        for col, (ch, ax) in enumerate(zip(first.channels, axes)):
            for k, packet in enumerate(event.packets):
                t = k * first.period + np.arange(packet.n) * 1000.0 / packet.rate
                # Plot separately: no fabricated line across unsampled gaps.
                ax.plot(t, packet.volts[:, col], color='C0', linewidth=0.9)
            ax.set_ylabel(f'ADC{ch} ({PINS[ch]})\nVoltage (V)')
            ax.grid(True, alpha=0.25)
            ax.set_title(f'Trigger-buffer SD: {event.trigger_std_mv[col]:.1f} mV', loc='left', fontsize=9)
        axes[-1].set_xlabel('Nominal time since triggering buffer start (ms)')
        self.fig.suptitle(f'Event {index + 1} | {event.time} | Trigger: ' + ', '.join(f'ADC{c}' for c in event.trigger_channels) + f' | {first.rate:,} Hz')
        self.canvas.draw_idle()

    def close(self):
        self.stop.set()
        self.root.destroy()

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/ttyACM0')
    parser.add_argument('--baud', type=int, default=115200)
    parser.add_argument('--threshold', type=float, default=TRIGGER_MV, help='Trigger standard deviation in mV')
    args = parser.parse_args()
    if not np.isfinite(args.threshold) or args.threshold <= 0:
        parser.error('threshold must be positive and finite')
    root = tk.Tk()
    App(root, args)
    root.mainloop()

if __name__ == '__main__':
    main()
