#!/usr/bin/env python3
"""
H3-DAQ host logger.

Reads binary frames from the board (USB serial or RS-485 adapter), prints
board log messages and status, writes every sample to CSV, and can show a
live plot.

Usage:
    python h3daq_logger.py --port COM5                  # log to h3daq_<date>.csv
    python h3daq_logger.py --port COM5 --plot           # plus live plot
    python h3daq_logger.py --replay capture.bin         # decode a saved byte stream
    python h3daq_logger.py --port COM5 --raw-out cap.bin  # also save raw bytes
    python h3daq_logger.py --port COM5 --cmd "rate I 2" --cmd "limit I 0 5u"
    python h3daq_logger.py --port COM5 -i              # type commands while logging

Commands: see h3daq_cmds.py or type 'help' in interactive mode.

Frame format: see firmware/Core/Inc/app/proto.h and the Firmware Interface Spec.
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import struct
import sys
from dataclasses import dataclass
from typing import Iterator, Optional

# ---------------------------------------------------------------- protocol
SYNC = b"\xAA\x55"
VERSION = 0x02  # v2: sample payload carries a gain-switch byte
HEADER_LEN = 7
CRC_LEN = 2
MAX_PAYLOAD = 240

T_SAMPLE, T_STATUS, T_RESPONSE, T_LOG = 0x01, 0x02, 0x03, 0x04

CHANNELS = {
    0x01: ("V_DUT", "V"),
    0x02: ("I_DUT", "A"),
    0x05: ("BOARD_TEMP", "degC"),
    0x10: ("SHT85", ""),
    0x11: ("SHT41", ""),
    0x12: ("HDC3022", ""),
}

SF_OVERRANGE, SF_ADC_CRC, SF_LIMIT, SF_CAL_INVALID, SF_SENSOR_CRC, SF_RH, SF_INTERNAL_ADC = (
    0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40)

# Gain switches: bit n-1 of a mask = SWn. Must match frontend.h.
CHANNEL_SWITCHES = {0x01: (1, 2, 3), 0x02: (4, 5, 6, 7)}


def sw_name(mask: int) -> str:
    """0x60 -> 'SW6+7', 0 -> 'none'."""
    nums = [str(n) for n in range(1, 8) if mask & (1 << (n - 1))]
    return "SW" + "+".join(nums) if nums else "none"

FAULT_NAMES = [
    "ADC_TIMEOUT", "ADC_CRC", "ADC_OVERRANGE", "ADC_CONFIG_LOST", "I2C_NAK",
    "SENSOR_CRC", "LIMIT", "CAL_INVALID", "WATCHDOG_RESET", "TX_OVERFLOW",
]


def crc16_ccitt_false(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final XOR."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


@dataclass
class Frame:
    type: int
    seq: int
    payload: bytes


class FrameParser:
    """Feed bytes in any chunk size; yields CRC-valid frames, resyncs on errors."""

    def __init__(self) -> None:
        self.buf = bytearray()
        self.crc_errors = 0

    def feed(self, data: bytes) -> Iterator[Frame]:
        self.buf.extend(data)
        while True:
            start = self.buf.find(SYNC)
            if start < 0:
                # keep a trailing 0xAA in case its 0x55 arrives next
                del self.buf[: max(0, len(self.buf) - 1)]
                return
            if start > 0:
                del self.buf[:start]
            if len(self.buf) < HEADER_LEN:
                return
            version, ftype, seq, length = struct.unpack_from("<BBHB", self.buf, 2)
            if version != VERSION or length > MAX_PAYLOAD:
                del self.buf[:1]
                continue
            total = HEADER_LEN + length + CRC_LEN
            if len(self.buf) < total:
                return
            (want,) = struct.unpack_from("<H", self.buf, HEADER_LEN + length)
            if crc16_ccitt_false(bytes(self.buf[2:HEADER_LEN + length])) != want:
                self.crc_errors += 1
                del self.buf[:1]
                continue
            payload = bytes(self.buf[HEADER_LEN:HEADER_LEN + length])
            del self.buf[:total]
            yield Frame(ftype, seq, payload)


@dataclass
class Sample:
    timestamp_us: int
    channel: int
    flags: int
    sw: int
    raw: int
    value: float

    @property
    def sw_name(self) -> str:
        return sw_name(self.sw) if self.channel in CHANNEL_SWITCHES else ""


SAMPLE_LEN = 15  # ts u32, channel u8, flags u8, sw u8, raw i32, value f32


def decode_sample(p: bytes) -> Sample:
    ts, ch, flags, sw, raw, value = struct.unpack("<IBBBif", p[:SAMPLE_LEN])
    return Sample(ts, ch, flags, sw, raw, value)


def decode_status(p: bytes) -> dict:
    uptime, faults, dropped, fw = struct.unpack("<IIHH", p[:12])
    return {
        "uptime_s": uptime,
        "faults": faults,
        "fault_names": [n for i, n in enumerate(FAULT_NAMES) if faults & (1 << i)],
        "dropped": dropped,
        "fw_version": f"{fw >> 8}.{fw & 0xFF}",
    }


class Unwrapper:
    """Turns the board's 32-bit microsecond counter into a continuous time."""

    def __init__(self) -> None:
        self.last: Optional[int] = None
        self.offset = 0

    def __call__(self, ts: int) -> int:
        if self.last is not None and ts < self.last and (self.last - ts) > 0x80000000:
            self.offset += 1 << 32
        self.last = ts
        return ts + self.offset


class SeqTracker:
    def __init__(self) -> None:
        self.last: Optional[int] = None
        self.lost = 0
        self.restarts = 0

    def __call__(self, seq: int) -> int:
        """Returns frames lost before seq, or -1 if the board restarted."""
        gap = 0
        if self.last is not None:
            gap = (seq - self.last - 1) & 0xFFFF
            if gap >= 0x8000:          # seq went backwards: board restarted
                self.restarts += 1
                gap = -1
            else:
                self.lost += gap
        self.last = seq
        return gap


# ---------------------------------------------------------------- logging
CSV_FIELDS = ["host_time", "board_time_s", "seq", "channel", "value", "unit",
              "switches", "raw", "flags", "overrange", "limit", "cal_invalid", "internal_adc"]


class Logger:
    def __init__(self, csv_path: Optional[str], plot: bool, quiet: bool,
                 show_adc: bool = False) -> None:
        self.show_adc = show_adc
        self.unwrap = Unwrapper()
        self.seq = SeqTracker()
        self.quiet = quiet
        self.samples = 0
        self.csv_file = open(csv_path, "w", newline="") if csv_path else None
        self.csv = csv.DictWriter(self.csv_file, CSV_FIELDS) if self.csv_file else None
        if self.csv:
            self.csv.writeheader()
        self.plot = LivePlot() if plot else None

    def handle(self, fr: Frame) -> None:
        gap = self.seq(fr.seq)
        if gap < 0:
            print("-- board restarted --")
            self.unwrap = Unwrapper()
            if self.plot:
                self.plot.clear()
        elif gap:
            print(f"!! {gap} frame(s) lost before seq {fr.seq}", file=sys.stderr)
        if fr.type == T_LOG:
            print(f"[board] {fr.payload.decode('utf-8', 'replace')}")
        elif fr.type == T_STATUS:
            st = decode_status(fr.payload)
            faults = ",".join(st["fault_names"]) or "none"
            print(f"[status] up {st['uptime_s']} s  faults: {faults}  "
                  f"dropped: {st['dropped']}  fw {st['fw_version']}")
        elif fr.type == T_SAMPLE:
            self._sample(fr)
        elif fr.type == T_RESPONSE:
            from h3daq_cmds import describe_response
            req_seq, text = describe_response(fr.payload)
            print(f"[reply #{req_seq}] {text}")

    def _sample(self, fr: Frame) -> None:
        s = decode_sample(fr.payload)
        t = self.unwrap(s.timestamp_us) / 1e6
        name, unit = CHANNELS.get(s.channel, (f"CH{s.channel:#04x}", ""))
        if s.channel in (0x10, 0x11, 0x12):
            unit = "%RH" if s.flags & SF_RH else "degC"
        row = {
            "host_time": dt.datetime.now().isoformat(timespec="milliseconds"),
            "board_time_s": f"{t:.6f}",
            "seq": fr.seq,
            "channel": name,
            "value": f"{s.value:.9g}",
            "unit": unit,
            "switches": s.sw_name,
            "raw": s.raw,
            "flags": f"{s.flags:#04x}",
            "overrange": int(bool(s.flags & SF_OVERRANGE)),
            "limit": int(bool(s.flags & SF_LIMIT)),
            "cal_invalid": int(bool(s.flags & SF_CAL_INVALID)),
            "internal_adc": int(bool(s.flags & SF_INTERNAL_ADC)),
        }
        self.samples += 1
        if self.csv:
            self.csv.writerow(row)
        if not self.quiet:
            over = " OVER" if s.flags & SF_OVERRANGE else ""
            nocal = " NOCAL" if s.flags & SF_CAL_INVALID else ""
            nocal += " INT" if s.flags & SF_INTERNAL_ADC else ""
            shown = pretty(s.value, unit)
            if self.show_adc and s.channel in CHANNEL_SWITCHES:
                shown = f"adc {s.raw / 1e6:.6f} V"   # voltage at the ADC pin, no front-end math
            print(f"{t:12.3f} s  {name:<10} {shown:>14}  [{s.sw_name}]{over}{nocal}")
        if self.plot:
            self.plot.add(name, t, s.value)

    def close(self) -> None:
        if self.csv_file:
            self.csv_file.close()


def pretty(value: float, unit: str) -> str:
    """Engineering-style formatting: 1.234 kV, 10.00 uA."""
    if unit not in ("V", "A"):
        return f"{value:.3f} {unit}"
    if value == 0:
        return f"0.000 {unit}"
    for scale, prefix in ((1e3, "k"), (1, ""), (1e-3, "m"), (1e-6, "u"), (1e-9, "n")):
        if abs(value) >= scale:
            return f"{value / scale:.3f} {prefix}{unit}"
    return f"{value / 1e-12:.3f} p{unit}"


class LivePlot:
    """Two stacked plots (voltage, current). Needs matplotlib."""

    def __init__(self, window_s: float = 300.0) -> None:
        import matplotlib.pyplot as plt  # imported here so logging works without it
        self.plt = plt
        self.window_s = window_s
        self.data = {"V_DUT": ([], []), "I_DUT": ([], [])}
        plt.ion()
        self.fig, (self.ax_v, self.ax_i) = plt.subplots(2, 1, sharex=True, figsize=(9, 6))
        (self.line_v,) = self.ax_v.plot([], [])
        (self.line_i,) = self.ax_i.plot([], [])
        self.ax_v.set_ylabel("DUT voltage (V)")
        self.ax_i.set_ylabel("Leakage current (A)")
        self.ax_i.set_xlabel("Board time (s)")
        self.fig.tight_layout()
        self.n = 0

    def clear(self) -> None:
        """Board restarted: its clock starts again from 0, so start a fresh plot."""
        for ts, vs in self.data.values():
            ts.clear()
            vs.clear()
        self.n = 0

    def add(self, name: str, t: float, v: float) -> None:
        if name not in self.data:
            return
        ts, vs = self.data[name]
        ts.append(t)
        vs.append(v)
        while ts and ts[0] < t - self.window_s:
            ts.pop(0)
            vs.pop(0)
        self.n += 1
        if self.n % 2 == 0:  # redraw after each V/I pair
            for line, key, ax in ((self.line_v, "V_DUT", self.ax_v), (self.line_i, "I_DUT", self.ax_i)):
                line.set_data(*self.data[key])
                ax.relim()
                ax.autoscale_view()
            self.plt.pause(0.001)


# ---------------------------------------------------------------- commands
class CommandSender:
    """Sends text commands as frames; optional console thread for typing them."""

    def __init__(self, port, build_frame, parse_command, error_type) -> None:
        self.port = port
        self.build_frame = build_frame
        self.parse_command = parse_command
        self.error_type = error_type
        self.seq = 0

    def send(self, text: str) -> None:
        if text.strip().lower() in ("help", "?"):
            import h3daq_cmds
            print(h3daq_cmds.__doc__)
            return
        try:
            ftype, payload = self.parse_command(text)
        except (self.error_type, ValueError) as e:
            print(f"!! {e}")
            return
        self.port.write(self.build_frame(ftype, self.seq, payload))
        print(f"[sent #{self.seq}] {text}")
        self.seq = (self.seq + 1) & 0xFFFF

    def start_console(self) -> None:
        import threading

        def run() -> None:
            print("Type a command ('help' for the list).")
            while True:
                try:
                    line = input()
                except EOFError:
                    return
                if line.strip():
                    self.send(line)

        threading.Thread(target=run, daemon=True).start()


# ---------------------------------------------------------------- main
def main(argv: Optional[list] = None) -> int:
    ap = argparse.ArgumentParser(description="H3-DAQ host logger")
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--port", help="serial port, e.g. COM5 or /dev/ttyACM0")
    src.add_argument("--replay", help="decode a saved raw byte file instead of a port")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--csv", help="CSV output path (default h3daq_<timestamp>.csv, '-' for none)")
    ap.add_argument("--raw-out", help="also save every received byte to this file")
    ap.add_argument("--plot", action="store_true", help="live plot (needs matplotlib)")
    ap.add_argument("--quiet", action="store_true", help="don't print each sample")
    ap.add_argument("--adc", action="store_true",
                    help="print V/I as the raw voltage at the ADC pin (bench tests without the front end)")
    ap.add_argument("--cmd", action="append", default=[], metavar="TEXT",
                    help='command to send at start, e.g. "rate I 2" (repeatable)')
    ap.add_argument("-i", "--interactive", action="store_true",
                    help="type commands while logging ('help' lists them)")
    args = ap.parse_args(argv)

    csv_path = args.csv
    if csv_path is None:
        csv_path = f"h3daq_{dt.datetime.now():%Y%m%d_%H%M%S}.csv"
    elif csv_path == "-":
        csv_path = None

    parser = FrameParser()
    log = Logger(csv_path, args.plot, args.quiet, args.adc)
    raw_out = open(args.raw_out, "wb") if args.raw_out else None
    try:
        if args.replay:
            with open(args.replay, "rb") as f:
                data = f.read()
            for fr in parser.feed(data):
                log.handle(fr)
        else:
            import serial  # pyserial
            from h3daq_cmds import CommandError, build_frame, parse_command
            with serial.Serial(args.port, args.baud, timeout=0.1) as port:
                print(f"Listening on {args.port} @ {args.baud}. Ctrl+C to stop.")
                sender = CommandSender(port, build_frame, parse_command, CommandError)
                for text in args.cmd:
                    sender.send(text)
                if args.interactive:
                    sender.start_console()
                while True:
                    data = port.read(port.in_waiting or 1)
                    if not data:
                        continue
                    if raw_out:
                        raw_out.write(data)
                    for fr in parser.feed(data):
                        log.handle(fr)
    except KeyboardInterrupt:
        pass
    finally:
        log.close()
        if raw_out:
            raw_out.close()
    print(f"\n{log.samples} samples, {log.seq.lost} frames lost, "
          f"{parser.crc_errors} CRC errors" + (f", CSV: {csv_path}" if csv_path else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
