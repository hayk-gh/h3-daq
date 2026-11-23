"""
H3-DAQ host -> board commands: text parsing, frame encoding, response decoding.

Text commands (case-insensitive; channel is V or I; numbers take SI suffixes
p n u m k, e.g. 5u = 5e-6):

    ping                     check the board answers
    info                     firmware version, board type, divider, shunt
    start | stop             start / stop sampling
    rate V|I <Hz>            sample rate per channel, 0 = off, max 10
    range V|I auto           auto-ranging (default)
    range V|I <name|index>   lock a range: V: 40kV 500V   I: 1.1mA 130uA 12uA
    zero V|I                 zero calibration on every range (HV OFF!)
    calgain V|I <value>      known value applied now -> gain correction
    limit V|I <low> <high>   flag samples outside [low, high]
    limit V|I off
    reg <addr>               read an ADS124S08 register (hex ok: 0x09)
    reg <addr> <value>       write an ADS124S08 register
    reboot
"""
from __future__ import annotations

import struct

from h3daq_logger import crc16_ccitt_false, HEADER_LEN, SYNC, VERSION, RANGE_NAMES

CMD = {
    "PING": 0x80, "GET_INFO": 0x81, "START_ACQ": 0x82, "STOP_ACQ": 0x83,
    "SET_RATE": 0x84, "SET_RANGE": 0x85, "SELF_TEST": 0x86, "CAL_OFFSET": 0x87,
    "CAL_GAIN": 0x88, "SAVE_CAL": 0x89, "SET_LIMIT": 0x8A,
    "ADC_READ_REG": 0x8E, "ADC_WRITE_REG": 0x8F, "REBOOT": 0x90,
}
CMD_NAME = {v: k for k, v in CMD.items()}
RESULT = {0: "OK", 1: "BAD_ARG", 2: "BUSY", 3: "HW_FAULT", 4: "NOT_SUPPORTED", 5: "UNKNOWN"}
CHANNEL = {"V": 0x01, "I": 0x02}
RANGE_AUTO = 0xFF

_SI = {"p": "e-12", "n": "e-9", "u": "e-6", "µ": "e-6", "m": "e-3", "k": "e3"}


class CommandError(ValueError):
    pass


def parse_number(text: str) -> float:
    t = text.strip()
    for unit in ("V", "A", "Hz"):
        if t.endswith(unit) and len(t) > len(unit):
            t = t[: -len(unit)]
    if t and t[-1] in _SI:
        return float(t[:-1] + _SI[t[-1]])  # "5u" -> float("5e-6"), exact
    return float(t)


def build_frame(ftype: int, seq: int, payload: bytes = b"") -> bytes:
    body = struct.pack("<BBHB", VERSION, ftype, seq & 0xFFFF, len(payload)) + payload
    return SYNC + body + struct.pack("<H", crc16_ccitt_false(body))


def _channel(tok: str) -> int:
    ch = CHANNEL.get(tok.upper())
    if ch is None:
        raise CommandError(f"channel must be V or I, not '{tok}'")
    return ch


def _range(ch: int, tok: str) -> int:
    if tok.lower() == "auto":
        return RANGE_AUTO
    names = [n.lower() for n in RANGE_NAMES[ch]]
    if tok.lower() in names:
        return names.index(tok.lower())
    if tok.isdigit() and int(tok) < len(names):
        return int(tok)
    raise CommandError(f"range must be auto or one of {RANGE_NAMES[ch]}")


def parse_command(line: str) -> tuple[int, bytes]:
    """Text command -> (frame type, payload). Raises CommandError."""
    tok = line.split()
    if not tok:
        raise CommandError("empty command")
    word, args = tok[0].lower(), tok[1:]

    def need(n: int) -> None:
        if len(args) < n:
            raise CommandError(f"'{word}' needs {n} argument(s); see 'help'")

    if word == "ping":
        return CMD["PING"], b""
    if word == "info":
        return CMD["GET_INFO"], b""
    if word == "start":
        return CMD["START_ACQ"], b""
    if word == "stop":
        return CMD["STOP_ACQ"], b""
    if word == "rate":
        need(2)
        hz = parse_number(args[1])
        if not 0 <= hz <= 10:
            raise CommandError("rate must be 0 to 10 Hz")
        return CMD["SET_RATE"], struct.pack("<BH", _channel(args[0]), round(hz * 1000))
    if word == "range":
        need(2)
        ch = _channel(args[0])
        return CMD["SET_RANGE"], struct.pack("<BB", ch, _range(ch, args[1]))
    if word == "zero":
        need(1)
        return CMD["CAL_OFFSET"], struct.pack("<B", _channel(args[0]))
    if word == "calgain":
        need(2)
        return CMD["CAL_GAIN"], struct.pack("<Bf", _channel(args[0]), parse_number(args[1]))
    if word == "limit":
        need(2)
        ch = _channel(args[0])
        if args[1].lower() == "off":
            return CMD["SET_LIMIT"], struct.pack("<Bff", ch, 0.0, 0.0)
        need(3)
        lo, hi = parse_number(args[1]), parse_number(args[2])
        if lo >= hi:
            raise CommandError("limit: low must be below high")
        return CMD["SET_LIMIT"], struct.pack("<Bff", ch, lo, hi)
    if word == "reg":
        need(1)
        addr = int(args[0], 0)
        if len(args) == 1:
            return CMD["ADC_READ_REG"], struct.pack("<B", addr)
        return CMD["ADC_WRITE_REG"], struct.pack("<BB", addr, int(args[1], 0))
    if word == "reboot":
        return CMD["REBOOT"], b""
    if word == "selftest":
        return CMD["SELF_TEST"], b""
    if word == "savecal":
        return CMD["SAVE_CAL"], b""
    raise CommandError(f"unknown command '{word}'; see 'help'")


def describe_response(payload: bytes) -> tuple[int, str]:
    """RESPONSE payload -> (request seq, human-readable line)."""
    cmd, result, seq = struct.unpack_from("<BBH", payload)
    data = payload[4:]
    name = CMD_NAME.get(cmd, f"{cmd:#04x}")
    text = f"{name} {RESULT.get(result, result)}"
    if result == 0 and data:
        if cmd == CMD["GET_INFO"]:
            fw, board, k, r = struct.unpack_from("<HBff", data)
            kind = "25 V prototype" if board == 0 else "HV board"
            text += f": fw {fw >> 8}.{fw & 0xFF}, {kind}, divider {k:.6g}, shunt {r:g} ohm"
        elif cmd == CMD["SET_RATE"]:
            (period,) = struct.unpack_from("<I", data)
            text += f": period {period} ms" if period else ": channel off"
        elif cmd == CMD["SET_RANGE"]:
            text += f": range {'auto' if data[0] == RANGE_AUTO else data[0]}"
        elif cmd == CMD["CAL_OFFSET"]:
            offs = struct.unpack(f"<{len(data) // 4}f", data)
            text += ": offsets " + ", ".join(f"{o * 1e6:.1f} uV" for o in offs)
        elif cmd == CMD["CAL_GAIN"]:
            rng, factor = struct.unpack_from("<Bf", data)
            text += f": range {rng}, factor {factor:.5f}"
        elif cmd == CMD["ADC_READ_REG"]:
            text += f": {data[0]:#04x}"
    return seq, text
