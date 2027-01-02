#!/usr/bin/env python3
"""Upload PSG register writes to MSXpi over USB CDC."""
import argparse
import binascii
import math
from pathlib import Path
import re
import sys
import time
import zlib

import psg_vgm
import test_tones


def demo():
    writes = [(7, 0x3E), (0, 0x70), (1, 0), (8, 6), (9, 0), (10, 0)]
    writes.extend((0, 0x60 + i % 17) for i in range(256 - len(writes)))
    return writes


def read_writes(path):
    writes = []
    for number, text in enumerate(path.read_text(encoding="utf-8-sig").splitlines(), 1):
        fields = text.partition("#")[0].split()
        if not fields:
            continue
        try:
            register, value = (int(field, 0) for field in fields)
        except ValueError as exc:
            raise ValueError(f"{path}:{number}: expected a register and a value") from exc
        if not 0 <= register <= 13 or not 0 <= value <= 255:
            raise ValueError(f"{path}:{number}: register range is 0–13 and value range is 0–255")
        writes.append((register, value))
    return writes


def load_command(writes):
    if not 1 <= len(writes) <= 256:
        raise ValueError("Send between 1 and 256 register writes per upload.")
    data = bytes(byte for pair in writes for byte in pair)
    crc = binascii.crc_hqx(data, 0xFFFF)
    return f"LOAD {data.hex()} {crc:04x}\n".encode("ascii")


def response(port, deadline):
    while time.monotonic() < deadline:
        line = port.readline().decode("ascii", errors="replace").strip()
        if line:
            return line
    return ""


def wait_for_msxpi(port):
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        # Opening the port raises DTR. Wait for the Pico's CDC session before
        # sending the payload, and terminate any partial command left behind.
        port.write(b"\n?")
        poll_end = min(deadline, time.monotonic() + 0.4)
        while line := response(port, poll_end):
            if line.startswith("mode="):
                return
    raise TimeoutError("MSXpi did not return its status. Check the COM port and UF2.")


def command_reply(port, command, prefix):
    port.write(command)
    deadline = time.monotonic() + 5
    while line := response(port, deadline):
        if line.startswith("ERR "):
            raise ValueError(line)
        if line.startswith(prefix):
            return line
    raise TimeoutError(f"MSXpi did not return {prefix!r}. Check that the timed-playback UF2 is installed.")


def print_status(port, line):
    print(line)
    if line.startswith("mode=vgm "):
        deadline = time.monotonic() + 0.5
        for _ in range(8):
            detail = response(port, deadline)
            if not detail.startswith("chip="):
                break
            print(detail)


def print_trace(port, ticket):
    cursor = 0
    while True:
        line = command_reply(port, f"LTRACE {ticket} {cursor}\n".encode("ascii"), "OK LTRACE ")
        entry = line.removeprefix("OK LTRACE ")
        if entry == "WAIT":
            return
        next_cursor = int(entry.split()[0])
        if next_cursor <= cursor:
            raise ValueError("Unexpected playback trace cursor.")
        print(f"trace {entry}")
        cursor = next_cursor


def play_track(port, track, wait, *, trace=False):
    begin = command_reply(port, f"LBEGIN {len(track.writes)} {track.duration_us}\n".encode("ascii"), "OK LBEGIN ")
    ticket = begin.split()[-1]
    try:
        for chunk, total in psg_vgm.chunks(track.writes):
            if command_reply(port, chunk, "OK LDATA ") != f"OK LDATA {total}":
                raise ValueError("Unexpected VGM upload position.")
        if command_reply(port, b"LEND\n", "OK VREADY ") != f"OK VREADY {ticket}":
            raise ValueError("Unexpected VGM upload ticket.")
        print(f"OK VREADY {ticket}: {len(track.writes)} writes, {track.duration_us / 1e6:.3f} s.", flush=True)
        print("Waiting for MSX playback. In manual mode, press P.", flush=True)
        if track.ignored:
            print(f"Skipped {track.ignored} unsupported chip, non-FM OPNA, I/O or PCM commands.")
        if track.clock_hz and abs(track.clock_hz - 1789773) > 2:
            print(f"VGM AY clock is {track.clock_hz} Hz. The internal PSG uses the MSX clock.")
        if not wait:
            return 0
        playing = False
        deadline = time.monotonic() + wait
        while time.monotonic() < deadline:
            port.write(b"?")
            while line := response(port, min(deadline, time.monotonic() + 0.4)):
                if not line.startswith(f"mode=vgm upload={ticket} "):
                    continue
                fields = dict(item.split("=", 1) for item in line.split())
                if fields["finish"] == "1" or fields["abort"] == "1":
                    print_status(port, line)
                    if trace:
                        print_trace(port, ticket)
                    return 0 if fields["finish"] == "1" else 1
                if any(fields[key] != "0" for key in ("fifo_pending", "frame_errors", "protocol_errors", "busy_timeouts")):
                    print_status(port, line)
                    raise ValueError("The MSX-side transfer reported an error.")
                if not playing:
                    playing = True
                    deadline = max(deadline, time.monotonic() + track.duration_us / 1e6 + 10)
                break
            time.sleep(0.2)
        raise TimeoutError("No VGM completion report. Check the MX-10 screen.")
    except (KeyboardInterrupt, OSError, ValueError):
        try:
            command_reply(port, b"LSTOP\n", "OK LSTOP")
        except (OSError, ValueError):
            pass
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", nargs="?", help="USB Serial port, e.g. COM5 or /dev/ttyACM0")
    parser.add_argument("--list", action="store_true", help="list the serial ports")
    actions = parser.add_mutually_exclusive_group()
    actions.add_argument("--input", type=Path, help="text file with one register/value pair per line")
    actions.add_argument("--vgm", type=Path, help="play AY, OPL3 and OPNA FM layers with original waits")
    actions.add_argument("--tone", metavar="OUTPUT[,OUTPUT...]", help="upload diagnostic tones")
    actions.add_argument("--opl3-stress", action="store_true",
                         help="test two OPL3s at MOON C4h-C7h and AUDIO C0h-C3h")
    actions.add_argument("--list-tones", action="store_true", help="list diagnostic tone output names")
    parser.add_argument("--wait", type=float, default=60, metavar="SECONDS",
                        help="seconds to wait for the MX-10 result, or 0 to only upload")
    actions.add_argument("--clear", action="store_true", help="discard a queued USB test upload and exit")
    actions.add_argument("--stop", action="store_true", help="stop or discard timed VGM playback")
    actions.add_argument("--status", action="store_true", help="read the current MX-10 test or playback report")
    args = parser.parse_args()
    if args.list_tones:
        print(", ".join(test_tones.TARGETS))
        print("FM-PAC slots: opll-1, opll-2, opll-1-0, opll-2-3, etc.")
        return 0
    if not args.port and not args.list:
        parser.error("specify a serial port or use --list")
    if not math.isfinite(args.wait) or args.wait < 0:
        parser.error("--wait must be a finite nonnegative duration")
    try:
        import serial
        from serial.tools import list_ports
    except ImportError:
        parser.exit(1, "Install pyserial with: python -m pip install pyserial\n")
    if args.list:
        for port in list_ports.comports():
            print(f"{port.device}\t{port.description}")
        return 0
    try:
        names = args.tone.lower().split(",") if args.tone else []
        track = test_tones.track_for(names) if names else psg_vgm.load(args.vgm) if args.vgm else None
        if args.opl3_stress:
            track = test_tones.opl3_stress_track()
        if track or args.stop or args.status:
            with serial.Serial(args.port, 115200, timeout=0.20, write_timeout=5) as port:
                wait_for_msxpi(port)
                if track:
                    if names:
                        command_reply(port, b"LINFO\n", "OK LINFO SCAN7")
                        print("Test outputs: " + ", ".join(names), flush=True)
                    if args.opl3_stress:
                        info = command_reply(port, b"LINFO\n", "OK LINFO SCAN7")
                        if "TRACE1" not in info.split():
                            raise ValueError("This test requires the TRACE1 UF2 (VGMPROF1.UF2).")
                        print("Outputs: MOON C4h-C7h (low), AUDIO C0h-C3h (high).")
                        print("Solo then both. Two-second load stages start at 3, 6 and 9 s.")
                        print("Scheduled writes/s for both outputs: 1000, 3000, 6000.", flush=True)
                    return play_track(port, track, args.wait, trace=args.opl3_stress)
                if args.stop:
                    print(command_reply(port, b"LSTOP\n", "OK LSTOP"))
                else:
                    print_status(port, command_reply(port, b"?", "mode="))
                return 0
        writes = [] if args.clear else read_writes(args.input) if args.input else demo()
        command = b"CLEAR\n" if args.clear else load_command(writes)
        with serial.Serial(args.port, 115200, timeout=0.20, write_timeout=5) as port:
            wait_for_msxpi(port)
            port.write(command)
            deadline = time.monotonic() + 5
            while True:
                line = response(port, deadline)
                if line.startswith("ERR "):
                    raise ValueError(line)
                if not line:
                    raise TimeoutError("No reply from MSXpi. Check the COM port and UF2.")
                if args.clear and line == "OK CLEARED":
                    print(line)
                    return 0
                ack = re.fullmatch(r"OK LOADED (\d+) upload=(\d+)", line)
                if not args.clear and ack:
                    if int(ack[1]) != len(writes):
                        raise ValueError("MSXpi acknowledged an unexpected record count.")
                    ticket = ack[2]
                    print(line, flush=True)
                    break
            print("Press U at the MX-10 test menu.", flush=True)
            if args.wait == 0:
                return 0
            deadline = time.monotonic() + args.wait
            while time.monotonic() < deadline:
                port.write(b"?")
                poll_end = min(deadline, time.monotonic() + 0.4)
                while line := response(port, poll_end):
                    if not line.startswith(f"mode=usb upload={ticket} "):
                        continue
                    fields = dict(item.split("=", 1) for item in line.split() if "=" in item)
                    if fields.get("finish") == "1":
                        print(line)
                        while timing := response(port, min(deadline, time.monotonic() + 0.20)):
                            if not timing.startswith(("block ", "total ")):
                                break
                            print(timing)
                        return 0
                    if fields.get("abort") == "1" or fields.get("fifo_pending", "0") != "0" or (
                            fields.get("protocol_errors", "0") != "0"):
                        raise ValueError(line)
                time.sleep(0.3)
            raise TimeoutError("No completed transfer. Check the MX-10 screen. Use --clear to discard a queued upload.")
    except KeyboardInterrupt:
        return 130
    except (OSError, EOFError, ValueError, zlib.error, serial.SerialException) as exc:
        print(exc, file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
