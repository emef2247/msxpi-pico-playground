"""Read the AY, OPL3 and OPNA FM layers of a VGM/VGZ in source order."""
import binascii
from dataclasses import dataclass
import gzip
import struct

MAX_WRITES = 32768
MAX_DURATION_US = 1_800_000_000
MAX_FILE_BYTES = 64 * 1024 * 1024
SAMPLE_RATE = 44100
TARGETS = {0xa0: 0, 0x5e: 1, 0x5f: 2, 0x56: 3, 0x57: 4}
STREAM_LENGTHS = {0x90: 4, 0x91: 4, 0x92: 5, 0x93: 10, 0x94: 1, 0x95: 4}


@dataclass
class PsgTrack:
    writes: list
    duration_us: int
    clock_hz: int
    ignored: int


def sample_time_us(samples):
    return (samples * 1_000_000 + SAMPLE_RATE // 2) // SAMPLE_RATE


def parse(data):
    if len(data) < 0x40 or data[:4] != b"Vgm ":
        raise ValueError("Invalid VGM header.")
    u32 = lambda pos: struct.unpack_from("<I", data, pos)[0]
    relative_end = u32(4)
    end = relative_end + 4 if relative_end else len(data)
    version = u32(8)
    data_offset = u32(0x34) if version >= 0x150 else 0
    start = data_offset + 0x34 if data_offset else 0x40
    gd3 = u32(0x14)
    if end > len(data) or start < 0x40 or end <= start:
        raise ValueError("Invalid VGM data range.")
    if gd3:
        end = min(end, gd3 + 0x14)
    clock_hz = u32(0x74) & 0x3fffffff if start >= 0x78 else 0
    writes = []
    samples = ignored = 0
    pos = start
    while pos < end:
        opcode = data[pos]
        pos += 1
        if opcode == 0x66:
            if not writes:
                raise ValueError("No supported AY, OPL3 or OPNA FM writes found.")
            duration = sample_time_us(samples)
            if duration > MAX_DURATION_US:
                raise ValueError("VGM exceeds the 30-minute playback limit.")
            return PsgTrack(writes, duration, clock_hz, ignored)
        if opcode in TARGETS or opcode == 0x61:
            if pos + 2 > end:
                raise ValueError(f"Truncated VGM command at 0x{pos - 1:X}.")
            a, b = data[pos:pos + 2]
            pos += 2
            if opcode == 0x61:
                samples += a | b << 8
            elif ((opcode == 0xa0 and a > 13) or
                  (opcode == 0x56 and a < 0x20) or (opcode == 0x57 and a < 0x30)):
                ignored += 1  # AY I/O/second chip or OPNA SSG/rhythm/ADPCM
            else:
                if len(writes) >= MAX_WRITES:
                    raise ValueError(f"VGM exceeds the {MAX_WRITES:,}-write Pico buffer.")
                writes.append((sample_time_us(samples), TARGETS[opcode], a, b))
        elif opcode == 0x62:
            samples += 735
        elif opcode == 0x63:
            samples += 882
        elif 0x70 <= opcode <= 0x7f:
            samples += (opcode & 15) + 1
        else:
            origin = pos - 1
            if opcode == 0x67 and pos + 6 <= end and data[pos] == 0x66:
                size = 6 + (u32(pos + 2) & 0x7fffffff)
            elif opcode == 0x68 and pos < end and data[pos] == 0x66:
                size = 11
            elif opcode in (0x30, 0x31, 0x3f, 0x4f, 0x50):
                size = 1
            elif 0x51 <= opcode <= 0x5f or 0xa1 <= opcode <= 0xbf:
                size = 2
            elif 0xc0 <= opcode <= 0xdf:
                size = 3
            elif opcode in (0xe0, 0xe1):
                size = 4
            elif 0x80 <= opcode <= 0x8f:
                size = 0
                samples += opcode & 15  # preserve the wait embedded in YM2612 DAC writes
            elif opcode in STREAM_LENGTHS:
                size = STREAM_LENGTHS[opcode]
            else:
                raise ValueError(f"Unsupported VGM command 0x{opcode:02X} at 0x{origin:X}.")
            if pos + size > end:
                raise ValueError(f"Truncated VGM command at 0x{origin:X}.")
            pos += size
            ignored += 1
        if samples > MAX_DURATION_US * SAMPLE_RATE // 1_000_000:
            raise ValueError("VGM exceeds the 30-minute playback limit.")
    raise ValueError("Missing VGM end command.")


def load(path):
    with path.open("rb") as raw:
        magic = raw.read(2)
        raw.seek(0)
        if magic == b"\x1f\x8b":
            with gzip.GzipFile(fileobj=raw) as compressed:
                data = compressed.read(MAX_FILE_BYTES + 1)
        else:
            data = raw.read(MAX_FILE_BYTES + 1)
    if len(data) > MAX_FILE_BYTES:
        raise ValueError("VGM input exceeds 64 MiB.")
    return parse(data)


def chunks(writes):
    for offset in range(0, len(writes), 64):
        block = writes[offset:offset + 64]
        data = b"".join(struct.pack("<IBBB", *write) for write in block)
        crc = binascii.crc_hqx(data, 0xffff)
        yield f"LDATA {data.hex()} {crc:04x}\n".encode("ascii"), offset + len(block)
