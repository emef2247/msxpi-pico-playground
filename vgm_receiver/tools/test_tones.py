"""Original single-tone probes for the SCAN7 MSXpi receiver."""
import math

from psg_vgm import PsgTrack

TARGETS = {
    "psg": 0, "opl3-moon": 1, "opna": 3, "opn3l": 3, "audio-c0": 5, "audio-c2": 6,
    "opl2-c0": 5, "opl2-c2": 6, "opll-internal": 7, "opl3-audio": 28, "opn-12": 30, "opn-14": 31,
    "opm": 32, "scc": 33, "scci": 34, "opnb": 35,
}


def target_for(name):
    if name in TARGETS:
        return TARGETS[name]
    fields = name.removeprefix("opll-").split("-")
    if name.startswith("opll-") and len(fields) in (1, 2) and all(f in "0123" and len(f) == 1 for f in fields):
        primary = int(fields[0])
        subdivision = int(fields[1]) + 1 if len(fields) == 2 else 0
        return 8 + 5 * primary + subdivision
    raise ValueError(f"Unknown test output {name!r}. Use --list-tones for the accepted names.")


def opl_setup(fnum, stereo):
    return [
        (0xb0, 0x12), (0xbd, 0), (0x20, 0x21), (0x23, 0x21), (0x40, 0x3f),
        (0x43, 0x10), (0x60, 0xf4), (0x63, 0xf4), (0x80, 0x15), (0x83, 0x15),
        (0xc0, 0x31 if stereo else 1), (0xa0, fnum),
    ]


def tone_registers(name, target, index):
    if name in ("psg", "opnb"):
        period = 254 if name == "psg" else 380
        return [(8, 0), (7, 0x3e), (0, period & 255), (1, period >> 8)], (8, 10), (8, 0)
    if name.startswith(("opl3-", "opl2-", "audio-")):
        stereo = name.startswith("opl3")
        setup = opl_setup(0x44 if name.startswith("opl2-") else (0x44 + 35 * index) % 256, stereo)
        if name.startswith("opl2-"):
            setup.extend(((1, 0x20), (0xe3, 0)))
        return setup, (0xb0, 0x32), (0xb0, 0x12)
    if 7 <= target < 28:
        fnum = (0x122, 0x159, 0x19a, 0x1bb, 0x1ed)[index % 5]
        return [(0x20, 0), (0x0e, 0), (0x10, fnum & 255), (0x30, 0x34)], (0x20, 0x18 | (fnum >> 8)), (0x20, 0)
    if name in ("opna", "opn3l", "opn-12", "opn-14"):
        fnum = 0x269 if name == "opn-12" else 0x266
        setup = [(0x28, 0), (0xb0, 7), (0xa4, 0x22), (0xa0, fnum & 255)]
        if name in ("opna", "opn3l"):
            setup.append((0xb4, 0xc0))
        for offset in (0, 4, 8, 12):
            setup.extend((reg + offset, value) for reg, value in (
                (0x30, 1), (0x40, 0x18 if offset == 12 else 0x7f), (0x50, 0x1f),
                (0x60, 0), (0x70, 0), (0x80, 0x08),
            ))
        return setup, (0x28, 0xf0), (0x28, 0)
    if name == "opm":
        setup = [(8, 0), (0x20, 0xc7), (0x28, 0x49), (0x30, 0)]
        for offset in (0, 8, 16, 24):
            setup.extend((reg + offset, value) for reg, value in (
                (0x40, 1), (0x60, 0x18 if offset == 24 else 0x7f), (0x80, 0x1f),
                (0xa0, 0), (0xc0, 0), (0xe0, 0x08),
            ))
        return setup, (8, 0x78), (8, 0)
    base = 0x80 if name == "scc" else 0xa0
    setup = [(base + 15, 0), (base, 254), (base + 1, 0), (base + 10, 8)]
    setup.extend((i, round(80 * math.sin(i * math.tau / 32)) & 255) for i in range(32))
    return setup, (base + 15, 1), (base + 15, 0)


# Each stage runs for two seconds. The one-second gaps expose any overrun.
OPL3_STRESS_STAGES = ((3, 4), (6, 12), (9, 24))
OPL3_STRESS_PERIOD_US = 8_000


def opl3_stress_track():
    writes = [(0, 2, 5, 1), (0, 29, 5, 1)]
    outputs = ((1, 0x44, 0x12, 250_000), (28, 0x88, 0x16, 1_250_000))
    for target, fnum, block, solo_at in outputs:
        writes.extend((0, target, reg, 0) for reg in range(0xb0, 0xb9))
        writes.extend((0, target, reg, value) for reg, value in opl_setup(fnum, True))
        writes.extend((time, target, 0xb0, value) for time, value in (
            (solo_at, block | 0x20), (solo_at + 650_000, block),
            (2_250_000, block | 0x20), (2_750_000, block),
        ))
    carrier_levels = (0x43, 0x44, 0x45, 0x4b, 0x4c, 0x4d, 0x53, 0x54)
    for start, count in OPL3_STRESS_STAGES:
        for tick, offset in enumerate(range(0, 2_000_000, OPL3_STRESS_PERIOD_US)):
            time = start * 1_000_000 + offset
            ordered_outputs = outputs if tick % 2 == 0 else reversed(outputs)
            for target, fnum, block, _ in ordered_outputs:
                # Leave a brief audible gap every 256 ms. The other seven
                # channels stay keyed off while their FM registers carry load.
                gate = 0x20 if tick % 32 < 28 else 0
                registers = [(0xb0, block | gate), (0xa0, fnum), (0x43, 0x10), (0xa1, tick & 0xff)]
                registers.extend((0xa0 + channel, (tick + channel) & 0xff) for channel in range(2, 8))
                registers.extend((reg, (tick + reg) & 0x3f) for reg in carrier_levels[1:])
                registers.extend((0xb0 + channel, block) for channel in range(1, 8))
                writes.extend((time, target, reg, value) for reg, value in registers[:count])
        for target, _, block, _ in outputs:
            writes.append(((start + 2) * 1_000_000, target, 0xb0, block))
    writes.sort(key=lambda row: row[0])
    return PsgTrack(writes, 12_000_000, 0, 0)


def track_for(names):
    channels = [(name, target_for(name)) for name in names]
    targets = {target for _, target in channels}
    if len(targets) != len(channels):
        raise ValueError("Specify each test output once.")
    if (28 in targets and targets & {5, 6}) or (3 in targets and 31 in targets):
        raise ValueError("These test outputs share the same I/O ports.")
    if len(channels) > 1 and any(target >= 32 for target in targets):
        raise ValueError("Use one output at a time for the selected-slot probes.")
    writes = []
    markers = []
    for index, (name, target) in enumerate(channels):
        if name == "opl3-audio":
            writes.append((0, 29, 5, 1))
        setup, on, off = tone_registers(name, target, index)
        writes.extend((0, target, reg, value) for reg, value in setup)
        start = 400_000 + index * 900_000
        writes.extend(((start, target, *on), (start + 600_000, target, *off)))
        markers.append((name, target, on, off))
    tail = len(channels) * 900_000 + 500_000
    for name, target, on, off in markers:
        if name.startswith("opl2-"):
            writes.extend(((tail - 100_000, target, 0xe3, 1), (tail + 1_700_000, target, 0xe3, 0)))
        writes.extend(((tail, target, *on), (tail + 1_600_000, target, *off)))
    writes.sort(key=lambda row: row[0])
    return PsgTrack(writes, tail + 1_900_000, 0, 0)
