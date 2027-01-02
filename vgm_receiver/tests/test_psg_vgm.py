import binascii
from collections import deque
import contextlib
import importlib.util
import io
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import psg_vgm
import test_tones


class TestTonesTest(unittest.TestCase):
    def test_dual_opl3_stress_timing_and_counts(self):
        track = test_tones.opl3_stress_track()
        self.assertLess(len(track.writes), psg_vgm.MAX_WRITES)
        self.assertEqual(track.duration_us, 12_000_000)
        self.assertEqual(track.writes[:2], [(0, 2, 5, 1), (0, 29, 5, 1)])
        self.assertEqual([row[0] for row in track.writes], sorted(row[0] for row in track.writes))
        for start, count in ((3, 4), (6, 12), (9, 24)):
            for tick, output_order in enumerate(((1, 28), (28, 1))):
                when = start * 1_000_000 + 8_000 * tick
                targets = [target for time, target, _, _ in track.writes if time == when]
                self.assertEqual(targets, [output_order[0]] * count + [output_order[1]] * count)
        self.assertEqual(track.writes[-2:], [(11_000_000, 1, 0xb0, 0x12), (11_000_000, 28, 0xb0, 0x16)])

    def test_opll_solo_order_and_shared_onset(self):
        track = test_tones.track_for(["opll-internal", "opll-1-0", "opll-1-1", "opll-2-3"])
        ons = [(time, target, value) for time, target, reg, value in track.writes if reg == 0x20 and value & 0x10]
        self.assertEqual([(time, target) for time, target, _ in ons[:4]],
                         [(400000, 7), (1300000, 14), (2200000, 15), (3100000, 22)])
        self.assertEqual({time for time, _, _ in ons[4:]}, {4100000})
        self.assertEqual(len(ons), 8)

    def test_port_conflicts_and_wave_test(self):
        for names in (["opl3-audio", "audio-c2"], ["opna", "opn-14"], ["scc", "opm"], ["opll-2-4"]):
            with self.subTest(names=names), self.assertRaises(ValueError):
                test_tones.track_for(names)
        track = test_tones.track_for(["opl2-c2"])
        self.assertEqual([value for _, target, reg, value in track.writes if target == 6 and reg == 0xe3],
                         [0, 1, 0])
        self.assertTrue(test_tones.track_for(["opl3-moon", "audio-c0", "audio-c2"]).writes)


def vgm(commands, fm=False):
    header = bytearray(0x80)
    header[:4] = b"Vgm "
    struct.pack_into("<I", header, 4, len(header) + len(commands) - 4)
    struct.pack_into("<I", header, 8, 0x151)
    struct.pack_into("<I", header, 0x34, len(header) - 0x34)
    struct.pack_into("<I", header, 0x74, 1789773)
    if fm:
        struct.pack_into("<I", header, 0x48, 8_000_000)
        struct.pack_into("<I", header, 0x5c, 14_318_180)
    return bytes(header) + commands


def diagnostic_vgm():
    commands = bytearray.fromhex("a0073e a00070 a00100 a00800 a00900 a00a00")

    def wait_ms(ms):
        commands.extend(struct.pack("<BH", 0x61, ms * 441 // 10))

    wait_ms(800)
    for gap in (700, 1100, 500):
        commands.extend(bytes.fromhex("a00806"))
        wait_ms(180)
        commands.extend(bytes.fromhex("a00800"))
        wait_ms(gap)
    commands.append(0x66)
    return vgm(commands)


LAYERED_SETUP = bytes.fromhex(
    "a0073e a00060 a00100 a00800 a00900 a00a00 "
    "5f0501 5e2021 5e2321 5e403f 5e4314 5e60f0 5e63f0 5e800f 5e830f "
    "5ec031 5ea044 5eb012 "
    "562980 563001 564014 56501f 566000 567000 56800f 569000 "
    "56447f 56487f 564c7f 56b007 56b4c0 56a41a 56a07c"
)
LAYERED_ON = tuple(bytes.fromhex(text) for text in ("a00806", "5eb032", "562810"))
LAYERED_OFF = tuple(bytes.fromhex(text) for text in ("a00800", "5eb012", "562800"))


def layered_pulses_vgm(pulses, duration_ms):
    commands = bytearray(LAYERED_SETUP)
    elapsed_samples = 0

    def wait_until(ms):
        nonlocal elapsed_samples
        target = ms * 441 // 10
        while elapsed_samples < target:
            step = min(target - elapsed_samples, 65535)
            commands.extend(struct.pack("<BH", 0x61, step))
            elapsed_samples += step

    for at_ms, hold_ms, targets in pulses:
        wait_until(at_ms)
        for target in targets:
            commands.extend(LAYERED_ON[target])
        wait_until(at_ms + hold_ms)
        for target in targets:
            commands.extend(LAYERED_OFF[target])
    wait_until(duration_ms)
    commands.append(0x66)
    return vgm(commands, fm=True)


def layered_diagnostic_vgm():
    return layered_pulses_vgm([
        (500, 200, (0,)), (1200, 200, (1,)), (1900, 200, (2,)), (2600, 1500, (0, 1, 2))
    ], 4600)


def calibration_diagnostic_vgm():
    pulses = [(at, 100, (0,)) for at in (1000, 1250, 1500)]
    pulses += [(2500, 240, (2,)), (3100, 240, (1,)), (3700, 240, (0,))]
    pulses += [(at, 160, (0, 1, 2)) for at in range(4800, 10401, 800)]
    pulses += [(at, 100, (0,)) for at in (11600, 11850)]
    return layered_pulses_vgm(pulses, 12500)


class PsgVgmTest(unittest.TestCase):
    def test_waits_and_end_silence(self):
        track = psg_vgm.parse(vgm(bytes.fromhex(
            "a00070 a00100 62 63 70 61 0200 a0073e 61 007d a00e80 66"
        )))
        self.assertEqual(track.writes, [(0, 0, 0, 112), (0, 0, 1, 0), (36735, 0, 7, 62)])
        self.assertEqual(track.duration_us, 762358)
        self.assertEqual(track.ignored, 1)

    def test_short_wait_accumulates_without_drift(self):
        commands = bytes.fromhex("a00070") + b"\x70" * 44100 + bytes.fromhex("a00800 66")
        track = psg_vgm.parse(vgm(commands))
        self.assertEqual(track.writes[-1], (1_000_000, 0, 8, 0))

    def test_rejects_other_chips_and_truncation(self):
        for commands in ("a08000 66", "50 09 66", "a008", "a00800"):
            with self.subTest(commands=commands), self.assertRaises(ValueError):
                psg_vgm.parse(vgm(bytes.fromhex(commands)))

    def test_usb_little_endian_and_crc(self):
        writes = [(25, 0, 7, 62)] * 65
        chunks = list(psg_vgm.chunks(writes))
        self.assertEqual([count for _, count in chunks], [64, 65])
        self.assertEqual(chunks[1][0], b"LDATA 1900000000073e %04x\n" %
                         binascii.crc_hqx(bytes.fromhex("1900000000073e"), 0xffff))

    def test_diagnostic_waits(self):
        track = psg_vgm.parse(diagnostic_vgm())
        self.assertEqual([t for t, chip, reg, value in track.writes if (chip, reg, value) == (0, 8, 6)],
                         [800000, 1680000, 2960000])
        self.assertEqual(track.duration_us, 3640000)

    def test_layered_seq_and_skipped_wait(self):
        track = psg_vgm.parse(vgm(bytes.fromhex("a0073e 562810 5009 5f0501 570803 83 5eb032 57b4c0 66")))
        self.assertEqual(track.writes, [(0, 0, 7, 62), (0, 3, 0x28, 16), (0, 2, 5, 1),
                                        (68, 1, 0xb0, 0x32), (68, 4, 0xb4, 0xc0)])
        self.assertEqual(track.ignored, 3)
        demo = psg_vgm.parse(layered_diagnostic_vgm())
        self.assertEqual([target for time, target, _, _ in demo.writes if time == 2_600_000], [0, 1, 3])
        self.assertEqual([target for time, target, _, _ in demo.writes if time == 4_100_000], [0, 1, 3])
        self.assertEqual(demo.duration_us, 4_600_000)

    def test_calibration_markers_solo_and_eight_triplets(self):
        track = psg_vgm.parse(calibration_diagnostic_vgm())
        starts = {}
        for time, target, reg, value in track.writes:
            if (target, reg, value) in {(0, 8, 6), (1, 0xb0, 0x32), (3, 0x28, 0x10)}:
                starts.setdefault(time // 1000, []).append(target)
        self.assertEqual(starts, {
            1000: [0], 1250: [0], 1500: [0], 2500: [3], 3100: [1], 3700: [0],
            **{ms: [0, 1, 3] for ms in range(4800, 10401, 800)},
            11600: [0], 11850: [0],
        })
        self.assertEqual(track.duration_us, 12_500_000)

    @unittest.skipUnless(importlib.util.find_spec("serial"), "pyserial is not installed")
    def test_sender_upload_and_completion(self):
        from send_psg_usb import main
        check = self
        replies = deque()

        class Port:
            ready = False

            def __enter__(self):
                return self

            def __exit__(self, *args):
                pass

            def readline(self):
                return replies.popleft() if replies else b""

            def write(self, data):
                line = data.strip()
                if line == b"?":
                    if self.ready:
                        replies.append(b"mode=vgm upload=3 records=12 sent=12 ack=12 finish=1 abort=0\n")
                        replies.extend((b"chip=PSG records=12 sent=12 ack=12\n",
                                        b"chip=OPL3 records=0 sent=0 ack=0\n",
                                        b"chip=OPNA records=0 sent=0 ack=0\n"))
                    else:
                        replies.append(b"mode=fixed upload=0\n")
                elif line == b"LBEGIN 12 3640000":
                    replies.append(b"OK LBEGIN 3\n")
                elif line.startswith(b"LDATA "):
                    _, payload, crc = line.split()
                    raw = bytes.fromhex(payload.decode("ascii"))
                    check.assertEqual(binascii.crc_hqx(raw, 65535), int(crc, 16))
                    check.assertEqual(list(struct.iter_unpack("<IBBB", raw)),
                                      psg_vgm.parse(diagnostic_vgm()).writes)
                    replies.append(b"OK LDATA 12\n")
                elif line == b"LEND":
                    self.ready = True
                    replies.append(b"OK VREADY 3\n")
                else:
                    check.fail(f"Unexpected command {line!r}")

        with tempfile.TemporaryDirectory() as folder:
            file = Path(folder) / "test.vgm"
            file.write_bytes(diagnostic_vgm())
            output = io.StringIO()
            with patch("serial.Serial", return_value=Port()), contextlib.redirect_stdout(output):
                with patch.object(sys, "argv", ["send_psg_usb.py", "COM9", "--vgm", str(file), "--wait", "1"]):
                    self.assertEqual(main(), 0)
            self.assertIn("OK VREADY 3", output.getvalue())
            self.assertIn("finish=1", output.getvalue())
            self.assertIn("chip=PSG records=12 sent=12 ack=12", output.getvalue())


if __name__ == "__main__":
    unittest.main()
