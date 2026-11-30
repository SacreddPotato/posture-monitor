"""Unit tests for the cable link frame codec (no hardware): py -m unittest laptop/test_cable_link.py"""

import random
import struct
import sys
import unittest
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cable_link import HDR_LEN, T_LOG, T_STATUS, T_VIDEO, Frame, FrameDecoder, encode_frame  # noqa: E402


def frames_only(items):
    return [i for i in items if isinstance(i, Frame)]


class CodecTests(unittest.TestCase):
    def test_layout(self):
        data = encode_frame(T_STATUS, b"{}", 0x1234)
        self.assertEqual(data[:2], b"\xa5\x5a")
        ftype, flags, seq, length, hcrc = struct.unpack_from("<BBHIH", data, 2)
        self.assertEqual((ftype, flags, seq, length), (T_STATUS, 0, 0x1234, 2))
        self.assertEqual(hcrc, zlib.crc32(data[2:10]) & 0xFFFF)
        self.assertEqual(struct.unpack_from("<I", data, HDR_LEN + 2)[0], zlib.crc32(data[2:10] + b"{}"))
        self.assertEqual(len(data), HDR_LEN + 2 + 4)

    def test_roundtrip_sizes(self):
        for size in (0, 1, 15, 4096, 40000, 200000):
            payload = bytes(random.getrandbits(8) for _ in range(size)) if size < 5000 else random.randbytes(size)
            out = frames_only(FrameDecoder().feed(encode_frame(T_VIDEO, payload, 7)))
            self.assertEqual(len(out), 1, size)
            self.assertEqual((out[0].type, out[0].seq, out[0].payload), (T_VIDEO, 7, payload))

    def test_byte_by_byte(self):
        stream = b"".join(encode_frame(T_LOG, f"line {i}".encode(), i) for i in range(5))
        dec = FrameDecoder()
        got = []
        for b in stream:
            got += frames_only(dec.feed(bytes([b])))
        self.assertEqual([f.payload for f in got], [f"line {i}".encode() for i in range(5)])

    def test_text_between_frames(self):
        dec = FrameDecoder()
        items = dec.feed(b"\r\ncable_link: binary link on this port\r\n" + encode_frame(T_LOG, b"x", 1) + b"tail\n")
        self.assertEqual(items[0], "cable_link: binary link on this port")
        self.assertIsInstance(items[1], Frame)
        self.assertEqual(items[2], "tail")

    def test_json_fragments_are_not_text(self):
        dec = FrameDecoder()
        items = dec.feed(b'?Z??{"n":473,"t_ms":48534,"outcome":"val?","echo_us":1157}??\n' + encode_frame(T_LOG, b"ok", 3))
        self.assertEqual([i for i in items if isinstance(i, str)], [])
        self.assertEqual(frames_only(items)[0].payload, b"ok")

    def test_noise_is_not_text(self):
        dec = FrameDecoder()
        noise = bytes(range(128, 256)) * 4 + b"\n"
        items = dec.feed(noise + encode_frame(T_LOG, b"ok", 2))
        self.assertEqual(frames_only(items)[0].payload, b"ok")
        self.assertFalse([i for i in items if isinstance(i, str)])
        self.assertGreater(dec.noise_bytes, 0)

    def test_corrupt_payload_then_resync(self):
        bad = bytearray(encode_frame(T_VIDEO, b"A" * 500, 1))
        bad[100] ^= 0xFF
        dec = FrameDecoder()
        out = frames_only(dec.feed(bytes(bad) + encode_frame(T_STATUS, b"{\"a\":1}", 2)))
        self.assertEqual([f.seq for f in out], [2])
        self.assertEqual(dec.crc_errors, 1)

    def test_damaged_json_frame_is_not_console_text(self):
        bad = bytearray(encode_frame(T_STATUS, b'{"sketch":"cable_link","uptime_ms":1234,"text":"plenty of ascii here"}', 1))
        bad[20] ^= 0x01
        dec = FrameDecoder()
        items = dec.feed(bytes(bad) + encode_frame(T_LOG, b"next", 2))
        self.assertEqual([i for i in items if isinstance(i, str)], [])
        self.assertEqual([f.payload for f in frames_only(items)], [b"next"])

    def test_corrupt_header_then_resync(self):
        bad = bytearray(encode_frame(T_VIDEO, b"B" * 50, 1))
        bad[7] ^= 0x40  # length byte: header CRC no longer matches
        dec = FrameDecoder()
        out = frames_only(dec.feed(bytes(bad) + encode_frame(T_LOG, b"next", 2)))
        self.assertEqual([f.payload for f in out], [b"next"])
        self.assertGreaterEqual(dec.header_errors, 1)

    def test_sync_inside_payload(self):
        payload = b"\xa5\x5a" * 100 + encode_frame(T_LOG, b"inner", 9)
        out = frames_only(FrameDecoder().feed(encode_frame(T_VIDEO, payload, 3) + encode_frame(T_LOG, b"after", 4)))
        self.assertEqual([(f.seq, f.payload[:4]) for f in out], [(3, payload[:4]), (4, b"afte")])

    def test_truncated_frame_stalls_then_recovers(self):
        dec = FrameDecoder()
        part = encode_frame(T_VIDEO, b"C" * 2000, 1)[:500]  # the board rebooted mid-frame
        self.assertEqual(frames_only(dec.feed(part, now=0.0)), [])
        self.assertFalse(dec.check_stall(0.5, 115200))
        self.assertTrue(dec.check_stall(5.0, 115200))
        out = frames_only(dec.feed(encode_frame(T_LOG, b"hello again", 0), now=5.0))
        self.assertEqual([f.payload for f in out], [b"hello again"])

    def test_oversize_length_rejected(self):
        dec = FrameDecoder(max_payload=1024)
        out = frames_only(dec.feed(encode_frame(T_VIDEO, b"D" * 2000, 1) + encode_frame(T_LOG, b"small", 2)))
        self.assertEqual([f.payload for f in out], [b"small"])


if __name__ == "__main__":
    unittest.main()
