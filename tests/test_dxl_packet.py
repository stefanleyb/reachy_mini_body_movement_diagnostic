"""The write-packet encoder, checked against the published reference vector.

This is the only code in the project that can change a motor register, so the
encoding is pinned rather than trusted.
"""

from __future__ import annotations

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from mdiag.dxl_packet import (  # noqa: E402
    build_write_packet,
    crc16,
    parse_status_error,
)

# ROBOTIS e-Manual, Protocol 2.0 "Write" example:
# ID 1, write 512 (0x00000200) to Goal Position (address 116, 4 bytes)
REFERENCE = bytes([
    0xFF, 0xFF, 0xFD, 0x00,   # header
    0x01,                     # id
    0x09, 0x00,               # length
    0x03,                     # write instruction
    0x74, 0x00,               # address 116
    0x00, 0x02, 0x00, 0x00,   # value 512, little-endian
    0xCA, 0x89,               # crc
])


class WritePacketTest(unittest.TestCase):
    def test_matches_the_published_reference_packet(self) -> None:
        self.assertEqual(build_write_packet(1, 116, 512, 4), REFERENCE)

    def test_crc_of_the_reference_body(self) -> None:
        self.assertEqual(crc16(REFERENCE[:-2]),
                         REFERENCE[-2] | (REFERENCE[-1] << 8))

    def test_two_byte_write_shape(self) -> None:
        # position I gain (address 82) on the body motor
        p = build_write_packet(10, 82, 100, 2)
        self.assertTrue(p.startswith(b"\xff\xff\xfd\x00"))
        self.assertEqual(p[4], 10)          # id
        self.assertEqual(p[7], 0x03)        # write instruction
        self.assertEqual(p[8] | (p[9] << 8), 82)
        self.assertEqual(p[10] | (p[11] << 8), 100)
        self.assertEqual(crc16(p[:-2]), p[-2] | (p[-1] << 8))

    def test_broadcast_is_refused(self) -> None:
        with self.assertRaises(ValueError):
            build_write_packet(0xFE, 82, 0, 2)

    def test_rejects_out_of_range_values_and_sizes(self) -> None:
        with self.assertRaises(ValueError):
            build_write_packet(10, 82, 70000, 2)
        with self.assertRaises(ValueError):
            build_write_packet(10, 82, 1, 3)
        with self.assertRaises(ValueError):
            build_write_packet(10, 82, -1, 2)

    def test_status_error_parsing(self) -> None:
        self.assertIsNone(parse_status_error(b""))
        ok = b"\xff\xff\xfd\x00\x0a\x04\x00\x55\x00\x00\x00\x00"
        self.assertEqual(parse_status_error(ok), 0)
        bad = bytearray(ok)
        bad[8] = 0x01
        self.assertEqual(parse_status_error(bytes(bad)), 1)

    def test_alert_bit_is_not_an_instruction_failure(self) -> None:
        """0x80 stopped the first live write: it is the Alert bit, not an error.

        This robot permanently raises it (input-voltage flag at 7.5 V, which the
        daemon itself suppresses below 7.8 V), so a successful write returns
        0x80 and must be accepted.
        """
        from mdiag.dxl_packet import status_alert_set
        alert_only = b"\xff\xff\xfd\x00\x0a\x04\x00\x55\x80\x00\x00\x00"
        self.assertEqual(parse_status_error(alert_only), 0)   # success
        self.assertTrue(status_alert_set(alert_only))

    def test_alert_bit_does_not_mask_a_real_error(self) -> None:
        from mdiag.dxl_packet import status_alert_set
        alert_plus_range = b"\xff\xff\xfd\x00\x0a\x04\x00\x55\x84\x00\x00\x00"
        self.assertEqual(parse_status_error(alert_plus_range), 4)  # data range
        self.assertTrue(status_alert_set(alert_plus_range))


if __name__ == "__main__":
    unittest.main()
