import unittest

from laptop.serial_protocol import (
    FLAG_MAGNETIC_HEADING_USED,
    FLAG_TRANSMISSION_ERROR_SEEN,
    ProtocolError,
    crc16_ccitt_false,
    encode_frame,
    parse_frame,
    sequence_is_newer,
)


class SerialProtocolTests(unittest.TestCase):
    def test_crc_known_vector(self) -> None:
        self.assertEqual(crc16_ccitt_false(b"123456789"), 0x29B1)

    def test_round_trip_attitude_frame(self) -> None:
        frame = encode_frame(
            17, 123456, -1234, 2500, 17999,
            FLAG_MAGNETIC_HEADING_USED | FLAG_TRANSMISSION_ERROR_SEEN,
        )
        packet = parse_frame(frame)
        self.assertEqual(packet.sequence, 17)
        self.assertEqual(packet.timestamp_ms, 123456)
        self.assertEqual((packet.roll_deg, packet.pitch_deg, packet.yaw_deg),
                         (-12.34, 25.0, 179.99))
        self.assertTrue(packet.magnetic_heading_used)
        self.assertTrue(packet.transmission_error_seen)

    def test_corrupted_payload_is_rejected(self) -> None:
        frame = bytearray(encode_frame(1, 2, 300, 400, 500))
        frame[8] ^= 1
        with self.assertRaises(ProtocolError):
            parse_frame(bytes(frame))

    def test_noncanonical_decimal_field_is_rejected(self) -> None:
        payload = b"01,1,1000,0,0,0,0"
        checksum = crc16_ccitt_false(payload)
        frame = b"@" + payload + f"*{checksum:04X}\n".encode("ascii")
        with self.assertRaises(ProtocolError):
            parse_frame(frame)

    def test_wrapping_sequence_order(self) -> None:
        self.assertTrue(sequence_is_newer(0, 0xFFFFFFFF))
        self.assertFalse(sequence_is_newer(10, 10))
        self.assertFalse(sequence_is_newer(5, 10))


if __name__ == "__main__":
    unittest.main()
