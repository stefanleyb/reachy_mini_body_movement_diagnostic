"""Dynamixel Protocol 2.0 packet construction — the ONLY write path in this project.

Register writes go through the daemon's existing ``/api/move/ws/raw/write``
endpoint, which hands the packet to ``backend.write_raw_packet`` and therefore to
the same serialised controller queue every other command uses. Nothing here opens
a serial port, and the read-only ``movement-diagnostics`` layer is not involved:
it stays read-only and is used *independently* to verify that a write landed.
"""

from __future__ import annotations

import struct

INSTRUCTION_WRITE = 0x03
STATUS_INSTRUCTION = 0x55
HEADER = b"\xff\xff\xfd\x00"


def crc16(data: bytes) -> int:
    """Dynamixel Protocol 2.0 CRC-16 (poly 0x8005, init 0x0000, MSB-first)."""
    crc = 0
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def _stuff(payload: bytes) -> bytes:
    """Byte stuffing: an ``FF FF FD`` run inside the payload gets an ``FD`` appended."""
    out = bytearray()
    run = 0
    for b in payload:
        out.append(b)
        if b == 0xFF:
            run = min(run + 1, 2)
        elif b == 0xFD and run == 2:
            out.append(0xFD)
            run = 0
        else:
            run = 0
    return bytes(out)


def build_write_packet(motor_id: int, address: int, value: int, size: int) -> bytes:
    """A Protocol 2.0 WRITE instruction packet.

    Args:
        motor_id: target motor id (1-252; broadcast is deliberately not allowed).
        address: control-table address.
        value: value to write (unsigned, ``size`` bytes, little-endian).
        size: 1, 2 or 4 bytes.
    """
    if not 1 <= motor_id <= 252:
        raise ValueError(f"motor id out of range (broadcast is not allowed): {motor_id}")
    if size not in (1, 2, 4):
        raise ValueError(f"unsupported write size: {size}")
    if not 0 <= value < (1 << (8 * size)):
        raise ValueError(f"value {value} does not fit in {size} byte(s)")
    params = _stuff(struct.pack("<H", address) + value.to_bytes(size, "little"))
    length = len(params) + 3          # instruction + params + 2-byte CRC
    packet = HEADER + bytes([motor_id]) + struct.pack("<H", length) \
        + bytes([INSTRUCTION_WRITE]) + params
    return packet + struct.pack("<H", crc16(packet))


ALERT_BIT = 0x80          # "this device has a standing hardware-error flag"
ERROR_CODE_MASK = 0x7F    # bits 0-6 are the actual instruction result

ERROR_NAMES = {
    0: "success",
    1: "result fail",
    2: "instruction error",
    3: "crc error",
    4: "data range error",
    5: "data length error",
    6: "data limit error",
    7: "access error",
}


def parse_status_error(response: bytes) -> int | None:
    """The status packet's *instruction* result, or ``None`` if not a status packet.

    Bit 7 of the error byte is the Alert bit: it reports that the device has a
    standing Hardware Error Status flag, **not** that this instruction failed.
    This robot permanently sets it (input-voltage flag at 7.5 V, which the
    daemon's own ``read_hardware_errors`` suppresses below 7.8 V), so treating
    the whole byte as a failure rejects every successful write. Only bits 0-6
    are the result.
    """
    if len(response) < 11 or not response.startswith(HEADER):
        return None
    if response[7] != STATUS_INSTRUCTION:
        return None
    return response[8] & ERROR_CODE_MASK


def status_alert_set(response: bytes) -> bool:
    """Whether the device raised the Alert bit (informational, not a failure)."""
    if len(response) < 11 or not response.startswith(HEADER):
        return False
    if response[7] != STATUS_INSTRUCTION:
        return False
    return bool(response[8] & ALERT_BIT)
