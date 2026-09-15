"""Tests for the CAN frame integrity mechanism (checksum + counter scaffolding).

Validates the placeholder T11.9 scheme round-trips and detects corruption. The
exact algorithm/byte layout must still be matched to the .dbc, but the mechanism
must be present and correct.
"""

import struct

from fsd_control.can_adapter import _checksum, STEER_SCALE, THROTTLE_SCALE, BRAKE_SCALE


def _encode(steer, throttle, brake, counter):
    steer_i = int(max(-32768, min(32767, steer * STEER_SCALE)))
    thr_i = int(max(0, min(255, throttle * THROTTLE_SCALE)))
    brk_i = int(max(0, min(255, brake * BRAKE_SCALE)))
    data = list(struct.pack("<hBB", steer_i, thr_i, brk_i)) + [0, 0, 0, 0]
    data[6] = (data[6] & 0xF0) | (counter & 0x0F)
    data[7] = _checksum(data)
    return data


def test_checksum_validates_clean_frame():
    data = _encode(0.1, 0.5, 0.0, 3)
    assert data[7] == _checksum(data)


def test_checksum_detects_corruption():
    data = _encode(-0.2, 0.0, 0.7, 1)
    data[1] ^= 0xFF                      # corrupt a payload byte
    assert data[7] != _checksum(data)


def test_checksum_ignores_byte_eight_only():
    # checksum is defined over the first 7 bytes
    a = _encode(0.0, 0.0, 0.0, 0)
    base = _checksum(a)
    a[7] = (a[7] + 1) & 0xFF            # changing only byte 7 must not affect it
    assert _checksum(a) == base


def test_counter_lives_in_low_nibble():
    data = _encode(0.0, 0.0, 0.0, 0x0A)
    assert (data[6] & 0x0F) == 0x0A
