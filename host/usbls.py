# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""Low-speed USB packets: PIDs, tokens, DATA packets with CRC16, handshakes,
setup requests, and a line-level encoder/decoder used by the simulation bus
models. The chip runs USB as state machine programs: see usbpio.py.

Runs on CPython (the cocotb tests) and MicroPython (the ESP32). No dependencies.
"""

BIT_HZ = 1_500_000  # low-speed USB


# ---------------------------------------------------------------------------
# Packets
# ---------------------------------------------------------------------------

PID_OUT, PID_IN, PID_SOF, PID_SETUP = 0x1, 0x9, 0x5, 0xD
PID_DATA0, PID_DATA1 = 0x3, 0xB
PID_ACK, PID_NAK, PID_STALL = 0x2, 0xA, 0xE


def pid_byte(pid):
    return (pid & 0xF) | ((~pid & 0xF) << 4)


def _bits_lsb(data):
    return [(b >> i) & 1 for b in data for i in range(8)]


def crc5_bits(bits):
    c = 0x1F
    for d in bits:
        fb = d ^ (c >> 4)
        c = ((c << 1) & 0x1F) ^ (0x05 if fb else 0)
    return c


def crc16_bits(bits):
    c = 0xFFFF
    for d in bits:
        fb = d ^ (c >> 15)
        c = ((c << 1) & 0xFFFF) ^ (0x8005 if fb else 0)
    return c


def _pack(bits):
    return [sum(bits[8 * n + i] << i for i in range(8)) for n in range(len(bits) // 8)]


def token(pid, addr, ep):
    """OUT / IN / SETUP token: 3 bytes, CRC5 included."""
    field = (addr & 0x7F) | ((ep & 0xF) << 7)
    bits = [(field >> i) & 1 for i in range(11)]
    c = crc5_bits(bits) ^ 0x1F
    bits += [(c >> (4 - i)) & 1 for i in range(5)]  # CRC goes out MSB first
    return [pid_byte(pid)] + _pack(bits)


def data(pid, payload):
    """DATA0 / DATA1 packet with CRC16."""
    payload = list(payload)
    c = crc16_bits(_bits_lsb(payload)) ^ 0xFFFF
    bits = [(c >> (15 - i)) & 1 for i in range(16)]
    return [pid_byte(pid)] + payload + _pack(bits)


def handshake(pid):
    return [pid_byte(pid)]


def check(packet):
    """(pid, payload) of a received packet, or None if its PID or CRC is bad."""
    if not packet:
        return None
    p = packet[0]
    if (p >> 4) != (~p & 0xF):
        return None
    pid = p & 0xF
    kind = pid & 3
    body = list(packet[1:])
    if kind == 2:  # handshake
        return (pid, []) if not body else None
    if kind == 1:  # token
        ok = len(body) == 2 and crc5_bits(_bits_lsb(body)) == 0b01100
        return (pid, body) if ok else None
    if kind == 3:  # data
        ok = len(body) >= 2 and crc16_bits(_bits_lsb(body)) == 0x800D
        return (pid, body[:-2]) if ok else None
    return None


def setup_packet(bm_request_type, b_request, w_value=0, w_index=0, w_length=0):
    return [bm_request_type, b_request, w_value & 0xFF, w_value >> 8,
            w_index & 0xFF, w_index >> 8, w_length & 0xFF, w_length >> 8]


# ---------------------------------------------------------------------------
# Line coding (simulation bus models)
# ---------------------------------------------------------------------------

J, K, SE0 = "J", "K", "0"


def encode_line(packet):
    """Line states (one per bit) for a packet: SYNC, NRZI with stuffing, SE0 SE0 J."""
    bits = [0, 0, 0, 0, 0, 0, 0, 1] + _bits_lsb(packet)
    out, level, ones = [], J, 0
    for b in bits:
        if b:
            ones += 1
        else:
            level = K if level == J else J
            ones = 0
        out.append(level)
        if ones == 6:
            level = K if level == J else J
            out.append(level)
            ones = 0
    return out + [SE0, SE0, J]


def decode_line(states):
    """Inverse of encode_line on one sample per bit (starting at the first K).
    Returns the packet bytes, or raises ValueError."""
    if not states or states[0] != K:
        raise ValueError("packet must start with K")
    bits, prev, ones, i = [], J, 0, 0
    while i < len(states) and states[i] != SE0:
        s = states[i]
        b = 1 if s == prev else 0
        prev = s
        i += 1
        if ones == 6:
            if b:
                raise ValueError("bit stuffing error")
            ones = 0
            continue
        ones = ones + 1 if b else 0
        bits.append(b)
    if bits[:8] != [0, 0, 0, 0, 0, 0, 0, 1]:
        raise ValueError("bad SYNC %r" % bits[:8])
    bits = bits[8:]
    if len(bits) % 8:
        raise ValueError("%d bits is not whole bytes" % len(bits))
    return _pack(bits)


# ---------------------------------------------------------------------------
# Standard requests
# ---------------------------------------------------------------------------

GET_STATUS, CLEAR_FEATURE, SET_FEATURE, SET_ADDRESS = 0, 1, 3, 5
GET_DESCRIPTOR, SET_DESCRIPTOR, GET_CONFIGURATION, SET_CONFIGURATION = 6, 7, 8, 9
DESC_DEVICE, DESC_CONFIGURATION, DESC_STRING = 1, 2, 3
