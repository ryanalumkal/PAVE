# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""Ethernet framing over Manchester code (the 10BASE-T line code) as state
machine programs: a transmitter and a receiver.

Manchester (IEEE 802.3): every bit has a transition in its middle, low to
high for 1 and high to low for 0, so each bit is two halves: the complement
of the bit, then the bit. Frames are a 7-byte preamble (0x55), the SFD
(0xD5), then the frame from the destination address to the FCS (CRC-32), all
LSB first, then the line goes high for at least 2 bits (end of frame) and
back to idle (low). Single-ended, on state machine pin 0: a real 10BASE-T
port also needs a differential driver and the isolation transformer.

TX (tx_program(h1, h2)): first half h1 cycles, second half h2 (h2 >= 3: the
last bit of each byte also loads the next byte and loops). (2, 3) is 10
Mbit/s at 50 MHz, with the mid-bit transition 10 ns early. The host queues
[byte count - 1, preamble, SFD, frame..., one spare byte] (tx_bytes()): at 10
Mbit/s the TX FIFO drains in 13 us, faster than the SPI host interface can
refill it, so frames longer than the FIFO need a slower bit rate. At most
256 bytes, preamble included.

RX (rx_program(), 20 state machine cycles per bit, 2.5 Mbit/s at 50 MHz;
use the clock divider for slower rates): finds the preamble and the SFD,
decodes each bit from its mid-bit transition (so it follows the sender's
clock), checks the FCS with the CRC unit and pushes the frame's bytes (bit-
reversed: rx_decode() fixes that) and then a status byte, 1 if the FCS is
good. The end of a frame is 1 bit or more without a mid-bit transition. It
then sets IRQ flag 0 and waits until the host clears it before looking for
the next frame. 10 Mbit/s receive is out of reach: it would need a sample
point to within a cycle at 5 cycles per bit, and the host would have to
drain 1.25 MB/s.
"""

import pioemu as P

PINS, X, Y, NULL, PINDIRS, PC, ISR, OSR = P.PINS, P.X, P.Y, P.NULL, P.PINDIRS, P.PC, P.ISR, P.OSR

PREAMBLE = [0x55] * 7
SFD = 0xD5
RX_CPB = 20         # receiver: state machine cycles per bit
F_FRAME = 0         # RX: IRQ flag set at the end of each frame


def nop(delay=0, side=None):
    return P.mov(NULL, NULL, delay=delay, side=side)


def tx_program(h1=2, h2=3, idle_bits=3):
    """Manchester transmitter: h1 / h2 cycles per half bit (h1 >= 1, h2 >= 3)."""
    assert 1 <= h1 <= 8 and 3 <= h2 <= 8
    a = P.Asm()
    a(P.set_(PINS, 0))                      # 0: idle low
    a(P.pull())                             # 1: byte count - 1
    a(P.out(Y, 8))                          # 2
    a(P.pull())                             # 3: first byte
    a.label("byte")
    for i in range(8):
        a(P.mov(PINS, OSR, P.MOV_INVERT, delay=h1 - 1))   # first half: ~bit
        if i < 7:
            a(P.out(PINS, 1, delay=h2 - 1))               # second half: bit
    a(P.out(PINS, 1, delay=h2 - 3))         # bit 7, then its second half goes on
    a(P.pull())                             #   while the next byte loads
    a.jmp("byte", P.Y_DEC)                  #   (the spare byte after the last)
    # end of frame: high for idle_bits bits, then idle low
    hold = idle_bits * (h1 + h2)
    a(P.set_(PINS, 1, delay=min(7, hold - 1)))
    hold -= min(8, hold)
    while hold > 0:
        a(nop(min(7, hold - 1)))
        hold -= min(8, hold)
    a.jmp(0)
    return a


def rx_program(cpb=RX_CPB):
    """Manchester receiver, cpb (16-24) state machine cycles per bit."""
    assert 16 <= cpb <= 24
    # From a mid-bit transition the sampling point is 3/4 of a bit later,
    # in the first half of the next bit; the level there is its complement,
    # so the next mid-bit transition goes the other way and gives the bit.
    d = round(0.75 * cpb) - 8               # NOP so the sample is ~3/4 bit on
    t = cpb // 2                            # poll iterations before "no transition"
    a = P.Asm()
    a.label("start")
    a(P.wait(0, 0))                         # idle (or the end of the last frame)
    a(P.wait(1, 0))                         # first rise: the middle of a preamble 1
    a(P.set_(Y, 0))                         # Y = 0: hunting for the SFD
    a.label("hunt")
    a.call("dec")
    a.jmp("one", P.PIN0)
    a.jmp("hunt")
    a.label("one")
    a.call("dec")
    a.jmp("sfd", P.PIN0)                    # 1 after 1: the end of the SFD
    a.jmp("hunt")
    a.label("sfd")
    a(P.set_(P.SET_CRC, P.CRC_RESTART | P.CRC_IN))
    a(P.set_(Y, 1))                         # Y = 1: in a frame
    a.label("data")
    a.call("dec")
    a(P.in_(PINS, 1))                       # the bit (the level after its transition)
    a(P.push(iff=1, blk=0))
    a.jmp("data")
    a.label("dec")
    a(nop(d))
    a.jmp("dhigh", P.PIN0)
    a(P.set_(X, t))
    a.label("dlow")
    a.jmp("done", P.PIN0)                   # low -> high: a 1
    a.jmp("dlow", P.X_DEC)
    a.label("eof")                          # no transition: the end of the frame
    a.jmp("start", P.NOT_Y)                 # (or noise while hunting)
    a(P.mov(ISR, P.MOV_CRC_OK))
    a(P.push(blk=0))                        # status byte; ISR count back to 0
    a(P.set_(P.SET_CRC, 0))
    a(P.irq(F_FRAME))
    a(P.wait_irq(0, F_FRAME))               # until the host has taken the frame
    a.jmp("start")
    a.label("dhigh")
    a(P.set_(X, t))
    a.label("dhp")
    a.jmp("dhc", P.PIN0)
    a.label("done")                         # high -> low: a 0
    a(P.ret())
    a.label("dhc")
    a.jmp("dhp", P.X_DEC)
    a.jmp("eof")
    return a


def crc32(data):
    """IEEE 802.3 CRC-32 (as zlib.crc32)."""
    crc = 0xFFFFFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ (0xEDB88320 if crc & 1 else 0)
    return crc ^ 0xFFFFFFFF


def frame(dst, src, ethertype, payload, pad=True):
    """Destination, source, EtherType, payload (padded to 46 bytes) and FCS."""
    body = list(dst) + list(src) + [ethertype >> 8, ethertype & 0xFF] + list(payload)
    if pad and len(body) < 60:
        body += [0] * (60 - len(body))
    fcs = crc32(body)
    return body + [(fcs >> (8 * i)) & 0xFF for i in range(4)]


def tx_bytes(frame_bytes):
    """TX FIFO bytes for one frame: count - 1, preamble, SFD, frame, spare."""
    wire = PREAMBLE + [SFD] + list(frame_bytes)
    assert len(wire) <= 256
    return [len(wire) - 1] + wire + [0]


def rx_decode(rx):
    """(frame bytes, fcs_ok) from the receiver's bytes for one frame."""
    return [P.rev8(b) for b in rx[:-1]], rx[-1] == 1


class Tx:
    def __init__(self, sm=P.SM0, h1=2, h2=3, div=1):
        self.sm, self.h1, self.h2, self.div = sm, h1, h2, div

    def setup(self):
        yield from P.load(tx_program(self.h1, self.h2), self.sm, run_=False)
        yield P.cmd_clkdiv(self.div)
        yield P.cmd_ctrl(P.CTRL_RUN)

    def send(self, frame_bytes, preload=True):
        yield P.cmd_select(self.sm)
        data = tx_bytes(frame_bytes)
        if preload:
            data = yield from P.fifo_preload(data)
        yield from P.fifo_stream(data)


class Rx:
    def __init__(self, block=0, div=1):
        self.sm = P.block_sms(block)[0]
        self.block, self.div = block, div

    def setup(self):
        yield P.cmd_select(self.sm)
        for t in P.cmd_crc(*P.CRC_ETH32):
            yield t
        yield from P.load(rx_program(), self.sm, run_=False)
        yield P.cmd_clkdiv(self.div)
        yield P.cmd_ctrl(P.CTRL_RUN)

    def receive(self, polls=2000):
        """The next frame: (frame bytes, fcs_ok), or None if none came."""
        yield P.cmd_select(self.sm)
        rx = []
        for _ in range(polls):
            done = ((yield P.cmd_irq_flags(self.sm))[1] >> (4 * self.block + F_FRAME)) & 1
            rx += yield from P.read_all()
            if done:
                rx += yield from P.read_all()
                yield P.cmd_select(self.sm)
                yield from P.exec_(P.irq(F_FRAME, clear=True))
                return rx_decode(rx)
        return None
