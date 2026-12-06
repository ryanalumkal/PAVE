# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""ARM Serial Wire Debug (ADIv5 SWD) as state machine programs: a host
(debug probe) and a target to emulate a device.

Pins (both roles): SWDIO = state machine pin 0, open drain on uio[7] (it
needs a pull-up; a released line reads 1), SWCLK = pin 1. The host drives
SWCLK by side-set on uo[1]; the target reads it on ui[1]. This is the I2C
link of the test rig (shared SDA, b.ui[1] <- a.uo[1]).

Host (61 words in banks 0-2). One bit per 10 cycles: SWCLK 5 low, 5 high.
The host drives SWDIO while SWCLK is low and the target samples it on the
rise; the target drives after a rise and the host samples at the end of the
next low phase. Each transaction runs on the chip, ACK decision included,
since the data phase has to follow the ACK at once:

    TX FIFO: [request]                        read   RX: [ack, d0-d3, parity]
             [request, d0, d1, d2, d3, par]   write  RX: [ack]
             [0x00, nbits - 1, bits...]       raw sequence (line reset, idle,
                                              JTAG-to-SWD), SWDIO driven
    ack is the 3 ACK bits as sampled (decode_ack(): 1 OK, 2 WAIT, 4 FAULT);
    data bytes are bit-reversed (decode_read()). On any ACK but OK the
    program drops the rest of the TX FIFO (a write's data) and ends the
    transaction with a turnaround, so queue one transaction at a time.

Target (59 words in banks 0 and 1). Waits for a start bit, takes the 8-bit
request (rejecting one whose stop bit isn't 0 or park bit isn't 1, so line
resets and idle cycles pass by, as long as at least 8 idle cycles follow a
line reset) and pushes it to the RX FIFO, then ACKs OK. A read answers with
the 4 data bytes and parity byte the host has queued in the TX FIFO; a write
pushes the 4 data bytes and the parity bit. Follows SWCLK up to clk/20.
"""

import pioemu as P

PINS, X, Y, NULL, PINDIRS, PC, ISR, OSR = P.PINS, P.X, P.Y, P.NULL, P.PINDIRS, P.PC, P.ISR, P.OSR

ACK_OK, ACK_WAIT, ACK_FAULT = 1, 2, 4
NOP = P.mov(NULL, NULL)


def nop(delay=0, side=None):
    return P.mov(NULL, NULL, delay=delay, side=side)


# ---------------------------------------------------------------------------
# Host
# ---------------------------------------------------------------------------


def host_program():
    a = P.Asm()
    a.org(0)
    a(P.set_(PINDIRS, 1, side=1))           # 0: SWDIO open drain; SWCLK idles high
    a(P.pull(side=1))                       # 1: request, or 0x00: raw sequence
    a(P.out(X, 1, side=1))                  # 2: bit 0 (the start bit of a request)
    a.jmp("raw_s", P.NOT_X, side=1)
    a(P.set_(PINS, 1, delay=4, side=0))     # Start (1): SWDIO is set while SWCLK is low
    a(nop(4, side=1))                       #   and sampled by the target on the rise
    a(P.out(PINS, 1, delay=4, side=0))      # APnDP
    a(nop(4, side=1))
    a(P.out(X, 1, side=0))                  # RnW: also kept in X
    a(P.mov(PINS, X, delay=3, side=0))
    a(P.set_(Y, 4, delay=4, side=1))
    a.label("req")
    a(P.out(PINS, 1, delay=4, side=0))      # A[2:3], parity, stop, park
    a.jmp("req", P.Y_DEC, delay=4, side=1)
    a(P.set_(PINS, 1, delay=4, side=0))     # turnaround: release SWDIO
    a(P.set_(Y, 2, delay=4, side=1))        #   the target drives ACK after this rise
    a.label("ack")
    a(nop(3, side=0))
    a(P.in_(PINS, 1, side=0))               # sample at the end of SWCLK low
    a.jmp("ack", P.Y_DEC, delay=4, side=1)
    a(P.set_osr(0b100, side=0))             # OK = 1, 0, 0 (first bit sampled is highest)
    a(P.status(Y, P.STATUS_ISR_EQ_OSR, side=0))
    a(P.push(side=0))                       # ACK -> RX FIFO
    a(P.out(NULL, 8, side=0))               # OSR empty: PULL IfE refills it
    a.jmp("fail_s", P.NOT_Y, side=0)
    a.jmp("write_s", P.NOT_X, side=0)
    a.far("read")
    a.label("write_s")
    a.far("write")
    a.label("fail_s")
    a.far("fail")
    a.label("raw_s")
    a.far("raw")

    a.org(1, 0)
    a.label("read")                         # 32 data bits and parity from the target
    a(P.set_(Y, 31, side=0))
    a.label("rd")
    a(nop(3, side=0))
    a(P.in_(PINS, 1, side=0))
    a(P.push(iff=1, side=1))                # every 8 bits -> RX FIFO
    a.jmp("rd", P.Y_DEC, delay=3, side=1)
    a(nop(3, side=0))
    a(P.in_(PINS, 1, side=0))               # parity
    a(P.push(delay=4, side=1))
    a(nop(4, side=0))                       # turnaround: the target lets go
    a(nop(4, side=1))
    a(P.mov(PC, NULL, side=1))              # back to word 0 of bank 0
    a.org(1, 16)
    a.label("write")
    a(P.set_(Y, 31, delay=4, side=1))       # turnaround clock: the target lets go
    a.label("wr")
    a(P.pull(ife=1, side=0))
    a(P.out(PINS, 1, delay=3, side=0))      # data, LSB first
    a.jmp("wr", P.Y_DEC, delay=4, side=1)
    a(P.pull(ife=1, side=0))                # parity byte
    a(P.out(PINS, 1, delay=3, side=0))
    a(nop(4, side=1))
    a(P.mov(PC, NULL, side=1))
    a.org(1, 24)
    a.label("fail")                         # WAIT, FAULT or no answer
    a(P.set_(P.SET_FIFO, P.FIFO_TX_FLUSH, side=0))  # drop a write's data
    a(nop(3, side=0))
    a(nop(4, side=1))                       # turnaround clock
    a(P.mov(PC, NULL, side=1))

    a.org(2, 0)
    a.label("raw")
    a(P.pull(side=1))                       # bit count - 1
    a(P.out(Y, 8, side=1))
    a.label("rawb")
    a(P.pull(ife=1, side=0))
    a(P.out(PINS, 1, delay=3, side=0))
    a.jmp("rawb", P.Y_DEC, delay=4, side=1)
    a(P.mov(PC, NULL, side=1))
    return a


def request(apndp, rnw, addr):
    """The 8-bit request: start, APnDP, RnW, A[2:3], parity, stop, park."""
    a23 = (addr >> 2) & 3
    body = (apndp & 1) | ((rnw & 1) << 1) | (a23 << 2)
    par = bin(body).count("1") & 1
    return 1 | (body << 1) | (par << 5) | (1 << 7)


def parity32(v):
    return bin(v & 0xFFFFFFFF).count("1") & 1


def decode_ack(byte):
    """ACK value (LSB first on the wire) from the sampled byte."""
    return ((byte >> 2) & 1) | (byte & 2) | ((byte & 1) << 2)


def decode_read(rx5):
    """(value, parity_ok) from the 5 RX bytes of a read's data phase."""
    value = sum(P.rev8(b) << (8 * i) for i, b in enumerate(rx5[:4]))
    return value, (rx5[4] & 1) == parity32(value)


def raw_bytes(bits):
    out = []
    for k in range(0, len(bits), 256):
        chunk = bits[k:k + 256]
        out += [0x00, len(chunk) - 1] + P.pack_lsb(chunk)
    return out


LINE_RESET = [1] * 56 + [0] * 8           # >= 50 ones, then idle cycles
JTAG_TO_SWD = [1] * 56 + [(0xE79E >> i) & 1 for i in range(16)] + LINE_RESET


class Host:
    """Driver for the host program on the first state machine of a block.
    div: clock divider (SWCLK = clk / (10 * div))."""

    def __init__(self, block=0, div=1):
        self.sm = P.block_sms(block)[0]
        self.block, self.div = block, div

    def setup(self, pins=True):
        if pins:
            yield P.cmd_pincfg(P.PAD_OD)    # SWDIO on uio[7]; SWCLK on uo[1]
            yield P.cmd_owner(*P.owner_masks({0: 2 * self.block, 1: 2 * self.block}))
        yield from P.load(host_program(), self.sm, run_=False)
        yield P.cmd_clkdiv(self.div)
        yield P.cmd_ctrl(P.CTRL_RUN)

    def sequence(self, bits):
        yield P.cmd_select(self.sm)
        yield from P.fifo_stream(raw_bytes(bits))

    def line_reset(self, jtag_to_swd=False):
        yield from self.sequence(JTAG_TO_SWD if jtag_to_swd else LINE_RESET)

    def read(self, apndp, addr):
        """(ack, value, parity_ok); value is None unless ack is OK."""
        yield P.cmd_select(self.sm)
        rx = yield from P.fifo_stream([request(apndp, 1, addr)], 1)
        ack = decode_ack(rx[0])
        if ack != ACK_OK:
            return ack, None, None
        rx = yield from P.fifo_stream(n_rx=5)
        return (ack,) + decode_read(rx)

    def write(self, apndp, addr, value):
        """The ACK. The transaction is queued whole (halt, fill, resume), so
        a WAIT or FAULT flushes all of its data, not just what had arrived."""
        yield P.cmd_select(self.sm)
        data = [(value >> (8 * i)) & 0xFF for i in range(4)] + [parity32(value)]
        yield from P.fifo_preload([request(apndp, 0, addr)] + data)
        rx = yield from P.fifo_stream(n_rx=1)
        return decode_ack(rx[0])


# ---------------------------------------------------------------------------
# Target
# ---------------------------------------------------------------------------


def target_program():
    a = P.Asm()
    a.org(0)
    a(P.set_(PINDIRS, 1))                   # SWDIO open drain (released: pins reset high)
    a.label("idle")
    a.call("rise")
    a.jmp("start", P.PIN0)                  # 1 on a rising edge: a start bit
    a.jmp("idle")
    a.label("start")
    a(P.in_(PINS, 1))
    a.call("bit")                           # APnDP
    a.call("bit")                           # RnW
    a(P.mov(OSR, ISR))
    a(P.out(X, 1))                          # X = RnW
    a(P.set_(Y, 2))
    a.label("a23p")
    a.call("bit")                           # A2, A3, parity
    a.jmp("a23p", P.Y_DEC)
    a.call("bit")                           # stop: must be 0
    a.jmp("idle", P.PIN0)
    a.call("bit")                           # park: must be 1
    a.jmp("ok", P.PIN0)
    a.jmp("idle")
    a.label("ok")
    a(P.push(blk=0))                        # request -> RX FIFO
    a(P.set_(Y, P.far_code(1, 0)))          # far jump without touching X
    a(P.mov(PC, Y, P.MOV_BITREV))
    a.label("rise")
    a(P.wait(0, 1))
    a(P.wait(1, 1))
    a(P.ret())
    a.label("bit")
    a(P.wait(0, 1))
    a(P.wait(1, 1))
    a(P.in_(PINS, 1))                       # SWDIO is stable while SWCLK is high
    a(P.ret())

    a.org(1, 0)
    a.call("rise1")                         # turnaround clock; ACK 1 (SWDIO is released)
    a.call("rise1")
    a(P.set_(PINS, 0))                      #   0,
    a.call("rise1")                         #   0
    a.jmp("write", P.NOT_X)
    a(P.pull(blk=0))                        # read: the queued data
    a(P.set_(Y, 31))
    a.label("rd")
    a.call("rise1")
    a(P.out(PINS, 1))                       # each bit right after a rise
    a(P.pull(ife=1, blk=0))
    a.jmp("rd", P.Y_DEC)
    a.call("rise1")
    a(P.out(PINS, 1))                       # parity
    a.call("rise1")
    a(P.set_(PINS, 1))                      # let go,
    a.call("rise1")                         #   and skip the turnaround clock (not a start bit)
    a(P.mov(PC, NULL))
    a.label("write")
    a.call("rise1")
    a(P.set_(PINS, 1))                      # let go after ACK
    a.call("rise1")                         # turnaround clock
    a(P.set_(Y, 31))
    a.label("wr")
    a.call("rise1")
    a(P.in_(PINS, 1))
    a(P.push(iff=1, blk=0))
    a.jmp("wr", P.Y_DEC)
    a.call("rise1")
    a(P.in_(PINS, 1))                       # parity
    a(P.push(blk=0))
    a(P.mov(PC, NULL))
    a.label("rise1")
    a(P.wait(0, 1))
    a(P.wait(1, 1))
    a(P.ret())
    return a


def decode_request(byte):
    """(apndp, rnw, addr) from a request byte the target pushed (as sampled:
    the start bit in bit 7), or None if its parity is wrong."""
    r = P.rev8(byte)
    apndp, rnw, a23 = (r >> 1) & 1, (r >> 2) & 1, (r >> 3) & 3
    if bin((r >> 1) & 15).count("1") & 1 != (r >> 5) & 1:
        return None
    return apndp, rnw, a23 << 2


class Target:
    """Driver for the target program on the first state machine of a block."""

    def __init__(self, block=0):
        self.sm = P.block_sms(block)[0]
        self.block = block

    def setup(self, pins=True):
        if pins:
            yield P.cmd_pincfg(P.PAD_OD)    # SWDIO on uio[7]; SWCLK from ui[1]
            yield P.cmd_owner(*P.owner_masks({0: 2 * self.block}))
        yield from P.load(target_program(), self.sm)

    def queue_read(self, value):
        """The answer to the next read request."""
        yield P.cmd_select(self.sm)
        yield from P.fifo_stream([(value >> (8 * i)) & 0xFF for i in range(4)] + [parity32(value)])

    def requests(self, n):
        """The next n requests: [(apndp, rnw, addr, value_or_None, parity_ok)]."""
        yield P.cmd_select(self.sm)
        out = []
        for _ in range(n):
            req = decode_request((yield from P.fifo_stream(n_rx=1))[0])
            if req and not req[1]:          # a write: its data follows
                rx = yield from P.fifo_stream(n_rx=5)
                value = sum(P.rev8(b) << (8 * i) for i, b in enumerate(rx[:4]))
                out.append(req + (value, (rx[4] & 1) == parity32(value)))
            else:
                out.append(req + (None, None) if req else None)
        return out
