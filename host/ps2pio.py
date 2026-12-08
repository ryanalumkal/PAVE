# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""PS/2 (keyboard / mouse) as state machine programs: the device side, to
emulate a keyboard or mouse, and the host side.

Frames are 11 bits: start (0), 8 data bits LSB first, odd parity, stop (1).
The device always generates the clock.

  device -> host: the device changes DATA while CLK is high; the host reads
                  it on the falling edge.
  host -> device: the host holds CLK low (inhibit), pulls DATA low (request
                  to send) and lets CLK go. The device clocks 10 bits in
                  (data, parity, stop), reading DATA while CLK is high, then
                  ACKs by pulling DATA low for an 11th clock.

Pins (both roles): DATA = state machine pin 0, open drain on uio[7]; CLK =
pin 1, by side-set, either open drain on uio[6] (pad=True, a real PS/2 bus:
both lines need pull-ups) or driven on uo[1] and read on ui[1] (pad=False:
the I2C link of the test rig, where only the device drives CLK and the
host's inhibit isn't seen; the device then starts receiving on DATA low).

One PS/2 clock is 10 state machine cycles to send (5 high, 5 low) and 14 to
receive (8 low), so run the state machine at 125 kHz (CLKDIV 400 at 50 MHz)
for a 12.5 kHz clock; Ps2 picks the divider.

Host interface, both roles:
    TX FIFO: two bytes per byte sent: data, then parity | stop << 1 (tx_bytes())
    RX FIFO: two bytes per byte received: data bit-reversed, then
             parity << 1 | stop (rx_decode()); the host program also pushes
             one byte after each byte it sends: 0 if the device ACKed it.

Both programs start a transfer only once the host sets IRQ flag F_GO (the
driver does, after writing all of it), so a slow host can't leave a frame
waiting for its second FIFO byte. Device (28 words): sends the queued bytes
whenever CLK is high (not inhibited), then clears F_GO; inhibit during a
frame is not noticed. Host (32 words): sends one byte per F_GO.
"""

import pioemu as P

PINS, X, Y, NULL, PINDIRS, PC, ISR, OSR = P.PINS, P.X, P.Y, P.NULL, P.PINDIRS, P.PC, P.ISR, P.OSR


F_GO = 0  # IRQ flag: the host has queued a whole transfer (both FIFO bytes of each byte)


def nop(delay=0, side=None):
    return P.mov(NULL, NULL, delay=delay, side=side)


def device_program():
    a = P.Asm()
    a(P.set_(PINDIRS, 3))                   # DATA and CLK open drain (released)
    a.label("idle")
    a(P.wait(1, 1))                         # CLK low: the host inhibits us
    a.jmp("dhigh", P.PIN0)
    a.jmp("rx")                             # DATA low, CLK high: request to send
    a.label("dhigh")
    a(P.status(X, F_GO))                    # the host has queued whole bytes
    a.jmp("idle", P.NOT_X)
    a(P.status(X, P.STATUS_TX_EMPTY))
    a.jmp("tx", P.NOT_X)
    a(P.irq(F_GO, clear=True))              # all sent
    a.jmp("idle")
    a.label("tx")
    a(P.pull(side=1))
    a(P.set_(PINS, 0, delay=4, side=1))     # start bit, CLK high
    a(P.set_(Y, 9, delay=4, side=0))        # CLK low: the host reads it
    a.label("txb")
    a(P.pull(ife=1, delay=2, side=1))       # data, parity, stop
    a(P.out(PINS, 1, delay=1, side=1))      #   DATA changes in the middle of CLK high
    a.jmp("txb", P.Y_DEC, delay=4, side=0)  #   CLK low
    a.jmp("idle", delay=7, side=1)          # CLK released; a gap before the next frame
    a.label("rx")
    a(P.set_(Y, 9, delay=7, side=1))        # data, parity, stop
    a.label("rxb")
    a(nop(7, side=0))                       # CLK low: the host sets DATA
    a(nop(1, side=1))
    a(P.in_(PINS, 1, delay=1, side=1))      # read DATA while CLK is high
    a(P.push(iff=1, blk=0, side=1))
    a.jmp("rxb", P.Y_DEC, side=1)
    a(P.set_(PINS, 0, delay=1, side=1))     # ACK: DATA low,
    a(nop(7, side=0))                       #   an 11th clock,
    a(P.set_(PINS, 1, delay=3, side=1))     #   then let both go
    a(P.push(blk=0, side=1))                # parity and stop bits
    a.jmp("idle", side=1)
    return a


def host_program():
    a = P.Asm()
    a(P.set_(PINDIRS, 3))
    a.label("idle")
    a.jmp("check", P.PIN1)
    a.jmp("rx")                             # the device pulled CLK low: a start bit
    a.label("check")
    a(P.status(X, F_GO))                    # a byte to send, queued whole
    a.jmp("idle", P.NOT_X)
    a.label("tx")
    a(P.irq(F_GO, clear=True))
    a(P.pull())
    a(P.set_(PINS, 1, delay=7, side=0))     # inhibit: CLK low
    a(nop(7, side=0))
    a(nop(7, side=0))
    a(P.set_(PINS, 0, delay=7, side=0))     # request to send: DATA low
    a(P.set_(Y, 9, side=1))                 # let CLK go: the device clocks the bits in
    a(P.wait(1, 1))                         # (our own release reaches pin 1 2 cycles late)
    a.label("txb")
    a(P.pull(ife=1))
    a(P.wait(0, 1))
    a(P.out(PINS, 1))                       # change DATA while CLK is low
    a(P.wait(1, 1))
    a.jmp("txb", P.Y_DEC)
    a(P.wait(0, 1))                         # 11th clock: the device's ACK
    a(P.in_(PINS, 1))
    a(P.push(blk=0))                        # 0 = ACKed
    a(P.wait(1, 1))
    a.jmp("idle")
    a.label("rx")
    a(P.set_(Y, 9))                         # data, parity, stop
    a.label("rxw")
    a(P.wait(1, 1))
    a(P.wait(0, 1))                         # falling edge: DATA is valid
    a(P.in_(PINS, 1))
    a(P.push(iff=1, blk=0))
    a.jmp("rxw", P.Y_DEC)
    a(P.push(blk=0))                        # parity and stop bits
    a(P.wait(1, 1))
    a.jmp("idle")
    return a


def odd_parity(byte):
    return 1 - (bin(byte & 0xFF).count("1") & 1)


def tx_bytes(data):
    """TX FIFO bytes for each byte to send: data, parity | stop << 1."""
    out = []
    for d in data:
        out += [d & 0xFF, odd_parity(d) | 2]
    return out


def rx_decode(rx):
    """[(byte, ok)] from pairs of RX bytes (ok: parity and stop bit right)."""
    out = []
    for i in range(0, len(rx) - 1, 2):
        d = P.rev8(rx[i])
        parity, stop = (rx[i + 1] >> 1) & 1, rx[i + 1] & 1
        out.append((d, parity == odd_parity(d) and stop == 1))
    return out


class Ps2:
    """Driver for either role on one state machine. sm_hz: the state machine
    clock before division; clock_hz: the PS/2 clock (div=1 runs it at sm_hz/10)."""

    def __init__(self, device, sm=P.SM0, sm_hz=50_000_000, clock_hz=12_500, pad=True, div=None):
        self.device, self.sm, self.pad = device, sm, pad
        self.div = div if div is not None else max(1, round(sm_hz / (10 * clock_hz)))

    def setup(self, pins=True):
        if pins:
            yield P.cmd_pincfg(P.PAD_OD, P.PAD_OD if self.pad else P.PAD_OFF)
        prog = device_program() if self.device else host_program()
        yield from P.load(prog, self.sm, run_=False)
        yield P.cmd_clkdiv(self.div)
        yield P.cmd_ctrl(P.CTRL_RUN)

    def _go_clear(self, polls=5000):
        block = 0 if self.sm in (P.SM0, P.SM1) else 1
        for _ in range(polls):
            if not ((yield P.cmd_irq_flags(self.sm))[1] >> (4 * block + F_GO)) & 1:
                return
        raise TimeoutError("PS/2 transfer never finished")

    def send(self, data):
        """Device: queue bytes to send (8 at a time: the FIFO holds 16).
        Host: send each byte, each followed by its ACK; returns the ACKs.
        A transfer's FIFO bytes are all written before F_GO lets the program
        start it, so a slow host can't leave it waiting for its parity byte
        in the middle of a frame."""
        yield P.cmd_select(self.sm)
        data = list(data)
        if self.device:
            for k in range(0, len(data), 8):
                yield from self._go_clear()
                yield from P.fifo_stream(tx_bytes(data[k:k + 8]))
                yield from P.exec_(P.irq(F_GO))
            return None
        acks = []
        for d in data:
            yield from P.fifo_stream(tx_bytes([d]))
            yield from P.exec_(P.irq(F_GO))
            rx = yield from P.fifo_stream(n_rx=1)
            acks.append(rx[0] == 0)
        return acks

    def receive(self, n):
        """The next n bytes received: [(byte, ok)]."""
        yield P.cmd_select(self.sm)
        return rx_decode((yield from P.fifo_stream(n_rx=2 * n)))
