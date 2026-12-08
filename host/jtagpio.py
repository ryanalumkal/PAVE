# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""JTAG (IEEE 1149.1) as state machine programs: a controller (probe) and a
TAP target to emulate a device.

Controller (10 words, pin base 0), same pins as SPI_CONTROLLER:

    uo[0] TDI   uo[1] TCK (side-set)   uo[2] TMS   ui[0] TDO

  The host streams TMS/TDI for each TCK, two TCKs per FIFO byte, and gets
  every TDO sample back, 8 per RX byte. TCK is clk/10 by default (5 MHz at
  50 MHz): 5 cycles low (TDI and TMS change 2 cycles in), 5 high, with TDO
  sampled at the end of TCK high. JTAG is fully static, so if the host falls
  behind, TCK simply stops low. Shift helpers (scan_ir(), scan_dr(), ...)
  build the TMS sequences from Run-Test/Idle.

Target (TAP emulator, 52 words in banks 0 and 1, pin base 1), same pins as
SPI_TARGET:

    ui[0] TDI   ui[1] TCK   ui[2] TMS   uo[0] TDO

  The full 16-state TAP controller, following TCK and TMS on its own. The IR
  captures 0b...0001, as 1149.1 requires. Every DR (whatever the IR holds)
  shifts out the bytes the host has queued in the TX FIFO, LSB first, one
  byte per 8 bits (a new byte at each Capture-DR). Every scan, IR or DR,
  hands the host the bits shifted in on TDI: a byte for each 8 bits as they
  arrive, then one with the remaining n mod 8 bits (0 if none) at Update.
  TCK up to clk/20 (a state change takes a few cycles to decide), so run the
  controller with div=2 or more against it. Uses state machine pins 0 (TCK),
  1 (TMS) and 7 (TDI and TDO, physical pin 0); MOV PINS also writes the SM's
  other pins, so give it only physical pin 0 with OWNER if others are in use.
"""

import pioemu as P

PINS, X, Y, NULL, PINDIRS, PC, ISR, OSR = P.PINS, P.X, P.Y, P.NULL, P.PINDIRS, P.PC, P.ISR, P.OSR

# ---------------------------------------------------------------------------
# Controller
# ---------------------------------------------------------------------------

CONTROLLER = [
    P.pull(),                               # 0: TCK count - 1
    P.out(Y, 8),                            # 1
    P.push(iff=1, side=0),                  # 2: TCK low; 8 TDO samples -> RX FIFO
    P.pull(ife=1, side=0),                  # 3: two TCKs per FIFO byte
    P.out(PINS, 4, delay=2, side=0),        # 4: TDI (pin 0), TMS (pin 2): 5 cycles low
    P.jmp(6, delay=2, side=1),              # 5: TCK rises (the target samples TMS, TDI)
    P.in_(PINS, 1, side=1),                 # 6: sample TDO at the end of TCK high
    P.jmp(2, P.Y_DEC, side=1),              # 7: 5 cycles high
    P.push(side=0),                         # 8: the last 1-8 samples; TCK idles low
    P.jmp(0),                               # 9
]


def clock_bytes(tms, tdi):
    """TX FIFO bytes for one run of TCKs: [count - 1, nibbles...], each
    nibble TDI | TMS << 2, the first TCK in the low nibble."""
    assert len(tms) == len(tdi) and 1 <= len(tms) <= 256
    nib = [(d & 1) | ((m & 1) << 2) for m, d in zip(tms, tdi)]
    if len(nib) % 2:
        nib.append(0)
    return [len(tms) - 1] + [nib[i] | (nib[i + 1] << 4) for i in range(0, len(nib), 2)]


def rx_count(n):
    return (n + 7) // 8


# TMS sequences from Run-Test/Idle, and the bits of a scan
TMS_RESET = [1, 1, 1, 1, 1, 0]   # from any state: Test-Logic-Reset, then Run-Test/Idle
TO_SHIFT_DR = [1, 0, 0]          # RTI -> Select-DR -> Capture-DR -> Shift-DR
TO_SHIFT_IR = [1, 1, 0, 0]       # RTI -> Select-DR -> Select-IR -> Capture-IR -> Shift-IR
FROM_EXIT1 = [1, 0]              # Exit1 -> Update -> RTI


def scan_seq(ir, bits):
    """(tms, tdi, first, n) for one IR or DR scan from Run-Test/Idle back to
    it: the TDO samples of the scan are tdo[first:first + n]."""
    to = TO_SHIFT_IR if ir else TO_SHIFT_DR
    n = len(bits)
    tms = to + [0] * (n - 1) + [1] + FROM_EXIT1
    tdi = [0] * len(to) + list(bits) + [0, 0]
    return tms, tdi, len(to), n


class Controller:
    """Driver for CONTROLLER on one state machine (generators: run with
    P.run() / P.arun()). div: the clock divider (TCK = clk / (10 * div))."""

    def __init__(self, sm=P.SM0, div=1):
        self.sm, self.div = sm, div

    def setup(self, pins=True):
        if pins:
            yield P.cmd_pincfg(P.PAD_OFF)   # TDI on uo[0], TDO from ui[0]
        yield from P.load(CONTROLLER, self.sm, run_=False)
        yield P.cmd_clkdiv(self.div)
        yield P.cmd_ctrl(P.CTRL_RUN)

    def clocks(self, tms, tdi):
        """Run len(tms) TCKs; returns the TDO samples."""
        out = []
        for k in range(0, len(tms), 256):
            t, d = tms[k:k + 256], tdi[k:k + 256]
            yield P.cmd_select(self.sm)
            rx = yield from P.fifo_stream(clock_bytes(t, d), rx_count(len(t)))
            out += P.unpack_in(rx, len(t))
        return out

    def reset(self):
        """Five TMS=1 clocks (Test-Logic-Reset from any state), then Run-Test/Idle."""
        yield from self.clocks(TMS_RESET, [0] * len(TMS_RESET))

    def scan(self, ir, bits):
        """Shift bits (LSB first, as on the wire) through the IR or the
        selected DR, from Run-Test/Idle back to it; returns what came out."""
        tms, tdi, first, n = scan_seq(ir, bits)
        tdo = yield from self.clocks(tms, tdi)
        return tdo[first:first + n]

    def scan_ir(self, value, nbits):
        return to_int((yield from self.scan(True, from_int(value, nbits))))

    def scan_dr(self, value, nbits):
        return to_int((yield from self.scan(False, from_int(value, nbits))))


def from_int(v, n):
    return [(v >> i) & 1 for i in range(n)]


def to_int(bits):
    return sum(b << i for i, b in enumerate(bits))


# ---------------------------------------------------------------------------
# TAP target
# ---------------------------------------------------------------------------
# State machine pins (base 1): 0 TCK, 1 TMS (JMP PIN1), 7 TDI / TDO.
# Each state waits for a TCK rise (CALL edge) and branches on TMS. Y says
# whether Capture is for the IR (0) or a DR (1). Bank 0 -> bank 1 uses
# far jumps (X); bank 1 -> bank 0 uses SET X, addr / MOV PC, X.

TARGET_BASE = 1


def target_program():
    a = P.Asm()
    TCK = 0
    a.org(0)
    a.label("tlr")
    a.call("edge")
    a.jmp("tlr", P.PIN1)                    # TMS=1: stay in Test-Logic-Reset
    a.label("rti")
    a.call("edge")
    a.jmp("seldr", P.PIN1)
    a.jmp("rti")
    a.label("seldr")
    a.call("edge")
    a(P.set_(Y, 1))                         # a DR, if we capture
    a.jmp("selir_s", P.PIN1)
    a.label("cap")                          # Capture-IR / Capture-DR
    a.call("edge")
    a(P.set_osr(0x01))                      # IR captures ...0001
    a.jmp("capx", P.NOT_Y)
    a(P.pull(blk=0))                        # DR: the next queued byte
    a.label("capx")
    a.jmp("exit1_s", P.PIN1)
    a.label("shift")                        # Shift-IR / Shift-DR
    a(P.wait(0, TCK))
    a(P.mov(PINS, OSR, P.MOV_BITREV))       # TDO (pin 7) = OSR bit 0, after TCK falls
    a(P.out(NULL, 1))
    a(P.wait(1, TCK))
    a(P.mov(X, PINS, P.MOV_BITREV))         # X bit 0 = TDI (pin 7)
    a(P.in_(X, 1))
    a(P.push(iff=1, blk=0))                 # every 8 bits in -> RX FIFO
    a(P.pull(ife=1, blk=0))                 # every 8 bits out: next byte
    a.jmp("exit1_s", P.PIN1)
    a.jmp("shift")
    a.label("selir_s")
    a.far("selir")
    a.label("exit1_s")
    a.far("exit1")
    a.label("upd")                          # Update: the rest of the bits -> RX FIFO
    a(P.push(blk=0))
    a.jmp("rti")                            # Update's transitions are RTI's
    a.label("edge")
    a(P.wait(0, TCK))
    a(P.wait(1, TCK))
    a(P.ret())

    a.org(1, 0)
    a.label("exit1")
    a.call("edge1")
    a.jmp("upd_s", P.PIN1)
    a.label("pause")
    a.call("edge1")
    a.jmp("exit2", P.PIN1)
    a.jmp("pause")
    a.label("upd_s")
    a.put(lambda asm: P.set_(X, asm.labels["upd"] % P.IMEM_DEPTH))
    a(P.mov(PC, X))
    a.org(1, 8)
    a.label("selir")
    a.call("edge1")
    a(P.set_(Y, 0))                         # an IR, if we capture
    a.jmp("tlr_s", P.PIN1)
    a.put(lambda asm: P.set_(X, asm.labels["cap"] % P.IMEM_DEPTH))
    a(P.mov(PC, X))
    a.label("tlr_s")
    a(P.mov(PC, NULL))                      # word 0 of bank 0: Test-Logic-Reset
    a.label("exit2")
    a.call("edge1")
    a.jmp("upd_s", P.PIN1)
    a.put(lambda asm: P.set_(X, asm.labels["shift"] % P.IMEM_DEPTH))
    a(P.mov(PC, X))
    a.label("edge1")
    a(P.wait(0, TCK))
    a(P.wait(1, TCK))
    a(P.ret())
    return a


def scan_rx_count(n):
    """RX bytes the target pushes for an n-bit scan."""
    return n // 8 + 1


def scan_unpack(rx, n):
    """Bits shifted into the target in one n-bit scan (first bit first)."""
    bits = []
    for b in rx[:n // 8]:
        bits += [(b >> i) & 1 for i in range(7, -1, -1)]
    rest = n % 8
    last = rx[n // 8]
    return bits + [(last >> i) & 1 for i in range(rest - 1, -1, -1)]


class Target:
    """Driver for the TAP target on one state machine of block 0 or 1 (its
    program takes the block's banks 0 and 1)."""

    def __init__(self, block=0):
        self.sm = P.block_sms(block)[0]
        self.block = block

    def setup(self, pins=True):
        if pins:
            yield P.cmd_pincfg(P.PAD_OFF)
        yield from P.load(target_program(), self.sm, base=TARGET_BASE)

    def queue_dr(self, data):
        """Bytes for the next DR scans to shift out on TDO (LSB first)."""
        yield P.cmd_select(self.sm)
        yield from P.fifo_stream(data)

    def scans(self, lengths):
        """The bits shifted in by scans of the given lengths, in order."""
        yield P.cmd_select(self.sm)
        out = []
        for n in lengths:
            rx = yield from P.fifo_stream(n_rx=scan_rx_count(n))
            out.append(scan_unpack(rx, n))
        return out
