# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""Cycle-level software peers and protocol checkers for the protocol tests.

Every model samples the bus once per clock, on the falling edge (outputs have
settled after the rising edge), and drives its own pins at the same moment, so
the chip sees the change on its next rising edge.

Signals are passed as getter/setter callables so a model can sit on a chip's
pins directly or watch a wire between two chips.
"""

from cocotb.triggers import FallingEdge

BIT = 10  # clk cycles per protocol bit


def bit_of(handle, n):
    return (int(handle.value) >> n) & 1


def set_bit(handle, n, value):
    current = int(handle.value)
    handle.value = (current & ~(1 << n)) | ((value & 1) << n)


# ---------------------------------------------------------------------------
# UART 8N1
# ---------------------------------------------------------------------------


class UartMonitor:
    """Decodes 8N1 frames from a line and checks every edge is on the bit grid."""

    def __init__(self, clk, line):
        self.clk, self.line = clk, line
        self.bytes, self.errors = [], []

    async def run(self):
        prev, idle, start, byte, cyc = 1, 0, None, 0, 0
        while True:
            await FallingEdge(self.clk)
            cyc += 1
            v = self.line()
            if start is None:
                if v == 0 and prev == 1 and idle >= BIT:
                    start, byte = cyc, 0
                idle = idle + 1 if v else 0
            else:
                t = cyc - start
                if v != prev and t % BIT:
                    self.errors.append(f"edge {t} cycles into a frame, not on the {BIT}-cycle grid")
                if t == BIT // 2 and v != 0:
                    self.errors.append("start bit not low in its middle")
                elif t % BIT == BIT // 2 and 1 <= t // BIT <= 8:
                    byte |= v << (t // BIT - 1)
                elif t == 9 * BIT + BIT // 2:
                    if v != 1:
                        self.errors.append(f"framing error on byte {byte:#04x}")
                    self.bytes.append(byte)
                    start, idle = None, BIT  # back-to-back start bit is allowed next
            prev = v


async def uart_send(clk, set_line, data, gap=0):
    """Drive 8N1 frames, LSB first, one bit per BIT cycles."""
    for byte in data:
        bits = [0] + [(byte >> i) & 1 for i in range(8)] + [1] * (1 + gap)
        for b in bits:
            set_line(b)
            for _ in range(BIT):
                await FallingEdge(clk)


# ---------------------------------------------------------------------------
# SPI mode 0, MSB first
# ---------------------------------------------------------------------------


class SpiTargetModel:
    """SPI mode 0 target: samples MOSI on SCK rise, shifts MISO on SCK fall.

    pins() returns (cs_n, sck, mosi). Records each frame's MOSI bytes and checks
    that SCK rises 10 cycles apart within a byte and that MOSI is stable while
    SCK is high.
    """

    def __init__(self, clk, pins, set_miso, replies=()):
        self.clk, self.pins, self.set_miso = clk, pins, set_miso
        self.replies = list(replies)
        self.frames, self.errors = [], []

    def _next_reply(self):
        return self.replies.pop(0) if self.replies else 0x00

    async def run(self):
        prev_cs, prev_sck, prev_mosi = 1, 0, 0
        frame, tx, rx, nbits, last_rise, cyc = None, 0, 0, 0, None, 0
        while True:
            await FallingEdge(self.clk)
            cyc += 1
            cs, sck, mosi = self.pins()
            if cs:
                if frame is not None:
                    if nbits % 8:
                        self.errors.append(f"CS_N rose after {nbits} bits, not a whole byte")
                    if nbits:  # (CS_N is also low from reset until the controller's first SET)
                        self.frames.append(frame)
                    if nbits % 8 == 0:  # the reply loaded for a next byte was never sent
                        self.replies.insert(0, tx)
                frame = None
            elif frame is None:  # CS_N fell: present the first reply's MSB
                frame, tx, rx, nbits, last_rise = [], self._next_reply(), 0, 0, None
                self.set_miso((tx >> 7) & 1)
            else:
                if sck and not prev_sck:
                    if last_rise is not None and nbits % 8 and cyc - last_rise != BIT:
                        self.errors.append(f"SCK period {cyc - last_rise} cycles inside a byte")
                    last_rise = cyc
                    rx = (rx << 1) | mosi
                    nbits += 1
                    if nbits % 8 == 0:
                        frame.append(rx & 0xFF)
                        rx, tx = 0, self._next_reply()
                elif sck and prev_sck and mosi != prev_mosi:
                    self.errors.append("MOSI changed while SCK was high")
                elif not sck and prev_sck:
                    self.set_miso((tx >> (7 - nbits % 8)) & 1)
            prev_cs, prev_sck, prev_mosi = cs, sck, mosi


async def spi_controller_transfer(clk, set_pins, get_miso, data, byte_gap=BIT):
    """SPI mode 0 controller: SCK 5 cycles low / 5 high. set_pins(cs_n, sck, mosi)."""

    async def cycles(n):
        for _ in range(n):
            await FallingEdge(clk)

    received = []
    set_pins(1, 0, 0)
    await cycles(BIT)
    set_pins(0, 0, 0)
    await cycles(BIT)
    for byte in data:
        rx = 0
        for i in range(7, -1, -1):
            bit = (byte >> i) & 1
            set_pins(0, 0, bit)
            await cycles(BIT // 2)
            rx = (rx << 1) | get_miso()  # sampled as SCK rises
            set_pins(0, 1, bit)
            await cycles(BIT // 2)
        set_pins(0, 0, bit)
        await cycles(byte_gap - BIT // 2 if byte_gap > BIT // 2 else 0)
        received.append(rx)
    await cycles(BIT // 2)
    set_pins(1, 0, 0)
    await cycles(BIT)
    return received


# ---------------------------------------------------------------------------
# I2C
# ---------------------------------------------------------------------------


class I2cTargetModel:
    """I2C target with a 7-bit address, plus a bus checker.

    Writes addressed to it are recorded per transaction; reads are answered
    from read_data. With address=None it never drives SDA and just decodes
    every transaction (passive monitor).

    scl() and sda() read the bus; pull(True) pulls SDA low.
    """

    def __init__(self, clk, scl, sda, pull=None, address=None, read_data=()):
        self.clk, self.scl, self.sda = clk, scl, sda
        self.pull = pull or (lambda low: None)
        self.address = address
        self.read_data = list(read_data)
        self.transactions = []  # list of lists of (byte, acked) as seen on the bus
        self.writes = []        # data bytes written to this target, per transaction
        self.errors = []
        self.scl_periods = []   # cycles between SCL rises inside each byte

    def _drive(self, low):
        if self.address is not None:
            self.pull(low)

    async def run(self):
        prev_scl, prev_sda = 1, 1
        active, k, byte, frames, mode, tx = False, 0, 0, [], "addr", 0
        writes, last_rise, cyc = [], None, 0
        while True:
            await FallingEdge(self.clk)
            cyc += 1
            scl, sda = self.scl(), self.sda()

            if scl and prev_scl and sda != prev_sda:
                if not sda:  # START (or repeated START)
                    if active:
                        self.errors.append("repeated START (not expected from these programs)")
                    active, k, byte, frames, mode, writes, last_rise = True, 0, 0, [], "addr", [], None
                else:  # STOP
                    if active:
                        if k not in (0, 1):
                            self.errors.append(f"STOP after {k} bits of a byte")
                        self.transactions.append(frames)
                        if mode == "rx":
                            self.writes.append(writes)
                    active = False
                    self._drive(False)
                prev_scl, prev_sda = scl, sda
                continue

            if active and scl and not prev_scl:  # SCL rise: sample
                if last_rise is not None and 0 < k:
                    self.scl_periods.append(cyc - last_rise)
                last_rise = cyc
                if k < 8:
                    byte = (byte << 1) | sda
                else:
                    frames.append((byte & 0xFF, sda == 0))
                    if mode == "tx":
                        mode = "tx" if sda == 0 else "done"  # controller ACK/NACK
                    elif mode == "rx" and len(frames) > 1:  # frames[0] is the address
                        writes.append(byte & 0xFF)
                    byte = 0
                k += 1

            elif active and not scl and prev_scl:  # SCL fall: drive the next bit
                if k == 8:  # 8 data bits done: ACK slot
                    if mode == "addr":
                        addr, rw = (byte >> 1) & 0x7F, byte & 1
                        match = self.address is not None and addr == self.address
                        mode = ("tx" if rw else "rx") if match else "ignore"
                        self._drive(match)
                    elif mode == "rx":
                        self._drive(True)
                    else:
                        self._drive(False)  # tx: the controller ACKs
                elif k == 9:  # ACK slot done
                    k = 0
                    if mode == "tx":
                        tx = self.read_data.pop(0) if self.read_data else 0xFF
                        self._drive(not ((tx >> 7) & 1))
                    else:
                        self._drive(False)
                elif mode == "tx" and 0 < k < 8:
                    self._drive(not ((tx >> (7 - k)) & 1))

            prev_scl, prev_sda = scl, sda


async def i2c_controller_transaction(clk, set_scl, pull_sda, get_sda, writes, stop=True):
    """Bit-banged I2C write: START, bytes (sampling each ACK), STOP.
    SCL 5 cycles low / 5 high. Returns the ACK flags.

    With stop=False the bus is left with SCL low and SDA released, so the next
    call's START is a repeated START."""

    async def cycles(n):
        for _ in range(n):
            await FallingEdge(clk)

    acks = []
    set_scl(1)
    pull_sda(False)
    await cycles(BIT)
    pull_sda(True)  # START
    await cycles(BIT // 2)
    set_scl(0)
    for byte in writes:
        for i in range(7, -1, -1):
            await cycles(1)
            pull_sda(not ((byte >> i) & 1))
            await cycles(BIT // 2 - 1)
            set_scl(1)
            await cycles(BIT // 2)
            set_scl(0)
        await cycles(1)
        pull_sda(False)  # release for the ACK
        await cycles(BIT // 2 - 1)
        set_scl(1)
        await cycles(BIT // 2 - 2)
        acks.append(get_sda() == 0)
        await cycles(2)
        set_scl(0)
    await cycles(1)
    if not stop:
        pull_sda(False)
        await cycles(BIT // 2 - 1)
        return acks
    pull_sda(True)
    await cycles(BIT // 2 - 1)
    set_scl(1)
    await cycles(BIT // 2)
    pull_sda(False)  # STOP
    await cycles(BIT)
    return acks
