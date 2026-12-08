# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""Cycle-level software peers for the UART-format, JTAG, SWD, PS/2 and
Manchester (Ethernet) tests. Like bus_models.py: each model samples once per
clock on the falling edge and drives its pins at the same moment, signals are
getter/setter callables, and each model records what it saw in .errors."""

from cocotb.triggers import FallingEdge, Timer

import pioemu as P

BIT = 10


async def cycles(clk, n):
    for _ in range(n):
        await FallingEdge(clk)


# ---------------------------------------------------------------------------
# UART, any frame format
# ---------------------------------------------------------------------------


class UartFmtMonitor:
    """Decodes frames of format fmt ("7N2") from a line, checking every edge is
    on the BIT grid, the parity bit and every stop bit."""

    def __init__(self, clk, line, fmt):
        self.clk, self.line = clk, line
        self.data, self.parity, self.stop = P.uart_format(fmt)
        self.n = self.data + (self.parity != "N")
        self.chars, self.errors = [], []

    async def run(self):
        prev, start, cyc, bits = 1, None, 0, []
        stop_cycles = round(self.stop * BIT)
        end = (1 + self.n) * BIT + stop_cycles  # a frame, start to end of stop
        while True:
            await FallingEdge(self.clk)
            cyc += 1
            v = self.line()
            if start is None:
                if v == 0 and prev == 1:
                    start, bits = cyc, []
            else:
                t = cyc - start
                if v != prev and t % BIT and t < (1 + self.n) * BIT:
                    self.errors.append(f"edge {t} cycles into a frame")
                if t == BIT // 2 and v:
                    self.errors.append("start bit not low")
                elif t % BIT == BIT // 2 and 1 <= t // BIT <= self.n:
                    bits.append(v)
                elif t > (1 + self.n) * BIT and v == 0:
                    self.errors.append(f"stop bit low {t - (1 + self.n) * BIT} cycles into it")
                if t == end - 1:
                    value = sum(b << i for i, b in enumerate(bits[:self.data]))
                    if self.parity != "N" and bits[self.data] != P._uart_parity(value, self.data, self.parity):
                        self.errors.append(f"bad parity on {value:#x}")
                    self.chars.append(value)
                    start = None
                    v = 1  # a start bit may follow at once
            prev = v


async def uart_fmt_send(clk, set_line, chars, fmt, gap=0, bad_parity=(), bad_stop=()):
    """Drive frames of format fmt; indexes in bad_parity / bad_stop get a
    wrong parity bit / a 0 first stop bit."""
    data, parity, stop = P.uart_format(fmt)
    for k, c in enumerate(chars):
        bits = [(c >> i) & 1 for i in range(data)]
        if parity != "N":
            bits.append(P._uart_parity(c, data, parity) ^ (k in bad_parity))
        for b in [0] + bits:
            set_line(b)
            await cycles(clk, BIT)
        set_line(0 if k in bad_stop else 1)
        await cycles(clk, BIT)
        set_line(1)
        await cycles(clk, round((stop - 1) * BIT) + gap * BIT)


# ---------------------------------------------------------------------------
# JTAG TAP
# ---------------------------------------------------------------------------

TLR, RTI, SELDR, CAPDR, SHDR, EX1DR, PDR, EX2DR, UPDR, SELIR, CAPIR, SHIR, EX1IR, PIR, EX2IR, UPIR = range(16)
NEXT = {  # state: (TMS=0, TMS=1)
    TLR: (RTI, TLR), RTI: (RTI, SELDR), SELDR: (CAPDR, SELIR), CAPDR: (SHDR, EX1DR),
    SHDR: (SHDR, EX1DR), EX1DR: (PDR, UPDR), PDR: (PDR, EX2DR), EX2DR: (SHDR, UPDR),
    UPDR: (RTI, SELDR), SELIR: (CAPIR, TLR), CAPIR: (SHIR, EX1IR), SHIR: (SHIR, EX1IR),
    EX1IR: (PIR, UPIR), PIR: (PIR, EX2IR), EX2IR: (SHIR, UPIR), UPIR: (RTI, SELDR),
}
IR_IDCODE, IR_USER, IR_BYPASS = 0b0001, 0b0010, 0b1111


class TapModel:
    """A TAP with a 4-bit IR (IDCODE 0001 after reset, USER 0010: a 16-bit
    read/write register, BYPASS 1111, anything else BYPASS too). pins()
    returns (tck, tms, tdi). Checks TMS/TDI are stable while TCK is high."""

    def __init__(self, clk, pins, set_tdo, idcode=0x4BA00477):
        self.clk, self.pins, self.set_tdo = clk, pins, set_tdo
        self.idcode = idcode
        self.state, self.ir, self.user = TLR, IR_IDCODE, 0
        self.shift, self.nshift = 0, 0
        self.irs, self.drs = [], []  # (instruction or IR value, bits shifted in) per update
        self.states, self.errors = [], []
        self.tck_high, self.tck_low = [], []  # cycles TCK spent high / low each time

    def _dr_len(self):
        return {IR_IDCODE: 32, IR_USER: 16}.get(self.ir, 1)

    async def run(self):
        prev = (0, 0, 0)
        last_edge, cyc = None, 0
        while True:
            await FallingEdge(self.clk)
            cyc += 1
            tck, tms, tdi = self.pins()
            if tck and prev[0] and (tms, tdi) != prev[1:]:
                self.errors.append("TMS/TDI changed while TCK was high")
            if tck != prev[0]:
                if last_edge is not None:
                    (self.tck_low if tck else self.tck_high).append(cyc - last_edge)
                last_edge = cyc
            if tck and not prev[0]:  # rising edge
                s = self.state
                if s == CAPIR:
                    self.shift, self.nshift = 0b0001, 0
                elif s == CAPDR:
                    self.shift = {IR_IDCODE: self.idcode, IR_USER: self.user}.get(self.ir, 0)
                    self.nshift = 0
                elif s in (SHIR, SHDR):
                    n = 4 if s == SHIR else self._dr_len()
                    self.shift = (self.shift >> 1) | (tdi << (n - 1))
                    self.nshift += 1
                self.state = NEXT[s][tms]
                if s in (EX1IR, EX2IR) and tms:  # Update-IR
                    self.ir = self.shift & 0xF
                    self.irs.append(self.ir)
                if s in (EX1DR, EX2DR) and tms:
                    if self.ir == IR_USER:
                        self.user = self.shift & 0xFFFF
                    self.drs.append((self.ir, self.nshift, self.shift))
                if self.state == TLR:
                    self.ir = IR_IDCODE
                self.states.append(self.state)
            elif not tck and prev[0]:  # falling edge: TDO
                if self.state in (SHIR, SHDR):
                    self.set_tdo(self.shift & 1)
            prev = (tck, tms, tdi)


# ---------------------------------------------------------------------------
# SWD target
# ---------------------------------------------------------------------------


class SwdTargetModel:
    """SWD target: DP IDCODE (read 0x0), CTRL/STAT (0x4), SELECT (write
    0x8), RDBUFF (read 0xC); AP registers in a dict, AP reads posted (each
    returns the previous AP read's value; RDBUFF the last). acks: a list of
    ACKs to answer the next requests with (default OK). Detects line resets
    (50+ ones) and checks request and write-data parity, and that the host
    only changes SWDIO while SWCLK is low."""

    def __init__(self, clk, swclk, swdio, pull, idcode=0x2BA01477):
        self.clk, self.swclk, self.swdio, self.pull = clk, swclk, swdio, pull
        self.idcode, self.ctrl, self.select = idcode, 0, 0
        self.ap = {}
        self.posted = 0
        self.acks = []
        self.log, self.errors = [], []
        self.resets = 0

    def _drive(self, bit):
        self.pull(not bit)

    def _read(self, apndp, addr):
        if apndp:
            v, self.posted = self.posted, self.ap.get((self.select >> 4 & 0xF, addr), 0)
            return v
        return {0x0: self.idcode, 0x4: self.ctrl, 0xC: self.posted}.get(addr, 0)

    def _write(self, apndp, addr, v):
        if apndp:
            self.ap[(self.select >> 4 & 0xF, addr)] = v
        elif addr == 0x4:
            self.ctrl = v
        elif addr == 0x8:
            self.select = v

    async def _rise(self):
        """Wait for a rising edge of SWCLK; returns SWDIO there. While SWCLK
        stays high, SWDIO must not change unless this target is driving it."""
        prev, held = self.swclk(), None
        while True:
            await FallingEdge(self.clk)
            c, d = self.swclk(), self.swdio()
            if c and not prev:
                return d
            if c and prev and not self._driving:
                if held is not None and d != held:
                    self.errors.append("SWDIO changed while SWCLK was high")
                held = d
            prev = c

    async def run(self):
        self._driving = False
        ones = 0

        def count(b):
            nonlocal ones
            ones = ones + 1 if b else 0
            if ones == 50:
                self.resets += 1

        while True:
            b = await self._rise()
            count(b)
            if not b:
                continue
            # start bit: 7 more
            bits = [1]
            for _ in range(7):
                bits.append(await self._rise())
                count(bits[-1])
            apndp, rnw, a2, a3, par, stop, park = bits[1:]
            if stop != 0 or park != 1:
                continue  # not a request (line reset, idle): keep looking
            if (apndp + rnw + a2 + a3) & 1 != par:
                self.errors.append(f"request parity: {bits}")
                continue
            addr = (a2 | a3 << 1) << 2
            ack = self.acks.pop(0) if self.acks else 1
            # turnaround, then ACK after the next rise
            await self._rise()
            self._driving = True
            for i in range(3):
                self._drive((ack >> i) & 1)
                await self._rise()
            if ack != 1:
                self._drive(1)
                self._driving = False
                await self._rise()  # turnaround: the host takes the line back
                self.log.append(("ack", ack, apndp, rnw, addr))
                continue
            if rnw:
                v = self._read(apndp, addr)
                for i in range(32):
                    self._drive((v >> i) & 1)
                    await self._rise()
                self._drive(bin(v).count("1") & 1)
                await self._rise()
                self._drive(1)
                self._driving = False
                await self._rise()  # turnaround
                self.log.append(("read", apndp, addr, v))
            else:
                self._drive(1)
                self._driving = False
                await self._rise()  # turnaround
                v = 0
                for i in range(32):
                    v |= (await self._rise()) << i
                p = await self._rise()
                if p != bin(v).count("1") & 1:
                    self.errors.append(f"write data parity: {v:#x}")
                self._write(apndp, addr, v)
                self.log.append(("write", apndp, addr, v))


# ---------------------------------------------------------------------------
# PS/2
# ---------------------------------------------------------------------------


def _frame_bits(byte):
    return [(byte >> i) & 1 for i in range(8)] + [1 - (bin(byte).count("1") & 1), 1]


class Ps2HostModel:
    """A PS/2 host for the chip's device program. clk_line() / data_line()
    read the lines; inhibit(low) / pull_data(low) drive them (open drain).
    Decodes every device frame, checking start, parity and stop bits, and
    the clock (5 cycles low, 10 per bit); send() runs a host-to-device
    transfer and returns whether the device ACKed."""

    def __init__(self, clk, clk_line, data_line, inhibit, pull_data):
        self.clk, self.clk_line, self.data_line = clk, clk_line, data_line
        self.inhibit, self.pull_data = inhibit, pull_data
        self.frames, self.errors = [], []
        self.sending = False

    async def run(self):
        prev, bits, last_fall, cyc, low_start = 1, [], None, 0, None
        while True:
            await FallingEdge(self.clk)
            cyc += 1
            c = self.clk_line()
            if self.sending:
                prev = c
                bits, last_fall = [], None
                continue
            if not c and prev:  # falling edge: read DATA
                if bits and cyc - last_fall != BIT:
                    self.errors.append(f"device clock period {cyc - last_fall}")
                last_fall, low_start = cyc, cyc
                bits.append(self.data_line())
                if len(bits) == 11:
                    start, data, par, stop = bits[0], bits[1:9], bits[9], bits[10]
                    byte = sum(b << i for i, b in enumerate(data))
                    if start != 0 or stop != 1 or par != 1 - (sum(data) & 1):
                        self.errors.append(f"bad frame {bits}")
                    self.frames.append(byte)
                    bits = []
            elif c and not prev and low_start is not None and cyc - low_start != BIT // 2:
                self.errors.append(f"device clock low for {cyc - low_start}")
            prev = c

    async def send(self, byte):
        self.sending = True
        self.inhibit(True)
        await cycles(self.clk, 3 * BIT)
        self.pull_data(True)          # request to send
        await cycles(self.clk, BIT)
        self.inhibit(False)
        bits = _frame_bits(byte)
        prev = 1
        k = 0
        acked = None
        while acked is None:
            await FallingEdge(self.clk)
            c = self.clk_line()
            if not c and prev:
                if k < 10:
                    self.pull_data(not bits[k])
                    k += 1
                else:
                    acked = self.data_line() == 0   # 11th clock: the ACK
            prev = c
        while not self.clk_line():
            await FallingEdge(self.clk)
        await cycles(self.clk, 3)
        if self.data_line() != 1:
            self.errors.append("device didn't release DATA after its ACK")
        self.sending = False
        return acked


class Ps2DeviceModel:
    """A PS/2 device for the chip's host program. clk_line() / data_line()
    read the lines (the host's inhibit included); drive_clk(low) /
    pull_data(low) drive them. send() sends a frame; run() watches for the
    host's request to send and receives it (self.received), ACKing it."""

    def __init__(self, clk, clk_line, data_line, drive_clk, pull_data, half=8):
        self.clk, self.clk_line, self.data_line = clk, clk_line, data_line
        self.drive_clk, self.pull_data = drive_clk, pull_data
        self.half = half
        self.received, self.errors = [], []
        self.busy = False

    async def send(self, byte, bits=None):
        while self.busy:
            await FallingEdge(self.clk)
        self.busy = True
        for b in bits or ([0] + _frame_bits(byte)):
            self.pull_data(not b)
            await cycles(self.clk, self.half // 2)
            self.drive_clk(True)
            await cycles(self.clk, self.half)
            self.drive_clk(False)
            await cycles(self.clk, self.half - self.half // 2)
        self.pull_data(False)
        await cycles(self.clk, 2 * self.half)
        self.busy = False

    async def run(self):
        while True:
            await FallingEdge(self.clk)
            if self.busy:
                continue
            if self.clk_line() and not self.data_line():  # request to send
                self.busy = True
                await cycles(self.clk, self.half)
                bits = []
                for _ in range(10):
                    self.drive_clk(True)
                    await cycles(self.clk, self.half)
                    self.drive_clk(False)
                    await cycles(self.clk, self.half // 2)
                    bits.append(self.data_line())       # read while CLK is high
                    await cycles(self.clk, self.half - self.half // 2)
                byte = sum(b << i for i, b in enumerate(bits[:8]))
                if bits[8] != 1 - (sum(bits[:8]) & 1) or bits[9] != 1:
                    self.errors.append(f"bad host frame {bits}")
                self.pull_data(True)                     # ACK
                await cycles(self.clk, 2)
                self.drive_clk(True)
                await cycles(self.clk, self.half)
                self.drive_clk(False)
                self.pull_data(False)
                self.received.append(byte)
                await cycles(self.clk, 2 * self.half)
                self.busy = False


# ---------------------------------------------------------------------------
# Manchester / Ethernet
# ---------------------------------------------------------------------------


class ManchesterMonitor:
    """Decodes Manchester frames from a line that idles low, checking each
    mid-bit transition is exactly cpb cycles after the last (h1 cycles after
    the bit starts) and that the frame ends high for at least 2 bits.
    .frames: [(bytes after the SFD, fcs_ok, preamble_ok)]."""

    def __init__(self, clk, line, h1, h2):
        self.clk, self.line, self.h1, self.cpb = clk, line, h1, h1 + h2
        self.frames, self.errors = [], []

    async def run(self):
        while self.line():  # pins reset high: wait for the line to idle low
            await FallingEdge(self.clk)
        while True:
            await FallingEdge(self.clk)
            if not self.line():
                continue
            # first rise: the middle of bit 0. Record the line until it has
            # been flat for 2 bits.
            wave, flat = [1], 0
            while flat < 2 * self.cpb:
                await FallingEdge(self.clk)
                v = self.line()
                flat = flat + 1 if v == wave[-1] else 0
                wave.append(v)
            bits = []
            k = 0
            while (k + 1) * self.cpb < len(wave):
                t = k * self.cpb  # the middle of bit k
                before, after = wave[t - 1] if t else 0, wave[t]
                if before == after:
                    break  # no transition: end of frame
                bits.append(after)
                # the only other transition allowed is at the bit boundary
                for u in range(t + 1, min(t + self.cpb, len(wave))):
                    if wave[u] != wave[u - 1] and u != t + self.cpb - self.h1:
                        self.errors.append(f"transition {u - t} cycles after the middle of bit {k}")
                k += 1
            end = (k - 1) * self.cpb + self.cpb - self.h1  # end of the last bit
            if not all(wave[end:end + 2 * self.cpb]):
                self.errors.append("frame doesn't end high for 2 bits")
            data = P.pack_lsb(bits)
            pre_ok = data[:8] == [0x55] * 7 + [0xD5] and len(bits) % 8 == 0
            body = data[8:]
            fcs_ok = len(body) >= 4 and _crc_ok(body)
            self.frames.append((body, fcs_ok, pre_ok))
            while self.line():
                await FallingEdge(self.clk)


def _crc_ok(body):
    import ethpio
    return ethpio.crc32(body[:-4]) == sum(b << (8 * i) for i, b in enumerate(body[-4:]))


async def manchester_send(set_line, wire_bytes, bit_ns, end_bits=3):
    """Drive Manchester bytes (LSB first) with bit_ns per bit (fractions of a
    cycle allowed: a sender whose clock is off), then the end-of-frame high
    and idle low."""
    half = int(bit_ns * 500)  # ps
    for b in P.bits_lsb(wire_bytes):
        set_line(1 - b)
        await Timer(half, unit="ps")
        set_line(b)
        await Timer(half, unit="ps")
    set_line(1)
    await Timer(int(end_bits * bit_ns * 1000), unit="ps")
    set_line(0)
