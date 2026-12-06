# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""A software CAN node on tb_pair's wired-AND SDA line (sda_pull drives it
dominant, sda reads it). Written from the CAN 2.0A frame format, not from
host/canpio.py: it does its own stuffing, CRC and parsing, so a mistake in
the programs' driver isn't mirrored here."""

import cocotb
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge


def crc15_check(bits):
    """Polynomial division of SOF..CRC by x^15 + x^14 + x^10 + x^8 + x^7 + x^4 + x^3 + 1: 0 if intact."""
    poly = 0xC599  # 16 bits including x^15
    reg = 0
    for b in bits:
        reg = (reg << 1) | b
        if reg & 0x8000:
            reg ^= poly
    return reg & 0x7FFF


def crc15_bits(bits):
    """The 15 CRC bits for SOF..data (remainder of bits * x^15)."""
    rem = crc15_check(bits + [0] * 15)
    return [(rem >> (14 - i)) & 1 for i in range(15)]


def make_frame(ident, data=(), rtr=False):
    data = [] if rtr else list(data)
    bits = [0]
    bits += [int(c) for c in format(ident, "011b")]
    bits += [int(rtr), 0, 0]
    bits += [int(c) for c in format(len(data), "04b")]
    for d in data:
        bits += [int(c) for c in format(d, "08b")]
    return bits + crc15_bits(bits)


def stuff(bits):
    out, run, last = [], 0, None
    for b in bits:
        out.append(b)
        run = run + 1 if b == last else 1
        last = b
        if run == 5:
            out.append(1 - b)
            last, run = 1 - b, 1
    return out


class CanNode:
    def __init__(self, tb, bit_cycles):
        self.tb, self.T = tb, bit_cycles
        self.tb.sda_pull.value = 0

    def bus(self):
        return 0 if str(self.tb.sda.value) == "0" else 1

    async def cycles(self, n):
        await ClockCycles(self.tb.clk, n)

    async def wait_idle(self, bits=11, timeout_bits=5000):
        """Until the bus has been recessive for `bits` bit times."""
        run = 0
        for _ in range(timeout_bits * self.T):
            await RisingEdge(self.tb.clk)
            await ReadOnly()
            run = run + 1 if self.bus() else 0
            if run >= bits * self.T:
                return
        raise TimeoutError("bus never idle")

    async def send(self, bits, raw=False):
        """Send a frame (SOF..CRC, unstuffed; raw: already as on the wire).
        Returns 'lost' if arbitration was lost, else whether it was ACKed."""
        wire = bits if raw else stuff(bits)
        half = self.T // 2
        await self.wait_idle()
        await RisingEdge(self.tb.clk)
        for b in wire:
            self.tb.sda_pull.value = 1 - b
            await self.cycles(half)
            await ReadOnly()
            seen = self.bus()
            await RisingEdge(self.tb.clk)
            if seen != b:
                self.tb.sda_pull.value = 0
                return "lost"
            await self.cycles(self.T - half - 1)
        self.tb.sda_pull.value = 0
        await self.cycles(self.T + half)              # delimiter, half the ACK slot
        await ReadOnly()
        acked = self.bus() == 0
        await RisingEdge(self.tb.clk)
        await self.cycles(self.T - half + 8 * self.T)  # ACK delimiter, EOF
        return acked

    async def receive(self, ack=True, timeout_bits=20000):
        """The next frame on the bus: dict with ident, data, rtr, crc_ok,
        stuff_ok and wire (bits as sent, SOF to the end of the CRC). ACKs it if
        intact and `ack`."""
        for _ in range(timeout_bits * self.T):
            await RisingEdge(self.tb.clk)
            await ReadOnly()
            if self.bus() == 0:
                break
        else:
            raise TimeoutError("no frame")
        half = self.T // 2
        # sample mid-bit, re-aligning on every edge
        last, t = 0, half
        wire, bits, run, prev, stuff_ok = [], [], 0, None, True

        async def sample():
            nonlocal last, t
            while True:
                await RisingEdge(self.tb.clk)
                await ReadOnly()
                v = self.bus()
                if v != last:
                    last, t = v, half
                t -= 1
                if t == 0:
                    t = self.T
                    return v

        t = self.T + half                     # SOF is the edge itself; next, mid bit 1
        need = None
        v = 0
        while need is None or len(bits) < need:
            if wire:
                v = await sample()
            wire.append(v)
            if run == 5:                      # a stuff bit
                if v == prev:
                    stuff_ok = False
                prev, run = v, 1
                continue
            run = run + 1 if v == prev else 1
            prev = v
            bits.append(v)
            if len(bits) == 19:
                rtr, dlc = bits[12], int("".join(map(str, bits[15:19])), 2)
                need = 19 + (0 if rtr else 8 * min(dlc, 8)) + 15
        if run == 5:                          # a stuff bit after the CRC
            v = await sample()
            wire.append(v)
            stuff_ok = stuff_ok and v != prev
        await sample()                        # CRC delimiter (mid-bit)
        crc_ok = crc15_check(bits) == 0 and stuff_ok
        # through the ACK slot, ACK delimiter and EOF (9 bits from the delimiter's end)
        if ack and crc_ok:
            await self.cycles(half - 1)
            self.tb.sda_pull.value = 1
            await self.cycles(self.T)
            self.tb.sda_pull.value = 0
            await self.cycles(8 * self.T + 1)
        else:
            await self.cycles(half + 9 * self.T)
        ident = int("".join(map(str, bits[1:12])), 2)
        rtr = bool(bits[12])
        dlc = int("".join(map(str, bits[15:19])), 2)
        n = 0 if rtr else min(dlc, 8)
        data = [int("".join(map(str, bits[19 + 8 * i:27 + 8 * i])), 2) for i in range(n)]
        return dict(ident=ident, data=data, rtr=rtr, dlc=dlc, crc_ok=crc_ok,
                    stuff_ok=stuff_ok, wire=wire)
