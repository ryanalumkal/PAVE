# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""Classical CAN as state machine programs (host/canpio.py) on tb_pair: the
two chips and a software CAN node (can_models.py) share a wired-AND bus (the
I2C link's SDA line, pin 0 of each chip as an open-drain pad). The chips run
the programs only: nothing in the RTL is CAN-specific."""

import os

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

import canpio as C
from can_models import CanNode, make_frame, stuff
from host_ops import Host
from spi_host import spi_idle, spi_transfer
from usbpio import arun

# CAN_CLK_MHZ / CAN_KBPS: other clock rates and bit rates (25 and 1000 is the
# fewest state machine cycles per bit, 25)
CLK_HZ = int(os.environ.get("CAN_CLK_MHZ", "100")) * 1_000_000
BITRATE = int(os.environ.get("CAN_KBPS", "1000")) * 1000
T = CLK_HZ // BITRATE       # testbench clocks per bit
LINK_NONE, LINK_I2C = 0, 1
STUFFY = [0x00, 0xFF, 0x0F, 0xF0, 0x83, 0xE0, 0x7C, 0x1F]


class Chip:
    def __init__(self, spi):
        self.spi, self.d = spi, C.Can(CLK_HZ, BITRATE)

    async def xfer(self, tx):
        return await spi_transfer(self.spi, tx)

    def __getattr__(self, name):
        method = getattr(self.d, name)

        async def call(*args, **kw):
            return await arun(method(*args, **kw), self.xfer)
        return call


async def setup(tb, link=LINK_I2C):
    cocotb.start_soon(Clock(tb.clk, 1_000_000_000 // CLK_HZ, unit="ns").start())
    tb.link.value = link
    tb.a_ui_ext.value = 0
    tb.b_ui_ext.value = 0
    tb.sda_pull.value = 0
    tb.usb_on.value = 0
    tb.usb_ext_oe.value = 0
    tb.usb_ext_dp.value = 0
    tb.usb_ext_dm.value = 0
    tb.usb_ext_pu.value = 0
    a = Host(tb.clk, tb.a_spi, tb.a_uio_out)
    b = Host(tb.clk, tb.b_spi, tb.b_uio_out)
    spi_idle(a)
    spi_idle(b)
    tb.rst_n.value = 0
    await ClockCycles(tb.clk, 5)
    tb.rst_n.value = 1
    await ClockCycles(tb.clk, 5)
    return Chip(a), Chip(b), CanNode(tb, T)


async def settle(node):
    """Let the receivers see 11 recessive bits (a free bus) after setup."""
    await node.wait_idle(bits=13)


def on_wire(rec, ident, data=(), rtr=False):
    """The frame on the wire is exactly the CAN frame, stuff bits included."""
    assert rec["crc_ok"] and rec["stuff_ok"], rec
    assert (rec["ident"], rec["data"], rec["rtr"]) == (ident, list(data), rtr), rec
    assert rec["wire"] == stuff(make_frame(ident, data, rtr)), "stuffing differs"


@cocotb.test()
async def test_can_chip_to_chip(dut):
    """A sends, B receives and ACKs; then B to A, including a remote frame and
    8 bytes that need many stuff bits. The software node checks each frame bit
    for bit (without ACKing), and no chip keeps its own frames."""
    a, b, node = await setup(dut)
    await a.setup()
    await b.setup()
    await settle(node)
    frames = [(a, b, 0x123, [1, 2, 3, 4], False),
              (b, a, 0x7FF, [], False),
              (b, a, 0x555, [], True),
              (a, b, 0x000, STUFFY, False)]
    for tx, rx, ident, data, rtr in frames:
        mon = cocotb.start_soon(node.receive(ack=False))
        assert await tx.send(ident, data, rtr) is True, "ACKed"
        on_wire(await mon, ident, data, rtr)
        assert await rx.received() == [(ident, data, rtr)]
        assert await tx.received() == [], "own frame not kept"


@cocotb.test()
async def test_can_node_to_chip(dut):
    """Frames from the software node: the chip ACKs and keeps the good ones,
    and drops (without an ACK) one with a bad CRC or a stuffing error."""
    _, b, node = await setup(dut)
    await b.setup()
    await settle(node)
    for ident, data in ((0x10A, [0xDE, 0xAD]), (0x3C5, STUFFY), (0x001, [])):
        assert await node.send(make_frame(ident, data)) is True
        assert await b.received() == [(ident, data, False)]
    bad = make_frame(0x222, [9, 9])
    bad[-3] ^= 1                                   # CRC error
    assert await node.send(bad) is False, "no ACK for a bad CRC"
    wire = stuff(make_frame(0x0F0, [0x00]))
    for i in range(1, len(wire) - 5):              # a stuff bit that isn't one
        if wire[i:i + 5] == [wire[i]] * 5:
            wire[i + 5] = wire[i]
            break
    assert await node.send(wire, raw=True) in (False, "lost"), "no ACK for a stuff error"
    assert await b.received() == []
    # still in step for the next good frame
    assert await node.send(make_frame(0x111, [7])) is True
    assert await b.received() == [(0x111, [7], False)]


@cocotb.test()
async def test_can_no_ack(dut):
    """Alone on the bus, a frame goes out once and reports no ACK."""
    a, _, node = await setup(dut)
    await a.setup()
    await settle(node)
    mon = cocotb.start_soon(node.receive(ack=False))
    assert await a.send(0x321, [5]) is False
    on_wire(await mon, 0x321, [5])


@cocotb.test()
async def test_can_arbitration(dut):
    """Both chips queue a frame while the software node's frame is on the bus,
    so the chips start together when it ends: the lower ID (B)
    wins bit by bit, A backs off and sends again once the bus is free."""
    a, b, node = await setup(dut)
    await a.setup()
    await b.setup()
    await settle(node)
    busy = cocotb.start_soon(node.send(make_frame(0x400, STUFFY)))
    await ClockCycles(dut.clk, 10 * T)             # the node's frame has begun
    assert await a.queue(0x245, [0xA]) and await b.queue(0x244, [0xB])
    assert await busy is True
    first = await node.receive(ack=False)
    second = await node.receive(ack=False)
    on_wire(first, 0x244, [0xB])
    on_wire(second, 0x245, [0xA])
    assert await a.result() is True and await b.result() is True
    assert await a.received() == [(0x400, STUFFY, False), (0x244, [0xB], False)]
    assert await b.received() == [(0x400, STUFFY, False), (0x245, [0xA], False)]


@cocotb.test()
async def test_can_transceiver_pins(dut):
    """pad=False: TXD on uo_out[0] and RXD on ui_in[0], with a transceiver
    model (the bus is the AND of both TXDs, one cycle late)."""
    a, b, _ = await setup(dut, LINK_NONE)

    async def transceiver():
        while True:
            await RisingEdge(dut.clk)
            bus = int(dut.a_uo_out.value) & int(dut.b_uo_out.value) & 1
            dut.a_ui_ext.value = bus
            dut.b_ui_ext.value = bus
    cocotb.start_soon(transceiver())
    await a.setup(pad=False)
    await b.setup(pad=False)
    await ClockCycles(dut.clk, 15 * T)
    assert await a.send(0x6A5, STUFFY) is True
    assert await b.received() == [(0x6A5, STUFFY, False)]
    assert await b.send(0x00F, [1, 2]) is True
    assert await a.received() == [(0x00F, [1, 2], False)]
