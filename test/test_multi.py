# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""Two protocols on each chip at once, one per PIO block: low-speed USB in
block 0 (chip A host, chip B device, on uio[6:4]) and CAN in block 1 (both
chips, on the shared open-drain uio[7]). CAN frames go out, with arbitration,
while USB transactions run."""

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, Lock

import canpio as C
import pioemu as P
import usbls as U
import usbpio as UP
from host_ops import Host
from spi_host import spi_idle, spi_transfer

CLK_HZ = 50_000_000
CAN_BITRATE = 1_000_000
STUFFY = [0x00, 0xFF, 0x0F, 0xF0, 0x83, 0xE0, 0x7C, 0x1F]
# PINCFG for both: pin 0 open drain (CAN), pins 1-3 push-pull (USB); pin 0 is
# driven by SM2 (block 1), pins 1-3 by SM0 (block 0)
OWNERS = P.owner_masks({0: 2, 1: 0, 2: 0, 3: 0})


class Chip:
    """One chip's SPI port. Each driver call holds the port for its whole run
    (SELECT is sticky, so two drivers can't interleave inside one call)."""

    def __init__(self, spi):
        self.spi, self.lock = spi, Lock()

    async def run(self, gen):
        async with self.lock:
            return await UP.arun(gen, lambda t: spi_transfer(self.spi, t))


async def setup(tb):
    cocotb.start_soon(Clock(tb.clk, 1_000_000_000 // CLK_HZ, unit="ns").start())
    tb.link.value = 0
    tb.a_ui_ext.value = 0
    tb.b_ui_ext.value = 0
    tb.sda_pull.value = 0
    tb.usb_on.value = 3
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
    return Chip(a), Chip(b)


def pins():
    yield P.cmd_pincfg(*UP.PIN_SETUP)
    yield P.cmd_owner(*OWNERS)


@cocotb.test()
async def test_usb_and_can_together(dut):
    a, b = await setup(dut)
    host, dev = UP.Host(CLK_HZ, block=0), UP.Device(CLK_HZ, block=0)
    can_a, can_b = C.Can(CLK_HZ, CAN_BITRATE, block=1), C.Can(CLK_HZ, CAN_BITRATE, block=1)
    await b.run(dev.setup(pins=False))
    await b.run(can_b.setup(pins=False))
    await b.run(pins())
    await a.run(host.setup(pins=False))
    await a.run(can_a.setup(pins=False))
    await a.run(pins())
    await ClockCycles(dut.clk, 15 * CLK_HZ // CAN_BITRATE)   # CAN bus idle

    # Both chips queue a CAN frame: they start together and arbitrate (0x0AA wins)
    assert await a.run(can_a.queue(0x123, [1, 2, 3]))
    assert await b.run(can_b.queue(0x0AA, STUFFY))

    # Meanwhile, USB: SETUP stage of GET_DESCRIPTOR
    get_desc = U.setup_packet(0x80, U.GET_DESCRIPTOR, U.DESC_DEVICE << 8, 0, 8)
    res = await a.run(host.transaction(U.token(U.PID_SETUP, 0, 0), U.data(U.PID_DATA0, get_desc)))
    assert res == (UP.RES_OK, U.handshake(U.PID_ACK)), res
    pid, ep, pkt = await b.run(dev.received())
    assert pid == U.PID_SETUP and U.check(pkt) == (U.PID_DATA0, get_desc)
    await b.run(dev.accept())

    # CAN results (polling while the USB driver is idle)
    for chip, can in ((a, can_a), (b, can_b)):
        for _ in range(200):
            r = await chip.run(can.result())
            if r is not None:
                break
        assert r is True, "CAN frame ACKed"
    assert await a.run(can_a.received()) == [(0x0AA, STUFFY, False)]
    assert await b.run(can_b.received()) == [(0x123, [1, 2, 3], False)]

    # DATA stage over USB while chip B sends another CAN frame
    desc = [0x12, 0x01, 0x10, 0x01, 0x00, 0x00, 0x00, 0x08]
    await b.run(dev.arm(U.data(U.PID_DATA1, desc)))
    assert await b.run(can_b.queue(0x7F0, [0xC4, 0x4E]))
    res, reply = await a.run(host.transaction(U.token(U.PID_IN, 0, 0)))
    assert res == UP.RES_OK and U.check(reply) == (U.PID_DATA1, desc), (res, reply)
    assert await b.run(dev.in_done())
    for _ in range(200):
        r = await b.run(can_b.result())
        if r is not None:
            break
    assert r is True
    assert await a.run(can_a.received()) == [(0x7F0, [0xC4, 0x4E], False)]
