# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""Low-speed USB as state machine programs (host/usbpio.py) on tb_pair: chip A
as host and chip B as device, each against line-level software models, then
against each other.

Port-level only (SPI host port and the USB bus), so it also runs gate level.
"""

import os

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, Edge, ReadOnly, Timer
from cocotb.utils import get_sim_time

import usbls as U
import usbpio as UP
from host_ops import Host
from spi_host import spi_idle, spi_transfer
from usb_models import UsbLine

# USB_CLK_MHZ=25 runs the chips at the DE1-SoC rig's fastest state machine clock
CLK_HZ = int(os.environ.get("USB_CLK_MHZ", "50")) * 1_000_000
CLK_NS = 1_000_000_000 // CLK_HZ
A_ON, B_ON = 1, 2

GET_DESC_DEVICE = U.setup_packet(0x80, U.GET_DESCRIPTOR, U.DESC_DEVICE << 8, 0, 18)
STUFFY = [0xFF, 0xFF, 0x7E, 0x3F, 0x00, 0xFF, 0x80, 0x01]  # lots of stuffed bits


class Chip:
    """A chip's USB driver (usbpio Host or Device) over its SPI host port."""

    def __init__(self, spi, driver):
        self.spi, self.d = spi, driver

    async def xfer(self, tx):
        return await spi_transfer(self.spi, tx)

    def __getattr__(self, name):
        method = getattr(self.d, name)

        async def call(*args, **kw):
            return await UP.arun(method(*args, **kw), self.xfer)
        return call


async def setup(tb, usb_on, rate_error=0.0):
    cocotb.start_soon(Clock(tb.clk, CLK_NS, unit="ns").start())
    tb.link.value = 0
    tb.a_ui_ext.value = 0
    tb.b_ui_ext.value = 0
    tb.sda_pull.value = 0
    tb.usb_on.value = usb_on
    line = UsbLine(tb, rate_error)
    a = Host(tb.clk, tb.a_spi, tb.a_uio_out)
    b = Host(tb.clk, tb.b_spi, tb.b_uio_out)
    spi_idle(a)
    spi_idle(b)
    tb.rst_n.value = 0
    await ClockCycles(tb.clk, 5)
    tb.rst_n.value = 1
    await ClockCycles(tb.clk, 5)
    return Chip(a, UP.Host(CLK_HZ)), Chip(b, UP.Device(CLK_HZ)), line


def turnaround_ok(line, what):
    bits = line.bits_since(line.eop_end_ps)
    cocotb.log.info("%s: turnaround %.2f bit times", what, bits)
    assert 2.0 <= bits <= 7.5, f"{what}: reply started {bits:.2f} bit times after EOP"


async def model_device(line, replies):
    """Answer packets from a host: replies maps a received PID to the packet to
    send back (or None for no reply). Returns the packets received."""
    got = []
    for reply in replies:
        pkt = await line.receive(timeout_bits=3000)
        got.append(pkt)
        if reply is not None:
            await line.send(reply)
    return got


# ---------------------------------------------------------------------------
# Pins
# ---------------------------------------------------------------------------


@cocotb.test()
async def test_usb_pins(dut):
    """Before setup uio[6:4] are the status outputs. A host releases D+/D-
    until it sends; a device drives only its pull-up (when asked), which the
    bus sees as J. The host's bus reset drives SE0."""
    tb = dut
    host, dev, line = await setup(tb, A_ON | B_ON)
    assert int(tb.a_uio_oe.value) & 0x70 == 0x70

    await host.setup()
    assert int(tb.a_uio_oe.value) & 0x70 == 0x00
    await dev.setup(pullup=False)
    assert int(tb.b_uio_oe.value) & 0x70 == 0x00
    await ClockCycles(tb.clk, 4)
    assert line.state() == U.SE0, "no pull-up: the host's pull-downs hold SE0"

    await dev.setup(pullup=True)
    assert int(tb.b_uio_oe.value) & 0x70 == 0x10 and int(tb.b_uio_out.value) & 0x10
    await ClockCycles(tb.clk, 4)
    assert line.state() == U.J, "the device's pull-up: J"

    await host.bus_reset(True)
    await ClockCycles(tb.clk, 4)
    assert line.state() == U.SE0, "bus reset drives SE0"
    await host.bus_reset(False)
    await ClockCycles(tb.clk, 4)
    assert line.state() == U.J


# ---------------------------------------------------------------------------
# Chip A as host, software device
# ---------------------------------------------------------------------------


async def host_with_model_device(tb, rate_error=0.0):
    host, _, line = await setup(tb, A_ON, rate_error)
    tb.usb_ext_pu.value = 1  # the model device's pull-up
    await host.setup()
    return host, line


@cocotb.test()
async def test_usb_host_setup_transaction(dut):
    """SETUP + DATA0 go out exactly as built (SYNC, NRZI, stuffing, EOP); the
    device's ACK comes back as the result."""
    host, line = await host_with_model_device(dut)
    dev = cocotb.start_soon(model_device(line, [None, U.handshake(U.PID_ACK)]))
    tok, dat = U.token(U.PID_SETUP, 0, 0), U.data(U.PID_DATA0, GET_DESC_DEVICE)
    result, reply = await host.transaction(tok, dat)
    got = await dev
    assert got == [tok, dat]
    assert result == UP.RES_OK and reply == U.handshake(U.PID_ACK), (result, reply)


@cocotb.test()
async def test_usb_host_in_acks_data(dut):
    """IN: a DATA reply is stored and ACKed by the chip within the turnaround time."""
    host, line = await host_with_model_device(dut)
    payload = U.data(U.PID_DATA1, STUFFY)

    async def device():
        tok = await line.receive(timeout_bits=3000)
        await line.send(payload)
        ack = await line.receive()
        turnaround_ok(line, "host ACK")
        return tok, ack

    dev = cocotb.start_soon(device())
    result, reply = await host.transaction(U.token(U.PID_IN, 0, 0))
    tok, ack = await dev
    assert tok == U.token(U.PID_IN, 0, 0)
    assert ack == U.handshake(U.PID_ACK)
    assert result == UP.RES_OK and reply == payload
    assert U.check(reply) == (U.PID_DATA1, STUFFY)


@cocotb.test()
async def test_usb_host_nak_timeout_and_bad_crc(dut):
    """NAK is reported, silence times out, and a corrupted DATA packet is an
    error that is not ACKed."""
    host, line = await host_with_model_device(dut)
    in_tok = U.token(U.PID_IN, 0, 1)

    dev = cocotb.start_soon(model_device(line, [U.handshake(U.PID_NAK)]))
    assert await host.transaction(in_tok) == (UP.RES_OK, U.handshake(U.PID_NAK))
    await dev

    dev = cocotb.start_soon(model_device(line, [None]))
    assert await host.transaction(in_tok) == (UP.RES_TIMEOUT, [])
    await dev

    bad = U.data(U.PID_DATA0, [1, 2, 3])
    bad[-1] ^= 0x40

    async def device():
        await line.receive(timeout_bits=3000)
        await line.send(bad)
        return await line.receive(timeout_bits=30)

    dev = cocotb.start_soon(device())
    result, reply = await host.transaction(in_tok)
    assert result == UP.RES_ERROR and reply == bad
    assert await dev is None, "a bad packet must not be ACKed"


@cocotb.test()
async def test_usb_host_clock_tolerance(dut):
    """Devices may be 1.5% off: 11-byte DATA packets at +1.5% and -1.5% decode."""
    for err in (+0.015, -0.015):
        host, line = await host_with_model_device(dut, rate_error=err)
        payload = U.data(U.PID_DATA0, STUFFY)
        dev = cocotb.start_soon(model_device(line, [payload, None]))
        result, reply = await host.transaction(U.token(U.PID_IN, 3, 1))
        got = await dev
        assert result == UP.RES_OK and reply == payload, (err, result, reply)
        assert got[1] == U.handshake(U.PID_ACK)


@cocotb.test()
async def test_usb_host_keepalive(dut):
    """Keep-alive: an EOP (SE0 SE0 J) every 1500 bit times (1 ms) while idle."""
    host, line = await host_with_model_device(dut)
    await host.keepalive(True)
    starts = []
    for _ in range(2):
        while line.state() != U.SE0:
            await Edge(dut.usb_dm)
            await ReadOnly()
        starts.append(get_sim_time("ns"))
        await Edge(dut.usb_dm)
        se0_ns = get_sim_time("ns") - starts[-1]
        assert 2 * 600 < se0_ns < 2 * 700, f"keep-alive SE0 lasted {se0_ns} ns"
    period_us = (starts[1] - starts[0]) / 1000
    assert abs(period_us - 1000) < 15, f"keep-alive every {period_us:.1f} us"


# ---------------------------------------------------------------------------
# Chip B as device, software host
# ---------------------------------------------------------------------------


async def device_with_model_host(tb, addr=0):
    _, dev, line = await setup(tb, B_ON)
    await dev.setup(addr=addr)
    await Timer(5 * line.bit_ps, unit="ps")
    return dev, line


@cocotb.test()
async def test_usb_device_setup(dut):
    """SETUP + DATA0 to the device's address is ACKed in time and stored."""
    dev, line = await device_with_model_host(dut, addr=0)
    tok, dat = U.token(U.PID_SETUP, 0, 0), U.data(U.PID_DATA0, GET_DESC_DEVICE)
    await line.send(tok)
    await line.send(dat)
    assert await line.receive() == U.handshake(U.PID_ACK)
    turnaround_ok(line, "device ACK")
    assert await dev.received() == (U.PID_SETUP, 0, dat)


@cocotb.test()
async def test_usb_device_in(dut):
    """IN: NAK until armed; then the armed packet, resent until the host ACKs
    it; other endpoints get NAK; a STALL can be armed the same way."""
    dev, line = await device_with_model_host(dut, addr=5)
    in1 = U.token(U.PID_IN, 5, 1)
    await line.send(in1)
    assert await line.receive() == U.handshake(U.PID_NAK)
    turnaround_ok(line, "device NAK")

    payload = U.data(U.PID_DATA1, STUFFY)
    await dev.arm(payload, ep=1)
    assert not await dev.in_done()

    await line.send(U.token(U.PID_IN, 5, 0))  # armed for ep 1, not ep 0
    assert await line.receive() == U.handshake(U.PID_NAK)

    await line.send(in1)  # no ACK from the host: stays armed
    assert await line.receive() == payload
    turnaround_ok(line, "device DATA")
    await Timer(30 * line.bit_ps, unit="ps")
    assert not await dev.in_done()

    await line.send(in1)
    assert await line.receive() == payload
    await line.send(U.handshake(U.PID_ACK))
    await Timer(5 * line.bit_ps, unit="ps")
    assert await dev.in_done()

    await dev.arm(U.handshake(U.PID_STALL), ep=1)
    for _ in range(2):  # a STALL stays until the firmware changes it
        await line.send(in1)
        assert await line.receive() == U.handshake(U.PID_STALL)


@cocotb.test()
async def test_usb_device_out_and_filtering(dut):
    """OUT data is ACKed, or NAKed until the firmware has taken the last packet;
    other addresses and bad CRCs get no reply."""
    dev, line = await device_with_model_host(dut, addr=9)
    out = U.token(U.PID_OUT, 9, 2)
    d0, d1 = U.data(U.PID_DATA0, [0x11, 0x22]), U.data(U.PID_DATA1, [0x33])

    await line.send(out)
    await line.send(d0)
    assert await line.receive() == U.handshake(U.PID_ACK)
    await line.send(out)
    await line.send(d1)
    assert await line.receive() == U.handshake(U.PID_NAK), "previous packet not taken"
    assert await dev.received() == (U.PID_OUT, 2, d0)
    await dev.accept()
    await line.send(out)
    await line.send(d1)
    assert await line.receive() == U.handshake(U.PID_ACK)
    assert await dev.received() == (U.PID_OUT, 2, d1)
    await dev.accept()

    await line.send(U.token(U.PID_IN, 8, 0))  # someone else's address
    assert await line.receive(timeout_bits=20) is None
    bad = U.token(U.PID_IN, 9, 0)
    bad[2] ^= 0x80  # CRC5
    await line.send(bad)
    assert await line.receive(timeout_bits=20) is None
    await line.send(out)
    bad = U.data(U.PID_DATA0, [0x44])
    bad[1] ^= 1
    await line.send(bad)
    assert await line.receive(timeout_bits=20) is None
    assert await dev.received() is None


@cocotb.test()
async def test_usb_device_bus_reset(dut):
    """SE0 for 10 ms (here 20 bit times) is a bus reset and the address goes
    back to 0; a 2-bit keep-alive EOP is not."""
    dev, line = await device_with_model_host(dut, addr=7)
    await line.send_states([U.SE0, U.SE0, U.J])
    assert not await dev.bus_reset()
    await line.send_states([U.SE0] * 20 + [U.J])
    assert await dev.bus_reset()
    await line.send(U.token(U.PID_IN, 0, 0))
    assert await line.receive() == U.handshake(U.PID_NAK), "answers address 0 after reset"


@cocotb.test()
async def test_usb_device_rate_tolerance(dut):
    """The device decodes hosts 1.5% off nominal."""
    for err in (+0.015, -0.015):
        dev, line = await device_with_model_host(dut)
        line.bit_ps = int(666_667 / (1 + err))
        dat = U.data(U.PID_DATA0, STUFFY)
        await line.send(U.token(U.PID_SETUP, 0, 0))
        await line.send(dat)
        assert await line.receive() == U.handshake(U.PID_ACK), err
        assert await dev.received() == (U.PID_SETUP, 0, dat)


# ---------------------------------------------------------------------------
# Chip A host <-> chip B device
# ---------------------------------------------------------------------------


@cocotb.test()
async def test_usb_chip_to_chip_enumeration(dut):
    """A control read (GET_DESCRIPTOR), SET_ADDRESS, then IN at the new address,
    host chip to device chip, each driven by its own SPI host."""
    host, dev, line = await setup(dut, A_ON | B_ON)
    await dev.setup()
    await host.setup()
    desc = [0x12, 0x01, 0x10, 0x01, 0x00, 0x00, 0x00, 0x08]

    # SETUP stage
    res = await host.transaction(U.token(U.PID_SETUP, 0, 0), U.data(U.PID_DATA0, GET_DESC_DEVICE))
    assert res == (UP.RES_OK, U.handshake(U.PID_ACK))
    pid, ep, pkt = await dev.received()
    assert pid == U.PID_SETUP and U.check(pkt) == (U.PID_DATA0, GET_DESC_DEVICE)
    await dev.accept()

    # DATA stage: NAK until the device firmware arms the reply
    assert await host.transaction(U.token(U.PID_IN, 0, 0)) == (UP.RES_OK, U.handshake(U.PID_NAK))
    await dev.arm(U.data(U.PID_DATA1, desc))
    res, reply = await host.transaction(U.token(U.PID_IN, 0, 0))
    assert res == UP.RES_OK and U.check(reply) == (U.PID_DATA1, desc)
    assert await dev.in_done()

    # STATUS stage: zero-length OUT
    res = await host.transaction(U.token(U.PID_OUT, 0, 0), U.data(U.PID_DATA1, []))
    assert res == (UP.RES_OK, U.handshake(U.PID_ACK))
    assert await dev.received() == (U.PID_OUT, 0, U.data(U.PID_DATA1, []))
    await dev.accept()

    # SET_ADDRESS 0x23: the device applies it after the status stage (IN, zero length)
    set_addr = U.setup_packet(0x00, U.SET_ADDRESS, 0x23)
    res = await host.transaction(U.token(U.PID_SETUP, 0, 0), U.data(U.PID_DATA0, set_addr))
    assert res == (UP.RES_OK, U.handshake(U.PID_ACK))
    await dev.received()
    await dev.accept()
    await dev.arm(U.data(U.PID_DATA1, []))
    res, reply = await host.transaction(U.token(U.PID_IN, 0, 0))
    assert res == UP.RES_OK and reply == U.data(U.PID_DATA1, [])
    assert await dev.in_done()
    await dev.set_address(0x23)

    assert (await host.transaction(U.token(U.PID_IN, 0, 0)))[0] == UP.RES_TIMEOUT
    assert await host.transaction(U.token(U.PID_IN, 0x23, 0)) == (UP.RES_OK, U.handshake(U.PID_NAK))


# ---------------------------------------------------------------------------
# Fault injection
# ---------------------------------------------------------------------------


async def lossy_run(host, dev, packets):
    """Set up the host chip (lossy ACKs: half dropped) and the device chip, then
    arm each packet and read it with INs until the device sees an ACK. Returns
    how many INs each packet took."""
    await dev.setup()
    await host.setup()
    tries = []
    for pkt in packets:
        await dev.arm(U.data(U.PID_DATA1, pkt))
        for n in range(1, 12):
            res, reply = await host.transaction(U.token(U.PID_IN, 0, 0))
            # every try gets the packet: a dropped ACK makes the device resend it
            assert res == UP.RES_OK and U.check(reply) == (U.PID_DATA1, pkt), (n, res, reply)
            if await dev.in_done():
                break
        else:
            raise AssertionError("the device never heard an ACK")
        tries.append(n)
    # NAK once nothing is armed: the device is back in step
    assert await host.transaction(U.token(U.PID_IN, 0, 0)) == (UP.RES_OK, U.handshake(U.PID_NAK))
    return tries


@cocotb.test()
async def test_usb_lossy_host_ack(dut):
    """Fault injection: the host chip drops ACKs at random (IN RAND in its
    program, 1 in 2). The device chip resends each reply until one gets
    through. The same seed drops the same ACKs, even though this second run's
    SPI traffic is timed differently."""
    packets = [[i, i + 1, i + 2] for i in range(0, 24, 3)]
    host, dev, line = await setup(dut, A_ON | B_ON)
    host = Chip(host.spi, UP.Host(CLK_HZ, ack_loss=1, seed=0x5EED))
    tries = await lossy_run(host, dev, packets)
    cocotb.log.info("INs per packet: %s", tries)
    assert max(tries) > 1, "no ACK was dropped"
    assert min(tries) == 1, "every ACK was dropped at least once"
    await ClockCycles(dut.clk, 123)  # shift the timing of everything that follows
    assert await lossy_run(host, dev, packets) == tries, "same seed, different drops"
