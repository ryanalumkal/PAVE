# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""The DE1-SoC rig top level (fpga/de1soc/de1soc_top.v) in simulation, with the
testbench doing what the ESP32 does on the GPIO_0 header: SPI host for both
chips, link select, and the far end of each protocol on A's header pins.

Runs the state machines at 25 MHz (SW[1:0] = 11) to keep the simulation short;
the protocol timing is in state machine cycles, so it is the same at 1 MHz.
"""

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, Timer

import pioemu as P
from bus_models import BIT, I2cTargetModel, UartMonitor, bit_of, i2c_controller_transaction, set_bit, uart_send
from host_ops import Host, i2c_transaction, preload, start, stream, wait_idle
from spi_host import spi_ctrl, spi_idle, spi_status

LINK_NONE, LINK_I2C, LINK_UART, LINK_SPI = 0, 1, 2, 3
SW_25MHZ, SW_1MHZ = 0b11, 0b00


async def setup(tb, link=LINK_NONE, sw=SW_25MHZ):
    cocotb.start_soon(Clock(tb.CLOCK_50, 20, unit="ns").start())
    tb.SW.value = sw
    tb.KEY.value = 0b1110  # KEY[0] pressed: reset
    tb.link.value = link
    tb.a_ui.value = 0
    tb.sda_pull.value = 0
    a = Host(tb.sm_clk, tb.a_spi, tb.host_uio)
    b = Host(tb.sm_clk, tb.b_spi, tb.host_uio)
    spi_idle(a)
    spi_idle(b)
    await Timer(5, unit="us")
    tb.KEY.value = 0b1111
    await ClockCycles(tb.sm_clk, 300)  # power-on reset counter + synchronizer
    return a, b


def sda(tb):
    return 0 if str(tb.sda.value) == "0" else 1  # pulled up (1 or H) unless driven low


@cocotb.test()
async def test_rig_status_both_chips(dut):
    """Both chips answer STATUS on the shared SPI host bus, each on its own CS_N."""
    a, b = await setup(dut)
    assert await spi_status(a) == P.STATUS_AFTER_RESET
    assert await spi_status(b) == P.STATUS_AFTER_RESET
    await spi_ctrl(a, P.CTRL_RUN)
    assert await spi_status(a) & P.ST_RUNNING
    assert not await spi_status(b) & P.ST_RUNNING, "chip B must ignore traffic for chip A"
    assert int(dut.LEDR.value) >> 8 == 0b01, "LEDR[8] shows chip A running"


@cocotb.test()
async def test_rig_clock_divider(dut):
    """SW[1:0] = 00 runs the state machines at 1 MHz."""
    await setup(dut, sw=SW_1MHZ)
    await ClockCycles(dut.sm_clk, 1)
    t0 = cocotb.utils.get_sim_time(unit="ns")
    await ClockCycles(dut.sm_clk, 10)
    assert cocotb.utils.get_sim_time(unit="ns") - t0 == 10_000


@cocotb.test()
async def test_rig_uart_loopback(dut):
    """Link 2: chip A UART_TX -> chip B UART_RX inside the FPGA."""
    a, b = await setup(dut, LINK_UART)
    mon = UartMonitor(dut.sm_clk, lambda: bit_of(dut.a_uo, 0))
    cocotb.start_soon(mon.run())
    await start(a, P.UART_TX)
    await wait_idle(dut.sm_clk, 2 * BIT)
    await start(b, P.UART_RX)
    data = [0x48, 0x69, 0x00, 0xFF]
    await stream(a, data)
    assert await stream(b, n_rx=4) == data
    assert mon.bytes == data and not mon.errors


@cocotb.test()
async def test_rig_uart_rx_from_header(dut):
    """Link 0: an external UART on A_UI0 (through the input synchronizer) -> UART_RX."""
    a, _ = await setup(dut)
    dut.a_ui.value = 0b001
    await start(a, P.UART_RX)
    await wait_idle(dut.sm_clk, 2 * BIT)
    data = [0xA5, 0x5A, 0x01]
    await uart_send(dut.sm_clk, lambda v: set_bit(dut.a_ui, 0, v), data)
    assert await stream(a, n_rx=3) == data


@cocotb.test()
async def test_rig_spi_loopback(dut):
    """Link 3: chip A SPI_CONTROLLER <-> chip B SPI_TARGET inside the FPGA."""
    a, b = await setup(dut, LINK_SPI)
    await start(a, P.SPI_CONTROLLER)
    await wait_idle(dut.sm_clk, BIT)
    await start(b, P.SPI_TARGET)
    await stream(b, [0x11, 0x22])
    await preload(a, P.spi_frame([0xC0, 0xDE]))
    assert await stream(a, n_rx=2) == [0x11, 0x22]
    assert await stream(b, n_rx=2) == [0xC0, 0xDE]


@cocotb.test()
async def test_rig_i2c_loopback(dut):
    """Link 1: chip A I2C_CONTROLLER -> chip B I2C_TARGET; SDA also reaches the header pad."""
    a, b = await setup(dut, LINK_I2C)
    mon = I2cTargetModel(dut.sm_clk, lambda: bit_of(dut.a_uo, 1), lambda: sda(dut))
    cocotb.start_soon(mon.run())
    await start(a, P.I2C_CONTROLLER)
    await wait_idle(dut.sm_clk, BIT)
    await start(b, P.I2C_TARGET)
    writes = [0x52 << 1, 0x10, 0x9C]
    acks, _ = await i2c_transaction(a, writes)
    assert acks == [True, True, True]
    assert await stream(b, n_rx=3) == writes
    assert [[x for x, _ in t] for t in mon.transactions] == [writes], "the header pad sees the same bus"
    assert not mon.errors


@cocotb.test()
async def test_rig_i2c_target_from_header(dut):
    """Link 0: an external I2C controller on A_UI1 (SCL) and the SDA pad -> I2C_TARGET."""
    a, _ = await setup(dut)
    dut.a_ui.value = 0b010  # SCL idles high
    await start(a, P.I2C_TARGET)
    writes = [0x52 << 1, 0x42]
    acks = await i2c_controller_transaction(
        dut.sm_clk,
        lambda v: set_bit(dut.a_ui, 1, v),
        lambda low: setattr(dut.sda_pull, "value", int(bool(low))),
        lambda: sda(dut),
        writes,
    )
    assert acks == [True, True], "ACKs reach the pad through the open-drain driver"
    assert await stream(a, n_rx=2) == writes


@cocotb.test()
async def test_rig_usb_enumeration(dut):
    """SW[2]: chip A as USB host and chip B as USB device (host/usbpio.py) on the
    rig's internal USB bus: SETUP, IN with a reply, and the status stage."""
    import usbls as U
    import usbpio as UP
    from spi_host import spi_transfer

    a, b = await setup(dut, sw=0b111)
    host = lambda gen: UP.arun(gen, lambda t: spi_transfer(a, t))  # noqa: E731
    dev = lambda gen: UP.arun(gen, lambda t: spi_transfer(b, t))   # noqa: E731
    h, d = UP.Host(25_000_000), UP.Device(25_000_000)
    await dev(d.setup())
    await host(h.setup())
    await Timer(1, unit="ms")  # the JTAG rig is slow: the bus idles between commands
    get_desc = U.setup_packet(0x80, U.GET_DESCRIPTOR, U.DESC_DEVICE << 8, 0, 8)
    res = await host(h.transaction(U.token(U.PID_SETUP, 0, 0), U.data(U.PID_DATA0, get_desc)))
    assert res == (UP.RES_OK, U.handshake(U.PID_ACK)), res
    rec = await dev(d.received())
    assert rec[0] == U.PID_SETUP and U.check(rec[2]) == (U.PID_DATA0, get_desc), rec
    await dev(d.accept())
    desc = [0x12, 0x01, 0x10, 0x01, 0x00, 0x00, 0x00, 0x08]
    await dev(d.arm(U.data(U.PID_DATA1, desc)))
    res, reply = await host(h.transaction(U.token(U.PID_IN, 0, 0)))
    assert res == UP.RES_OK and U.check(reply) == (U.PID_DATA1, desc), (res, reply)
