# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""The second state machine: SELECT, IMEM banks, pin base and OWNER, and the
shared IRQ flags. Port-level only (SPI host and pins)."""

import cocotb
from cocotb.triggers import ClockCycles, with_timeout

import pioemu as P
from bus_models import UartMonitor
from spi_host import spi_read_rx, spi_status, spi_transfer, spi_write_imem, spi_write_tx
from test_spi import reset

UART_FRAME = 10 * P.BIT_CYCLES


def pin(dut, k):
    return (int(dut.uo_out.value) >> k) & 1


async def select(dut, mask):
    await spi_transfer(dut, P.cmd_select(mask))


async def two_uarts(dut, sm1_bank):
    """UART_TX on SM0 (pin 0) and on SM1 with pin base 4 (pin 4), started together."""
    await reset(dut)
    await spi_write_imem(dut, 0, P.padded(P.UART_TX))           # SM0 bank 0
    if sm1_bank == 1:
        await select(dut, P.SM1)
        await spi_write_imem(dut, 0, P.padded(P.UART_TX))       # SM1 bank 1
    await select(dut, P.SM1)
    await spi_transfer(dut, P.cmd_smcfg(base=4, bank=sm1_bank))
    await spi_transfer(dut, P.cmd_owner(1 << 4))

    mon0 = UartMonitor(dut.clk, lambda: pin(dut, 0))
    mon1 = UartMonitor(dut.clk, lambda: pin(dut, 4))
    cocotb.start_soon(mon0.run())
    cocotb.start_soon(mon1.run())

    a, b = [0x55, 0x00, 0xA7], [0xFF, 0x3C, 0x81]
    await select(dut, P.SM0)
    await spi_write_tx(dut, a)
    await select(dut, P.SM1)
    await spi_write_tx(dut, b)
    await select(dut, P.SM_BOTH)
    await spi_transfer(dut, P.cmd_ctrl(P.CTRL_RUN))
    await ClockCycles(dut.clk, 4 * UART_FRAME)
    assert mon0.bytes == a and not mon0.errors, (mon0.bytes, mon0.errors)
    assert mon1.bytes == b and not mon1.errors, (mon1.bytes, mon1.errors)


@cocotb.test()
async def test_two_uarts_two_banks(dut):
    """Each state machine runs its own copy of UART_TX from its own bank, on its own pin."""
    await two_uarts(dut, sm1_bank=1)


@cocotb.test()
async def test_two_uarts_one_bank(dut):
    """Both state machines run the one copy of UART_TX in bank 0."""
    await two_uarts(dut, sm1_bank=0)


@cocotb.test()
async def test_select_routes_fifos_and_status(dut):
    """STATUS and READ_RX follow SELECT; each state machine has its own FIFOs."""
    await reset(dut)
    # Each program pushes one byte: SM0 0x11, SM1 0x12
    for mask, value in ((P.SM0, 0x11), (P.SM1, 0x12)):
        await select(dut, mask)
        await spi_write_imem(dut, 0, P.padded([
            P.set_(P.X, value & 0x1F), P.mov(P.ISR, P.X), P.push(), P.jmp(3)]))
    await select(dut, P.SM1)
    await spi_transfer(dut, P.cmd_ctrl(P.CTRL_RUN))
    await ClockCycles(dut.clk, 10)

    assert (await spi_status(dut)) & P.ST_RUNNING      # SM1 runs
    assert not (await spi_status(dut)) & P.ST_RX_EMPTY
    await select(dut, P.SM0)
    status = await spi_status(dut)
    assert not status & P.ST_RUNNING and status & P.ST_RX_EMPTY, hex(status)

    await select(dut, P.SM1)
    assert await spi_read_rx(dut, 1) == [0x12]
    await select(dut, P.SM0)
    await spi_transfer(dut, P.cmd_ctrl(P.CTRL_RUN))
    await ClockCycles(dut.clk, 10)
    assert await spi_read_rx(dut, 1) == [0x11]
    # Both selected: STATUS reads SM0
    await select(dut, P.SM_BOTH)
    assert (await spi_status(dut)) & P.ST_RX_EMPTY


@cocotb.test()
async def test_pin_base_inputs(dut):
    """With pin base 4, SM1's pin 0 is ui_in[4] for WAIT and JMP PIN0, and uo_out[4] for SET."""
    await reset(dut)
    await select(dut, P.SM1)
    await spi_write_imem(dut, 0, P.padded([
        P.set_(P.PINS, 0),
        P.wait(1, 0),               # ui_in[4]
        P.set_(P.PINS, 1),          # uo_out[4] high
        P.jmp(3, P.PIN0),           # hold while ui_in[4] stays high
        P.set_(P.PINS, 0),
        P.jmp(1),
    ]))
    await spi_transfer(dut, P.cmd_smcfg(base=4, bank=1))
    await spi_transfer(dut, P.cmd_owner(0xF0))
    await spi_transfer(dut, P.cmd_ctrl(P.CTRL_RUN))
    await ClockCycles(dut.clk, 10)
    assert pin(dut, 4) == 0
    assert int(dut.uo_out.value) & 0x0F == 0x0F, "SM0 keeps pins 0-3"
    dut.ui_in.value = 0x01  # SM0's pin 0, not SM1's
    await ClockCycles(dut.clk, 10)
    assert pin(dut, 4) == 0
    dut.ui_in.value = 0x10
    await ClockCycles(dut.clk, 6)
    assert pin(dut, 4) == 1
    dut.ui_in.value = 0x00
    await ClockCycles(dut.clk, 6)
    assert pin(dut, 4) == 0


@cocotb.test()
async def test_irq_handshake(dut):
    """SM0 signals SM1 through an IRQ flag: WAIT 1 IRQ releases SM1 and clears
    the flag, and SM0's WAIT 0 IRQ waits for that."""
    await reset(dut)
    # SM0: wait for ui_in[7], raise flag 2, wait until SM1 took it, then for ui_in[7] low
    await spi_write_imem(dut, 0, P.padded([
        P.wait(1, 7),
        P.irq(2),
        P.wait_irq(0, 2),
        P.wait(0, 7),
        P.jmp(0),
    ]))
    # SM1 (pins 4-7): toggle pin 0 (physical 4) each time it takes flag 2
    await select(dut, P.SM1)
    await spi_write_imem(dut, 0, P.padded([
        P.set_(P.PINS, 0),
        P.wait_irq(1, 2),
        P.set_(P.PINS, 1, delay=7),
        P.wait_irq(1, 2),
        P.set_(P.PINS, 0, delay=7),
        P.jmp(1),
    ]))
    await spi_transfer(dut, P.cmd_smcfg(base=4, bank=1))
    await spi_transfer(dut, P.cmd_owner(0xF0))
    await select(dut, P.SM_BOTH)
    await spi_transfer(dut, P.cmd_ctrl(P.CTRL_RUN))
    await ClockCycles(dut.clk, 20)
    level = 0
    assert pin(dut, 4) == level

    for i in range(4):
        dut.ui_in.value = 0x80
        await with_timeout(wait_pin(dut, 4, 1 - level), 100, "ns")
        level = 1 - level
        dut.ui_in.value = 0x00
        await ClockCycles(dut.clk, 20)
        assert pin(dut, 4) == level, f"toggle {i}: SM1 ran twice"


async def wait_pin(dut, k, value):
    while pin(dut, k) != value:
        await ClockCycles(dut.clk, 1)
