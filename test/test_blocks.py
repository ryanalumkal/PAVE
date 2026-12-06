# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""Four state machines in two blocks: SELECT masks, each block's own
instruction memory and IRQ flags, OWNER for SM2/SM3, and STATUS / READ_RX of
the lowest selected state machine. Port-level only (SPI host and pins)."""

import cocotb
from cocotb.triggers import ClockCycles

import pioemu as P
from bus_models import UartMonitor
from spi_host import spi_read_rx, spi_status, spi_transfer, spi_write_imem, spi_write_tx
from test_spi import reset

UART_FRAME = 10 * P.BIT_CYCLES
SMS = (P.SM0, P.SM1, P.SM2, P.SM3)


def pin(dut, k):
    return (int(dut.uo_out.value) >> k) & 1


async def cmd(dut, data):
    return await spi_transfer(dut, data)


async def flags(dut):
    return (await cmd(dut, P.cmd_irq_flags(P.SM0)))[1]


@cocotb.test()
async def test_four_uarts(dut):
    """UART_TX on all four state machines at once, on pins 0, 2, 4 and 6: one
    copy of the program in each block's bank 0, shared by its two state machines."""
    await reset(dut)
    await cmd(dut, P.cmd_select(P.SM0 | P.SM2))
    await spi_write_imem(dut, 0, P.padded(P.UART_TX))        # both blocks' bank 0
    for k, sm in enumerate(SMS):
        await cmd(dut, P.cmd_select(sm))
        await cmd(dut, P.cmd_smcfg(base=2 * k, bank=0))
    await cmd(dut, P.cmd_owner(*P.owner_masks({0: 0, 2: 1, 4: 2, 6: 3})))
    mons = [UartMonitor(dut.clk, lambda k=k: pin(dut, 2 * k)) for k in range(4)]
    for m in mons:
        cocotb.start_soon(m.run())
    data = [[0x11, 0x22], [0x33, 0x44], [0x55, 0x66], [0x77, 0x88]]
    for sm, d in zip(SMS, data):
        await cmd(dut, P.cmd_select(sm))
        await spi_write_tx(dut, d)
    await cmd(dut, P.cmd_select(P.SM_ALL))
    await cmd(dut, P.cmd_ctrl(P.CTRL_RUN))
    await ClockCycles(dut.clk, 3 * UART_FRAME)
    for m, d in zip(mons, data):
        assert m.bytes == d and not m.errors, (m.bytes, m.errors)


@cocotb.test()
async def test_separate_imem(dut):
    """Block 1's memory is its own: the same address holds different programs
    in the two blocks, and writing one leaves the other alone."""
    await reset(dut)
    await cmd(dut, P.cmd_select(P.SM0))
    await spi_write_imem(dut, 0, P.padded([P.set_(P.PINS, 0x01), P.jmp(1)]))
    await cmd(dut, P.cmd_select(P.SM2))
    await cmd(dut, P.cmd_smcfg(base=0, bank=0))
    await spi_write_imem(dut, 0, P.padded([P.set_(P.PINS, 0x02), P.jmp(1)]))
    await cmd(dut, P.cmd_select(P.SM0 | P.SM2))
    await cmd(dut, P.cmd_ctrl(P.CTRL_SM_RST | P.CTRL_RUN))
    await ClockCycles(dut.clk, 6)
    assert int(dut.uo_out.value) == 0x01, "SM0 owns every pin by default"
    await cmd(dut, P.cmd_owner(0x00, 0xFF))           # every pin to SM2
    assert int(dut.uo_out.value) == 0x02
    await cmd(dut, P.cmd_owner(0xFF))                  # one byte: SM1, and clears the second
    assert int(dut.uo_out.value) == 0xFF, "SM1 (halted) holds its reset level"
    await cmd(dut, P.cmd_owner(0xFF, 0xFF))            # SM3
    assert int(dut.uo_out.value) == 0xFF


@cocotb.test()
async def test_irq_flags_per_block(dut):
    """Each block has its own four IRQ flags: the readback is {block 1, block 0},
    and WAIT IRQ in block 1 doesn't see block 0's flags."""
    await reset(dut)
    await cmd(dut, P.cmd_select(P.SM0))
    await cmd(dut, P.cmd_exec(P.irq(1)))
    assert await flags(dut) == 0x02
    await cmd(dut, P.cmd_select(P.SM3))
    await cmd(dut, P.cmd_exec(P.irq(3)))
    assert await flags(dut) == 0x82
    # SM2 waits on block 1's flag 1, which block 0 has set: it stays put
    await cmd(dut, P.cmd_select(P.SM2))
    await cmd(dut, P.cmd_smcfg(base=0, bank=0))
    await spi_write_imem(dut, 0, P.padded([P.wait_irq(1, 1), P.set_(P.PINS, 0x0F), P.jmp(2)]))
    await cmd(dut, P.cmd_owner(0x00, 0xFF))
    await cmd(dut, P.cmd_ctrl(P.CTRL_SM_RST | P.CTRL_RUN))
    assert await flags(dut) == 0x02, "SM2's reset clears block 1's flags only"
    await ClockCycles(dut.clk, 10)
    assert int(dut.uo_out.value) == 0xFF, "still waiting"
    await cmd(dut, P.cmd_select(P.SM2))                # (flags() selected SM0)
    await cmd(dut, P.cmd_exec(P.irq(1)))                # block 1's flag 1
    await ClockCycles(dut.clk, 4)
    assert int(dut.uo_out.value) == 0x0F
    assert await flags(dut) == 0x02, "WAIT 1 IRQ took block 1's flag 1"


@cocotb.test()
async def test_status_reads_lowest_selected(dut):
    """WRITE_TX goes to every selected state machine; STATUS and READ_RX use the
    lowest-numbered one."""
    await reset(dut)
    await cmd(dut, P.cmd_select(P.SM1 | P.SM3))
    await spi_write_tx(dut, [0xAB])
    await cmd(dut, P.cmd_select(P.SM0))
    assert await spi_status(dut) & P.ST_TX_EMPTY
    for sm in (P.SM1, P.SM3, P.SM2 | P.SM3):
        await cmd(dut, P.cmd_select(sm))
        st = await spi_status(dut)
        assert bool(st & P.ST_TX_EMPTY) == (sm == P.SM2 | P.SM3), (sm, hex(st))
    # SM3 echoes its TX FIFO into its RX FIFO, read with SM3 alone selected
    await cmd(dut, P.cmd_select(P.SM3))
    await cmd(dut, P.cmd_smcfg(base=0, bank=1))
    await spi_write_imem(dut, 0, P.padded([P.pull(), P.mov(P.ISR, P.OSR), P.push(), P.jmp(0)]))
    await cmd(dut, P.cmd_ctrl(P.CTRL_SM_RST | P.CTRL_RUN))
    await ClockCycles(dut.clk, 10)
    assert await spi_read_rx(dut, 1) == [0xAB]
    await cmd(dut, P.cmd_select(P.SM1))
    assert await spi_status(dut) & P.ST_RX_EMPTY, "SM1 never ran"
