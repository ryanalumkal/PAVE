# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""Host EXEC, IRQ flag readback, SET OSR imm8, status bits, far jumps, FIFO
transactions and CRC setup B. Port-level only (SPI host and pins)."""

import cocotb
from cocotb.triggers import ClockCycles

import pioemu as P
import usbls as U
from spi_host import spi_read_rx, spi_status, spi_transfer, spi_write_imem, spi_write_tx
from test_spi import reset


async def cmd(dut, data):
    return await spi_transfer(dut, data)


async def flags(dut, mask=P.SM0):
    return (await cmd(dut, P.cmd_irq_flags(mask)))[1]


async def run(dut, program, txn=False):
    await spi_write_imem(dut, 0, P.padded(program))
    if txn:
        await cmd(dut, P.cmd_smcfg(bank=0, txn=True))
    await cmd(dut, P.cmd_ctrl(P.CTRL_SM_RST | P.CTRL_RUN))


@cocotb.test()
async def test_exec(dut):
    """EXEC runs one instruction on a halted state machine without moving its
    PC: SET PINS, IRQ, and SET X + MOV ISR + PUSH to read a register out."""
    await reset(dut)
    await spi_write_imem(dut, 0, P.padded([P.set_(P.PINS, 0x03), P.jmp(1)]))
    await cmd(dut, P.cmd_exec(P.set_(P.PINS, 0x15)))
    await ClockCycles(dut.clk, 3)
    assert int(dut.uo_out.value) == 0x15
    await cmd(dut, P.cmd_exec(P.irq(2)))
    assert await flags(dut) == 0b0100
    await cmd(dut, P.cmd_exec(P.irq(2, clear=True)))
    assert await flags(dut) == 0
    for instr in (P.set_(P.X, 0x1B), P.mov(P.ISR, P.X), P.push()):
        await cmd(dut, P.cmd_exec(instr))
    assert await spi_read_rx(dut, 1) == [0x1B]
    # The PC never moved: starting now runs word 0
    await cmd(dut, P.cmd_ctrl(P.CTRL_RUN))
    await ClockCycles(dut.clk, 4)
    assert int(dut.uo_out.value) == 0x03
    # EXEC while running: a JMP takes the program elsewhere
    await spi_write_imem(dut, 4, [P.set_(P.PINS, 0x0C), P.jmp(5)])
    await cmd(dut, P.cmd_exec(P.jmp(4)))
    await ClockCycles(dut.clk, 4)
    assert int(dut.uo_out.value) == 0x0C


@cocotb.test()
async def test_set_osr_and_status(dut):
    """SET OSR loads all 8 bits; MOV ?status reads TX FIFO empty, OSR empty,
    ISR == OSR and an IRQ flag as 0 or 1."""
    await reset(dut)
    await run(dut, [
        P.set_osr(0xA5),
        P.mov(P.ISR, P.OSR),
        P.status(P.Y, P.STATUS_ISR_EQ_OSR),   # 1
        P.out(P.PINS, 8),                      # uo_out = 0xA5, OSR empty
        P.status(P.ISR, P.STATUS_OSR_EMPTY),   # 1
        P.push(),
        P.mov(P.ISR, P.Y),
        P.push(),
        P.status(P.ISR, P.STATUS_TX_EMPTY),    # 1: nothing written yet
        P.push(),
        P.irq(1),
        P.status(P.ISR, 1),                    # IRQ flag 1: 1
        P.push(),
        P.status(P.ISR, 2),                    # IRQ flag 2: 0
        P.push(),
        P.jmp(15),
    ])
    await ClockCycles(dut.clk, 30)
    assert int(dut.uo_out.value) == 0xA5
    assert await spi_read_rx(dut, 5) == [1, 1, 1, 1, 0]


@cocotb.test()
async def test_far_jump(dut):
    """MOV PC, OSR with bit 5 set jumps into bank 1 and back."""
    await reset(dut)
    # bank 1: word 5 sets pins, then jumps back to bank 0 word 3
    await cmd(dut, P.cmd_smcfg(bank=1))
    await spi_write_imem(dut, 0, P.padded([P.jmp(0)] * 5 + [
        P.set_(P.PINS, 0x11), P.set_osr(0x03), P.mov(P.PC, P.OSR)]))
    await cmd(dut, P.cmd_smcfg(bank=0))
    await run(dut, [P.set_osr(0x25), P.mov(P.PC, P.OSR), P.jmp(2), P.set_(P.X, 9), P.jmp(4)])
    await ClockCycles(dut.clk, 12)
    assert int(dut.uo_out.value) == 0x11, "bank 1 word 5 ran"
    for instr in (P.mov(P.ISR, P.X), P.push()):
        await cmd(dut, P.cmd_exec(instr))
    assert await spi_read_rx(dut, 1) == [9], "came back to bank 0 word 3"


@cocotb.test()
async def test_fifo_transactions(dut):
    """RX: pushed bytes stay invisible until committed, and a discard drops
    them. TX: pulled bytes stay in the FIFO until committed, and a rewind
    reads them again."""
    await reset(dut)
    await run(dut, [
        P.set_(P.X, 1), P.mov(P.ISR, P.X), P.push(),
        P.set_(P.X, 2), P.mov(P.ISR, P.X), P.push(),
        P.set_(P.SET_FIFO, P.FIFO_RX_DISCARD),
        P.set_(P.X, 3), P.mov(P.ISR, P.X), P.push(),
        P.wait(1, 7),                                   # host checks: nothing visible
        P.set_(P.SET_FIFO, P.FIFO_RX_COMMIT),
        # TX: pull 2, rewind, pull 2 again, commit
        P.pull(), P.mov(P.ISR, P.OSR), P.push(),
        P.pull(), P.mov(P.ISR, P.OSR), P.push(),
        P.set_(P.SET_FIFO, P.FIFO_TX_REWIND),
        P.pull(), P.mov(P.ISR, P.OSR), P.push(),
        P.pull(), P.mov(P.ISR, P.OSR), P.push(),
        P.wait(0, 7),
        P.set_(P.SET_FIFO, P.FIFO_RX_COMMIT | P.FIFO_TX_COMMIT),
        P.jmp(27),
    ], txn=True)
    await ClockCycles(dut.clk, 20)
    assert (await spi_status(dut)) & P.ST_RX_EMPTY, "uncommitted bytes are hidden"
    await spi_write_tx(dut, list(range(0x40, 0x50)))   # 16 bytes: full
    dut.ui_in.value = 0x80
    await ClockCycles(dut.clk, 40)
    assert (await spi_status(dut)) & P.ST_TX_FULL, "2 read bytes still held until commit"
    assert await spi_read_rx(dut, 1) == [3], "only the committed byte is visible"
    dut.ui_in.value = 0x00
    await ClockCycles(dut.clk, 10)
    assert await spi_read_rx(dut, 4) == [0x40, 0x41, 0x40, 0x41]
    st = await spi_status(dut)
    assert not st & P.ST_TX_FULL and st & P.ST_RX_EMPTY, hex(st)


async def crc_ok(dut, data, use_b):
    """Feed data LSB first through OUT PINS with setup A or B, push CRC_OK."""
    await cmd(dut, P.cmd_ctrl(0))
    await spi_write_imem(dut, 0, P.padded([
        P.set_(P.SET_CRC, P.CRC_RESTART | P.CRC_OUT | (P.CRC_SETUP_B if use_b else 0)),
        P.pull(), P.out(P.X, 8),
        P.pull(ife=1), P.out(P.PINS, 1), P.jmp(3, P.X_DEC),
        P.mov(P.ISR, P.MOV_CRC_OK), P.push(), P.jmp(8),
    ]))
    await spi_write_tx(dut, [len(data) * 8 - 1] + list(data))
    await cmd(dut, P.cmd_ctrl(P.CTRL_SM_RST | P.CTRL_RUN))
    await ClockCycles(dut.clk, 3 * 8 * len(data) + 20)
    return (await spi_read_rx(dut, 1))[0]


@cocotb.test()
async def test_crc_setup_b(dut):
    """Setup A is CRC16 and setup B CRC5 at once: SET CRC picks one per frame."""
    await reset(dut)
    for t in P.cmd_crc(*P.CRC_USB16):
        await cmd(dut, t)
    for t in P.cmd_crc(*P.CRC_USB5, setup_b=True):
        await cmd(dut, t)
    tok = U.token(U.PID_IN, 0x3A, 5)[1:]   # address/endpoint + CRC5
    dat = U.data(U.PID_DATA0, [1, 2, 3, 0xFF])[1:]  # data + CRC16
    assert await crc_ok(dut, tok, use_b=True) == 1
    assert await crc_ok(dut, dat, use_b=False) == 1
    assert await crc_ok(dut, [tok[0] ^ 4, tok[1]], use_b=True) == 0
    assert await crc_ok(dut, dat, use_b=True) == 0
