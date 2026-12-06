# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""SWD (host/swdpio.py): the host against a software target (DP registers,
posted AP reads, WAIT / FAULT / no answer, line reset), and chip A's host
with chip B's target emulator on tb_pair link 1 (SWDIO on the shared open-
drain line, SWCLK from A's uo[1])."""

import cocotb

import pioemu as P
import swdpio as S
from bus_models import bit_of
from proto_models import SwdTargetModel
from spi_host import spi_transfer
from test_protocols import LINK_I2C, no_errors, setup

IDCODE = 0x2BA01477


def runner(host):
    return lambda gen: P.arun(gen, lambda tx: spi_transfer(host, tx))


def status():
    return (yield P.cmd_status())[0]


async def host_vs_model(dut, start_model=True):
    a, _ = await setup(dut)
    tgt = SwdTargetModel(dut.clk, lambda: bit_of(dut.a_uo_out, 1), lambda: int(dut.sda.value),
                         lambda low: setattr(dut.sda_pull, "value", int(bool(low))), IDCODE)
    if start_model:
        cocotb.start_soon(tgt.run())
    run = runner(a)
    host = S.Host()
    await run(host.setup())
    return run, host, tgt


@cocotb.test()
async def test_swd_idcode(dut):
    """JTAG-to-SWD switch and line reset, then read DP IDCODE."""
    run, host, tgt = await host_vs_model(dut)
    await run(host.line_reset(jtag_to_swd=True))
    assert tgt.resets >= 1
    assert await run(host.read(0, 0x0)) == (S.ACK_OK, IDCODE, True)
    no_errors(tgt)


@cocotb.test()
async def test_swd_registers(dut):
    """DP writes and read-back; AP accesses through SELECT, with posted AP
    reads (the first returns the previous value, RDBUFF the last)."""
    run, host, tgt = await host_vs_model(dut)
    await run(host.line_reset())
    assert await run(host.write(0, 0x4, 0x50000000)) == S.ACK_OK      # CTRL/STAT: power-up requests
    assert await run(host.read(0, 0x4)) == (S.ACK_OK, 0x50000000, True)
    assert await run(host.write(0, 0x8, 0x000000F0)) == S.ACK_OK      # SELECT: AP bank 0xF
    assert await run(host.write(1, 0xC, 0xCAFEF00D)) == S.ACK_OK
    assert await run(host.write(1, 0x4, 0x00000001)) == S.ACK_OK
    assert await run(host.read(1, 0xC)) == (S.ACK_OK, 0, True)       # posted: the previous AP read
    assert await run(host.read(1, 0x4)) == (S.ACK_OK, 0xCAFEF00D, True)
    assert await run(host.read(0, 0xC)) == (S.ACK_OK, 0x00000001, True)  # RDBUFF
    assert tgt.select == 0xF0 and tgt.ap == {(0xF, 0xC): 0xCAFEF00D, (0xF, 0x4): 1}
    no_errors(tgt)


@cocotb.test()
async def test_swd_wait_fault_and_retry(dut):
    """WAIT on a write: no data phase, its data dropped from the TX FIFO;
    the retry goes through. FAULT on a read, then OK."""
    run, host, tgt = await host_vs_model(dut)
    await run(host.line_reset())
    tgt.acks = [S.ACK_WAIT]
    assert await run(host.write(0, 0x4, 0x12345678)) == S.ACK_WAIT
    assert tgt.ctrl == 0, "a WAITed write must not land"
    assert await run(host.write(0, 0x4, 0x12345678)) == S.ACK_OK
    tgt.acks = [S.ACK_FAULT]
    assert await run(host.read(0, 0x4)) == (S.ACK_FAULT, None, None)
    assert await run(host.read(0, 0x4)) == (S.ACK_OK, 0x12345678, True)
    assert [e[0] for e in tgt.log] == ["ack", "write", "ack", "read"]
    no_errors(tgt)


@cocotb.test()
async def test_swd_no_target(dut):
    """Nobody drives SWDIO: the ACK reads 111 and the transaction ends."""
    run, host, _ = await host_vs_model(dut, start_model=False)
    await run(host.line_reset())
    assert (await run(host.read(0, 0x0)))[0] == 0b111
    assert await run(host.write(0, 0x4, 1)) == 0b111
    st = await run(status())
    assert st & P.ST_TX_EMPTY and st & P.ST_RX_EMPTY, f"status {st:#04x}"


@cocotb.test()
async def test_swd_two_chips(dut):
    """Chip A's host (SWCLK = clk/20) and chip B's target: line reset, a read
    answered from B's queue, a write B hands to its host."""
    a, b = await setup(dut, LINK_I2C)
    ra, rb = runner(a), runner(b)
    tgt = S.Target()
    await rb(tgt.setup())
    host = S.Host(div=2)
    await ra(host.setup())
    await ra(host.line_reset(jtag_to_swd=True))
    await rb(tgt.queue_read(IDCODE))
    assert await ra(host.read(0, 0x0)) == (S.ACK_OK, IDCODE, True)
    assert await ra(host.write(1, 0x4, 0xA5A5F00F)) == S.ACK_OK
    await rb(tgt.queue_read(0x0BADBEEF))
    assert await ra(host.read(1, 0xC)) == (S.ACK_OK, 0x0BADBEEF, True)
    got = await rb(tgt.requests(3))
    assert got == [(0, 1, 0x0, None, None), (1, 0, 0x4, 0xA5A5F00F, True), (1, 1, 0xC, None, None)]
    assert int(dut.sda.value) == 1, "SWDIO released"
