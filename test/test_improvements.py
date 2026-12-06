# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""The 256-word SRAM instruction memory and its fetch unit, per-state-machine
EXEC registers with their handshake, the event bus (global event flags, the
barrier, byte channels, matcher events), the ALU and SKIP, the serial CRC
datapath, and pin control (side-set pin, input map, release on halt).
Port-level only (SPI host and pins), so it also runs on the gate-level netlist."""

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge

import pioemu as P
from bus_models import UartMonitor, uart_send
from spi_host import spi_read_rx, spi_transfer, spi_write_imem, spi_write_tx
from test_spi import reset

SMS = (P.SM0, P.SM1, P.SM2, P.SM3)


async def cmd(dut, data):
    return await spi_transfer(dut, data)


async def load(dut, sm, program, bank, base=0, run=True):
    """Write program into bank (made sm's home bank), reset sm and start it."""
    await cmd(dut, P.cmd_select(sm))
    await cmd(dut, P.cmd_ctrl(P.CTRL_SM_RST | P.CTRL_FIFO_CLR))
    await cmd(dut, P.cmd_smcfg(base=base, bank=bank))
    await spi_write_imem(dut, 0, P.padded(program))
    if run:
        await cmd(dut, P.cmd_ctrl(P.CTRL_SM_RST | P.CTRL_RUN))


def uo(dut):
    return int(dut.uo_out.value)


async def trace(dut, cycles, get=None):
    """Sample get() (default uo_out) on each of the next cycles falling edges."""
    get = get or (lambda: uo(dut))
    out = []
    for _ in range(cycles):
        await FallingEdge(dut.clk)
        out.append(get())
    return out


# ---------------------------------------------------------------------------
# Instruction memory: eight banks, writes while running
# ---------------------------------------------------------------------------


@cocotb.test()
async def test_imem_eight_banks(dut):
    """Each block holds 256 words: banks 4-7 hold code too, reached by SMCFG
    (home bank) and by far jumps (MOV PC, ::X with X bit 0 = bank bit 2)."""
    await reset(dut)
    await cmd(dut, P.cmd_select(P.SM0))
    for bank in range(8):  # a different pin pattern in word 8 of every bank
        await cmd(dut, P.cmd_smcfg(bank=bank))
        await spi_write_imem(dut, 0, P.padded([P.jmp(8)] + [P.jmp(i) for i in range(1, 8)] +
                                              [P.set_(P.PINS, bank + 16), P.jmp(9)]))
    for bank in (7, 5, 2):
        await cmd(dut, P.cmd_smcfg(bank=bank))
        await cmd(dut, P.cmd_ctrl(P.CTRL_SM_RST | P.CTRL_RUN))
        await ClockCycles(dut.clk, 8)
        assert uo(dut) == bank + 16, (bank, hex(uo(dut)))
    # a far jump from bank 0 to bank 6, word 8
    await cmd(dut, P.cmd_smcfg(bank=0))
    await spi_write_imem(dut, 0, [P.set_(P.X, P.far_code(6, 8)), P.mov(P.PC, P.X, P.MOV_BITREV)])
    await cmd(dut, P.cmd_ctrl(P.CTRL_SM_RST | P.CTRL_RUN))
    await ClockCycles(dut.clk, 8)
    assert uo(dut) == 6 + 16, hex(uo(dut))


# Straight-line code at full speed: a new word every cycle, so both read ports
# are busy every cycle and a host write must take one (SM0 loses a cycle).
COUNT_LOOP = [P.set_(P.PINS, v) for v in range(1, 8)] + [P.jmp(0)]


def check_count_trace(values):
    """uo_out from COUNT_LOOP: 1..7 in order (the JMP holds 7 a cycle); a lost
    cycle only repeats a value, never skips one or shows anything else."""
    for a, b in zip(values, values[1:]):
        assert b in (a, a % 7 + 1), "SM0 ran a wrong word: %s" % values


@cocotb.test()
async def test_imem_write_while_running(dut):
    """WRITE_IMEM while both state machines of a block run new words every
    cycle: the write still lands (taking a port, so SM0 loses a cycle), and
    the running programs never see a wrong word."""
    await reset(dut)
    await load(dut, P.SM1, COUNT_LOOP, bank=1, run=False)
    await load(dut, P.SM0, COUNT_LOOP, bank=0, run=False)
    await cmd(dut, P.cmd_select(P.SM0 | P.SM1))
    await cmd(dut, P.cmd_ctrl(P.CTRL_SM_RST | P.CTRL_RUN))
    forced = []
    try:  # RTL only: count the writes that had to take a busy port
        fw = dut.user_project.blk0.imem.force_w
        wa = dut.user_project.blk0.imem.wA
        probe = cocotb.start_soon(trace(dut, 2000, lambda: int(fw.value) & int(wa.value)))
    except AttributeError:
        probe = None
    sampler = cocotb.start_soon(trace(dut, 2000))
    await cmd(dut, P.cmd_select(P.SM0))
    new = [P.set_(P.PINS, 0x1A), P.jmp(17)]
    await spi_write_imem(dut, 16, new)  # bank 0, words 16-17, beyond the loop
    values = await sampler
    check_count_trace(values)
    if probe is not None:
        forced = await probe
        assert sum(forced) == 2, "both words waited for a port and then took one: %d" % sum(forced)
        repeats = sum(a == b for a, b in zip(values, values[1:]))
        assert repeats == len(values) // 8 + 2 or repeats == len(values) // 8 + 3, \
            "one lost cycle per forced write: %d repeats" % repeats
    assert values.count(values[0]) < len(values), "SM0 stopped"
    # the new words are there: jump to them
    await cmd(dut, P.cmd_exec(P.jmp(16)))
    await ClockCycles(dut.clk, 4)
    assert uo(dut) == 0x1A


@cocotb.test()
async def test_imem_rewrite_current_word(dut):
    """Rewriting the word a state machine is sitting on (JMP to itself): it
    runs the new word on the next cycle."""
    await reset(dut)
    await load(dut, P.SM0, [P.set_(P.PINS, 0x05)] + [P.jmp(i) for i in range(1, 32)], bank=0)
    await ClockCycles(dut.clk, 4)
    await cmd(dut, P.cmd_exec(P.jmp(20)))        # park on word 20 (JMP 20)
    await ClockCycles(dut.clk, 4)
    assert uo(dut) == 0x05
    await spi_write_imem(dut, 20, [P.set_(P.PINS, 0x0C)])  # word 21 is still JMP 21
    await ClockCycles(dut.clk, 4)
    assert uo(dut) == 0x0C


# ---------------------------------------------------------------------------
# EXEC: one register per state machine, refused while one is pending
# ---------------------------------------------------------------------------


@cocotb.test()
async def test_exec_per_sm_handshake(dut):
    """SM0 and SM1 each hold a different pending EXEC (WAITs on global event
    flags); a third EXEC to SM0 is refused and reported; events release them
    one at a time; EXEC_STATUS clears the refusal."""
    await reset(dut)
    await cmd(dut, P.cmd_select(P.SM0))
    r = await cmd(dut, P.cmd_exec(P.wait_event(1, 0), check=True))
    assert r[3] == 0x01, "accepted, pending on SM0: %s" % r
    await cmd(dut, P.cmd_select(P.SM1))
    r = await cmd(dut, P.cmd_exec(P.wait_event(1, 1), check=True))
    assert r[3] == 0x03, r
    await cmd(dut, P.cmd_select(P.SM0))
    r = await cmd(dut, P.cmd_exec(P.set_(P.PINS, 0x00), check=True))
    assert r[1] == 0x03 and r[3] == 0x13, "refused on SM0: %s" % r
    assert uo(dut) == 0xFF, "the refused SET never ran"
    await cmd(dut, P.cmd_event(set_=0x01))      # releases SM0's WAIT (and takes the flag)
    await ClockCycles(dut.clk, 3)
    r = await cmd(dut, P.cmd_exec_status())
    assert r[1] == 0x12, "SM1 still pending, SM0's refusal reported: %s" % r
    r = await cmd(dut, P.cmd_exec_status())
    assert r[1] == 0x02, "refusals cleared: %s" % r
    r = await cmd(dut, P.cmd_exec(P.set_(P.PINS, 0x09), check=True))
    assert r[3] == 0x02, r
    await ClockCycles(dut.clk, 3)
    assert uo(dut) == 0x09
    await cmd(dut, P.cmd_event(set_=0x02))
    await ClockCycles(dut.clk, 3)
    assert (await cmd(dut, P.cmd_exec_status()))[1] == 0x00
    assert (await cmd(dut, P.cmd_event_read()))[1] == 0x00, "both WAITs took their flags"


# ---------------------------------------------------------------------------
# Event bus
# ---------------------------------------------------------------------------


async def start_all_waiting(dut, wait_word):
    """SM k: wait_word, then SET PINS 0 on its pin k (pin base k, OWNER pin k <- SM k)."""
    for k, sm in enumerate(SMS):
        await load(dut, sm, [wait_word, P.set_(P.PINS, 0), P.jmp(2)], bank=k & 1, base=k, run=False)
    await cmd(dut, P.cmd_owner(*P.owner_masks({0: 0, 1: 1, 2: 2, 3: 3})))
    await cmd(dut, P.cmd_select(P.SM_ALL))
    await cmd(dut, P.cmd_ctrl(P.CTRL_SM_RST | P.CTRL_RUN))


def assert_one_step(values, start, end, what):
    """values go from start straight to end in one cycle."""
    assert set(values) == {start, end} and values.index(end) > 0 and \
        values[values.index(end):] == [end] * (len(values) - values.index(end)), \
        "%s: %s" % (what, [hex(v) for v in values])


@cocotb.test()
async def test_event_starts_all_same_cycle(dut):
    """The host sets a global event flag; all four state machines (both
    blocks) leave WAIT 1 EV keep on the same clock edge, and the flag stays set."""
    await reset(dut)
    await start_all_waiting(dut, P.wait_event(1, 3, keep=True))
    await ClockCycles(dut.clk, 10)
    assert uo(dut) & 0x0F == 0x0F
    sampler = cocotb.start_soon(trace(dut, 400, lambda: uo(dut) & 0x0F))
    await cmd(dut, P.cmd_event(set_=1 << 3))
    assert_one_step(await sampler, 0x0F, 0x00, "pins 0-3")
    assert (await cmd(dut, P.cmd_event_read()))[1] == 0x08


@cocotb.test()
async def test_barrier(dut):
    """WAIT SYNC: the state machines reach the barrier at different times and
    all leave it on the same clock edge; SYNC reports who has arrived."""
    await reset(dut)
    await cmd(dut, P.cmd_sync(0xF))
    for k, sm in enumerate(SMS):  # SM k waits 4k + 2 cycles before the barrier
        prog = [P.set_(P.X, 2 * k), P.jmp(1, P.X_DEC, delay=1), P.wait_sync(),
                P.set_(P.PINS, 0), P.jmp(4)]
        await load(dut, sm, prog, bank=k & 1, base=k, run=False)
    await cmd(dut, P.cmd_owner(*P.owner_masks({0: 0, 1: 1, 2: 2, 3: 3})))
    await cmd(dut, P.cmd_select(P.SM0 | P.SM1 | P.SM2))
    await cmd(dut, P.cmd_ctrl(P.CTRL_SM_RST | P.CTRL_RUN))
    await ClockCycles(dut.clk, 40)
    r = await cmd(dut, P.cmd_sync(0xF))
    assert r[1] == 0x07, "SM0-2 arrived, SM3 not running: %s" % r
    assert uo(dut) & 0x0F == 0x0F
    await cmd(dut, P.cmd_select(P.SM3))
    sampler = cocotb.start_soon(trace(dut, 200, lambda: uo(dut) & 0x0F))
    await cmd(dut, P.cmd_ctrl(P.CTRL_SM_RST | P.CTRL_RUN))
    assert_one_step(await sampler, 0x0F, 0x00, "barrier release")
    assert (await cmd(dut, P.cmd_sync(0xF)))[1] == 0x00, "arrivals and releases consumed"


@cocotb.test()
async def test_event_between_blocks(dut):
    """A state machine in block 0 sets a global event flag that a state machine
    in block 1 waits on (WAIT 1 EV takes it)."""
    await reset(dut)
    await load(dut, P.SM2, [P.wait_event(1, 6), P.set_(P.PINS, 0x03), P.jmp(2)], bank=0)
    await cmd(dut, P.cmd_owner(0x00, 0xFF))  # every pin to SM2
    await ClockCycles(dut.clk, 10)
    assert uo(dut) == 0xFF
    await load(dut, P.SM0, [P.set_(P.X, 9), P.jmp(1, P.X_DEC), P.event(6), P.jmp(3)], bank=0)
    await ClockCycles(dut.clk, 20)
    assert uo(dut) == 0x03
    assert (await cmd(dut, P.cmd_event_read()))[1] == 0x00


@cocotb.test()
async def test_matcher_event_triggers_other_block(dut):
    """A matcher trip in block 0 (SM0 echoing host bytes) sets a global event
    flag, which starts a fault program on SM3 in block 1."""
    await reset(dut)
    await load(dut, P.SM3, [P.wait_event(1, 5), P.set_(P.PINS, 0x00), P.jmp(2)], bank=1)
    await cmd(dut, P.cmd_owner(0x00, 0xFF))
    await cmd(dut, P.cmd_owner(0xFF, 0xFF))  # every pin to SM3
    await load(dut, P.SM0, [P.pull(), P.mov(P.ISR, P.OSR), P.push(), P.jmp(0)], bank=0)
    await cmd(dut, P.cmd_matcher(event=5))
    await cmd(dut, P.cmd_rule(0, 0x42, trip=True))
    await spi_write_tx(dut, [0x41, 0x40])
    await ClockCycles(dut.clk, 20)
    assert uo(dut) == 0xFF, "no match yet"
    await spi_write_tx(dut, [0x42])
    await ClockCycles(dut.clk, 20)
    assert uo(dut) == 0x00
    assert await spi_read_rx(dut, 3) == [0x41, 0x40, 0x42]


@cocotb.test()
async def test_byte_channel_echo(dut):
    """SM0 echoes its TX FIFO into channel 2, SM3 echoes channel 2 into its RX
    FIFO: more bytes than the channel holds, in order, with blocking."""
    await reset(dut)
    echo = [P.pull(), P.mov(P.ISR, P.OSR), P.push(), P.jmp(0)]
    await load(dut, P.SM3, echo, bank=1, run=False)
    await cmd(dut, P.cmd_route(pull_ch=2))
    await load(dut, P.SM0, echo, bank=0, run=False)
    await cmd(dut, P.cmd_route(push_ch=2))
    data = list(range(0x30, 0x3C))
    await spi_write_tx(dut, data)
    await cmd(dut, P.cmd_select(P.SM0))
    await cmd(dut, P.cmd_ctrl(P.CTRL_RUN))
    await ClockCycles(dut.clk, 40)
    r = await cmd(dut, P.cmd_chan())
    assert r[1] == 0x4B, "channel 2 full, the others empty: %s" % r  # {full 0100, empty 1011}
    await cmd(dut, P.cmd_select(P.SM3))
    await cmd(dut, P.cmd_ctrl(P.CTRL_RUN))
    await ClockCycles(dut.clk, 80)
    assert await spi_read_rx(dut, len(data)) == data
    assert (await cmd(dut, P.cmd_chan()))[1] == 0x0F


@cocotb.test()
async def test_uart_bridge(dut):
    """Protocol to protocol without the host: UART_RX on SM0 (ui_in[0]) pushes
    into channel 0, UART_TX on SM2 (uo_out[4]) pulls from it, both unchanged."""
    await reset(dut)
    dut.ui_in.value = 1  # RX line idle high
    await load(dut, P.SM2, P.UART_TX, bank=0, base=4, run=False)
    await cmd(dut, P.cmd_route(pull_ch=0))
    await cmd(dut, P.cmd_ctrl(P.CTRL_SM_RST | P.CTRL_RUN))
    await load(dut, P.SM0, P.UART_RX, bank=0, run=False)
    await cmd(dut, P.cmd_route(push_ch=0))
    await cmd(dut, P.cmd_ctrl(P.CTRL_SM_RST | P.CTRL_RUN))
    await cmd(dut, P.cmd_owner(0x00, 0x10))  # pin 4 <- SM2
    mon = UartMonitor(dut.clk, lambda: (uo(dut) >> 4) & 1)
    cocotb.start_soon(mon.run())
    data = [0x55, 0xA3, 0x00, 0xFF, 0x7E]

    def set_rx(v):
        dut.ui_in.value = (int(dut.ui_in.value) & ~1) | (v & 1)

    await uart_send(dut.clk, set_rx, data, gap=5)
    await ClockCycles(dut.clk, 30 * P.BIT_CYCLES)
    assert mon.bytes == data and not mon.errors, (mon.bytes, mon.errors)


# ---------------------------------------------------------------------------
# ALU and SKIP
# ---------------------------------------------------------------------------

ALU_PROGRAM = [
    P.set_(P.X, 5),              # 0
    P.set_(P.Y, 3),              # 1
    P.add(P.X, P.Y),             # 2  X = 8
    P.mov(P.ISR, P.X), P.push(),  # 3-4  -> 8
    P.sub(P.X, P.Y),             # 5  X = 5
    P.mov(P.ISR, P.X), P.push(),  # 6-7  -> 5
    P.xor(P.X, P.Y),             # 8  X = 6
    P.or_(P.X, P.Y),             # 9  X = 7
    P.and_(P.X, P.Y),            # 10 X = 3
    P.mov(P.ISR, P.X), P.push(),  # 11-12 -> 3
    P.cmp(P.X, P.Y),             # 13 3 - 3: Z, C
    P.skip(P.SKIP_EQ),           # 14 taken
    P.set_(P.X, 0),              # 15 (skipped)
    P.inc(P.X),                  # 16 X = 4
    P.dec(P.Y),                  # 17 Y = 2
    P.cmp(P.Y, P.X),             # 18 2 - 4: borrow
    P.skip(P.SKIP_GE),           # 19 not taken
    P.set_(P.X, 9),              # 20 X = 9
    P.mov(P.ISR, P.X), P.push(),  # 21-22 -> 9
    P.set_(P.Y, 0),              # 23
    P.dec(P.Y),                  # 24 Y = 255, borrow (C = 0)
    P.skip(P.SKIP_LT),           # 25 taken
    P.set_(P.Y, 1),              # 26 (skipped)
    P.inc(P.Y),                  # 27 Y = 0: carry, zero
    P.skip(P.SKIP_GT),           # 28 not taken (C and Z)
    P.mov(P.ISR, P.Y), P.push(),  # 29-30 -> 0
    P.jmp(31),                   # 31
]


@cocotb.test()
async def test_alu_and_skip(dut):
    """ADD SUB XOR OR AND CMP INC DEC, and SKIP on equal / >= / < / >."""
    await reset(dut)
    assert len(ALU_PROGRAM) == 32
    await load(dut, P.SM0, ALU_PROGRAM, bank=0)
    await ClockCycles(dut.clk, 60)
    assert await spi_read_rx(dut, 5) == [8, 5, 3, 9, 0]


@cocotb.test()
async def test_alu_isr_osr(dut):
    """X op ISR, X op OSR, INC ISR / DEC OSR, and a loop counted up with CMP."""
    await reset(dut)
    prog = [
        P.set_osr(0x40),                 # 0 OSR = 0x40
        P.set_(P.X, 2),                  # 1
        P.mov(P.ISR, P.X),               # 2 ISR = 2
        P.add(P.X, P.ISR),               # 3 X = 4
        P.add(P.X, P.OSR),               # 4 X = 0x44
        P.inc(P.ISR),                    # 5 ISR = 3
        P.dec(P.OSR),                    # 6 OSR = 0x3F
        P.push(),                        # 7 -> 3
        P.mov(P.ISR, P.OSR), P.push(),   # 8-9 -> 0x3F
        P.mov(P.ISR, P.X), P.push(),     # 10-11 -> 0x44
        P.set_(P.X, 0), P.set_(P.Y, 12),  # 12-13 count X up to Y
        P.inc(P.X),                      # 14
        P.cmp(P.X, P.Y),                 # 15
        P.skip(P.SKIP_EQ),               # 16
        P.jmp(14),                       # 17
        P.mov(P.ISR, P.X), P.push(),     # 18-19 -> 12
        P.jmp(20),
    ]
    await load(dut, P.SM0, prog, bank=0)
    await ClockCycles(dut.clk, 120)
    assert await spi_read_rx(dut, 4) == [3, 0x3F, 0x44, 12]


# ---------------------------------------------------------------------------
# Serial CRC datapath
# ---------------------------------------------------------------------------


def crc_bits(width, poly, bits, init=0):
    c = init << (32 - width)
    p = poly << (32 - width)
    for b in bits:
        fb = b ^ (c >> 31)
        c = ((c << 1) & 0xFFFFFFFF) ^ (p if fb else 0)
    return c


@cocotb.test()
async def test_crc_serial_wide_feed(dut):
    """An 8-bit OUT PINS queues 7 CRC bits: the CRC comes out right, and a MOV
    from CRC right after it holds until they are in (the timer shows 10 cycles
    between its reads, 3 with nothing queued)."""
    await reset(dut)
    width, poly, _, _ = P.CRC_SMBUS8
    for c in P.cmd_crc(width, poly, 0, 0):
        await cmd(dut, c)
    prog = [
        P.set_(P.SET_CRC, P.CRC_RESTART | P.CRC_OUT),  # 0
        P.set_osr(0xA5),                               # 1
        P.in_(P.TIMER, 8),                             # 2 restart the timer
        P.out(P.PINS, 8),                              # 3 the CRC takes 8 bits
        P.mov(P.X, P.MOV_CRC),                         # 4 holds while 7 wait
        P.in_(P.TIMER, 8), P.push(),                   # 5-6 -> cycles since 2
        P.mov(P.ISR, P.X), P.push(),                   # 7-8 -> the CRC
        P.set_osr(0x5A),                               # 9
        P.out(P.PINS, 1), P.in_(P.TIMER, 8),            # 10-11
        P.mov(P.X, P.MOV_CRC), P.in_(P.TIMER, 8), P.push(),  # 12-14 -> 2 (no hold)
        P.mov(P.ISR, P.X), P.push(),                   # 15-16 -> the CRC
        P.jmp(17),
    ]
    await load(dut, P.SM0, prog, bank=0)
    await ClockCycles(dut.clk, 80)
    rx = await spi_read_rx(dut, 4)
    bits = [(0xA5 >> i) & 1 for i in range(8)]
    c1 = crc_bits(width, poly, bits) >> 24
    c2 = crc_bits(width, poly, bits + [0x5A & 1]) >> 24
    assert rx == [10, c1, 2, c2], [hex(v) for v in rx]


# ---------------------------------------------------------------------------
# Pins: side-set pin, input map, release while halted
# ---------------------------------------------------------------------------


@cocotb.test()
async def test_sideset_pin(dut):
    """PINCTL moves side-set from pin 1 to pin 5."""
    await reset(dut)
    await cmd(dut, P.cmd_select(P.SM0))
    await cmd(dut, P.cmd_pinctl(side_pin=5))
    prog = [P.jmp(1, side=0, delay=3), P.jmp(0, side=1, delay=3)]
    await load(dut, P.SM0, prog, bank=0)
    values = await trace(dut, 40)
    assert {v >> 5 & 1 for v in values} == {0, 1}, "pin 5 toggles"
    assert all(v & 0xDF == 0xDF for v in values), "nothing else moves (pin 1 included)"


@cocotb.test()
async def test_input_map(dut):
    """INMAP: state machine pin 0 reads physical pin 6 (not ui_in[0])."""
    await reset(dut)
    await cmd(dut, P.cmd_select(P.SM0))
    await cmd(dut, P.cmd_inmap([6, 1, 2, 3, 4, 5, 6, 7]))
    await cmd(dut, P.cmd_pinctl(in_map=True))
    await load(dut, P.SM0, [P.wait(1, 0), P.set_(P.PINS, 0x0A), P.jmp(2)], bank=0)
    dut.ui_in.value = 0x01
    await ClockCycles(dut.clk, 10)
    assert uo(dut) == 0xFF, "ui_in[0] is not state machine pin 0 any more"
    dut.ui_in.value = 0x40
    await ClockCycles(dut.clk, 10)
    assert uo(dut) == 0x0A


@cocotb.test()
async def test_release_on_halt(dut):
    """PINCTL release: a halted state machine lets go of its push-pull pad
    (uio[7]) and drives it again when it runs."""
    await reset(dut)
    await cmd(dut, P.cmd_pincfg(pin0=P.PAD_PP))
    await cmd(dut, P.cmd_select(P.SM0))
    await cmd(dut, P.cmd_pinctl(release_on_halt=True))
    await load(dut, P.SM0, [P.set_(P.PINDIRS, 1), P.set_(P.PINS, 1), P.jmp(2)], bank=0)
    await ClockCycles(dut.clk, 6)
    assert int(dut.uio_oe.value) >> 7 & 1 and int(dut.uio_out.value) >> 7 & 1
    await cmd(dut, P.cmd_ctrl(0))
    assert not int(dut.uio_oe.value) >> 7 & 1, "released while halted"
    await cmd(dut, P.cmd_ctrl(P.CTRL_RUN))
    await ClockCycles(dut.clk, 2)
    assert int(dut.uio_oe.value) >> 7 & 1, "drives again"
    await cmd(dut, P.cmd_pinctl(release_on_halt=False))
    await cmd(dut, P.cmd_ctrl(0))
    assert int(dut.uio_oe.value) >> 7 & 1, "without release a halted state machine keeps driving"
