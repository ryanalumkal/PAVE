# SPDX-License-Identifier: Apache-2.0
"""Randomized and corner-case tests checked cycle-by-cycle against pio_model.

Seed and length can be controlled from the environment:
  COCOTB_RANDOM_SEED=1234        reproduce a failing run
  PIO_RANDOM_PROGRAMS=1000       number of random programs
  PIO_STREAM_CYCLES=50000        length of the random instruction stream
"""

import os
import random
from collections import Counter, deque
from dataclasses import replace

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly, RisingEdge, Timer

from pio_model import (
    DMEM_SIZE,
    Dmem,
    OP_PUSH,
    IN_SRCS,
    MOV_DESTS,
    MOV_OPS,
    MOV_SRCS,
    OP_IN,
    OP_IRQ,
    OP_JMP,
    OP_MOV,
    OP_OUT,
    OP_SET,
    OP_WAIT,
    OUT_DESTS,
    PioModel,
    PioState,
    coverage_goals,
    coverage_report,
    disasm,
    encode,
    ds,
    encode_mov,
    od_drive,
)

UIO_OE_HOST = 0b0111_0100
STATE_REGS = ("x", "y", "isr", "osr")


def sm(dut):
    return dut.user_project.blk0.sm0


def imem_depth(dut):
    return 32  # SM0 runs bank 0: words 0-31


def poke_imem(dut, addr, word):
    """Backdoor write of block 0's IMEM word addr. The memory reads
    synchronously, so a word a port is showing (the one SM0 runs now) is also
    updated in that port's output register."""
    f = dut.user_project.blk0.imem
    try:
        mem, qA, qB = f.mem, f.qA, f.qB  # behavioural dual-port RAM
    except AttributeError:
        # IMEM_SRAM: the IHP macro model's array and port output registers
        core = f.sram.i_SRAM_2P_behavioral_bm_bist
        mem, qA, qB = core.mem_arr, core.dr_a_r, core.dr_b_r
    mem[addr].value = word
    if _int(f.sa0) == addr:
        qA.value = word
    if _int(f.sa1) == addr:
        qB.value = word


def _int(handle):
    try:
        return int(handle.value)
    except ValueError:
        return None  # X/Z


def dut_state(dut):
    s = sm(dut)
    return PioState(
        pc=_int(s.pc),
        x=_int(s.x),
        y=_int(s.y),
        isr=_int(s.isr),
        osr=_int(s.osr),
        pins_out=_int(dut.uo_out),
        pins_oe=_int(s.pins_oe),
        isr_count=_int(s.isr_count),
        osr_count=_int(s.osr_count),
        delay_cnt=_int(s.delay_cnt),
        bc_phase=_int(s.bc_phase),
        bc_pending=_int(s.bc_pending),
        bc_last=_int(s.bc_last),
        crc=_int(s.crc),
        crc_feed=_int(s.crc_feed),
        irq=_int(dut.user_project.blk0.irq),
        bank=_int(s.bank),
        crc_sel=_int(s.crc_sel),
        link=_int(s.link),
        lfsr=_int(s.lfsr),
        tmr=_int(s.tmr),
        tmr_cnt=_int(s.tmr_cnt),
        mt_idx=_int(s.mt_idx),
        mt_hits=_int(s.mt_hits),
        mt_seen=_int(s.mt_seen),
        flag_z=_int(s.flag_z),
        flag_c=_int(s.flag_c),
        crc_q=_int(s.crc_q),
        crc_qn=_int(s.crc_qn),
        ev=_int(dut.user_project.bus.ev),
        sync_arr=_int(dut.user_project.bus.arrived) & 1 if _int(dut.user_project.bus.arrived) is not None else None,
        sync_rel=_int(dut.user_project.bus.released) & 1 if _int(dut.user_project.bus.released) is not None else None,
        mem_rv=_int(dut.user_project.data_mem.rvalid) & 1 if _int(dut.user_project.data_mem.rvalid) is not None else None,
        **{f: _int(getattr(s, f)) for f in (
            "lc_rx", "lc_tx", "lc_tx_lvl", "lc_tx_last", "lc_rx_prev", "lc_rx_last",
            "lc_rx_bit", "lc_err", "lc_tx_run", "lc_rx_run",
            "edge_last", "tmo_on", "t_flag", "tmo_cnt", "tmo_pc",
            "rx_cnt", "rx_mark", "rx_wrapped", "tx_cnt", "tx_mark",
            "wb_valid", "wb_addr", "wb_data", "pf_full", "pf_bad", "pf_q",
            "ld_pend", "ld_valid", "rd_is_ld", "ld_addr", "ld_data")},
    )


def init_dmem(dut, rng):
    """Random data memory contents, in the DUT and in a Dmem the models of this
    test share (the memory keeps its contents through reset, like the RTL)."""
    dmem = Dmem()
    for a in range(DMEM_SIZE):
        dmem.mem[a] = rng.getrandbits(8)
    dm = dut.user_project.data_mem
    try:
        mem = dm.mem  # behavioural byte array
    except AttributeError:
        # DMEM_SRAM: the IHP macro model's 1024 x 16 words, odd bytes in the high lane
        words = dm.sram.i_SRAM_1P_behavioral_bm_bist.memory
        for w in range(DMEM_SIZE // 2):
            words[w].value = dmem.mem[2 * w] | (dmem.mem[2 * w + 1] << 8)
    else:
        for a in range(DMEM_SIZE):
            mem[a].value = dmem.mem[a]
    return dmem


def interesting_byte(rng):
    return rng.choice([0x00, 0xFF, 0x80, 0x01, rng.getrandbits(8), rng.getrandbits(8)])


class Scoreboard:
    """Compares DUT and model after every edge; dumps a trace on mismatch."""

    def __init__(self, dut, model, label, history=12):
        self.dut = dut
        self.model = model
        self.label = label
        self.history = deque(maxlen=history)
        self.cycle = 0

    def check(self, before, instr, ui_in):
        expected = self.model.state
        got = dut_state(self.dut)
        self.history.append((self.cycle, before.pc, instr, ui_in, replace(expected), got))
        self.cycle += 1

        problems = [f"{name}: model={exp:#04x} dut={act if act is None else hex(act)}"
                    for name, exp, act in expected.diff(got)]
        if _int(sm(self.dut).running) != int(self.model.running):
            problems.append(f"running: model={int(self.model.running)} dut={_int(sm(self.dut).running)}")
        expected_oe = UIO_OE_HOST | (0x80 if od_drive(expected) else 0)
        if int(self.dut.uio_oe.value) != expected_oe:
            problems.append(f"uio_oe: model={expected_oe:#04x} dut={int(self.dut.uio_oe.value):#04x}")
        if int(self.dut.uio_out.value) & ~UIO_OE_HOST & 0xFF:
            problems.append(f"uio_out drives input pins: {int(self.dut.uio_out.value):#04x}")
        if problems:
            if os.environ.get("PIO_DEBUG_FIFO"):
                f = self.dut.user_project.blk0.sm0.rx_fifo
                problems.append("rtl rx wr=%s rd=%s wr_mark=%s; model rx wr=%d rd=%d wr_mark=%d txn=%d" % (
                    f.wr_ptr.value, f.rd_ptr.value, f.wr_mark.value, self.model.rx_fifo.wr,
                    self.model.rx_fifo.rd, self.model.rx_fifo.wr_mark, self.model.txn))
            raise AssertionError(self.report(problems))

    def report(self, problems):
        lines = [
            f"[{self.label}] mismatch after cycle {self.cycle - 1} "
            f"(seed {cocotb.RANDOM_SEED}): " + "; ".join(problems),
            "Recent history (state shown is AFTER the edge):",
        ]
        for cyc, pc, instr, ui, exp, got in self.history:
            mark = "  <-- mismatch" if exp.diff(got) else ""
            lines.append(f"  cyc {cyc:5d} pc={pc:2d} {instr:04x} {disasm(instr):<22} ui={ui:02x}{mark}")
            lines.append(f"      model: {exp}")
            if exp.diff(got):
                lines.append(f"      dut:   {got}")
        return "\n".join(lines)


async def start_clock(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0x01  # SPI cs_n high (deselected)


async def reset_and_load(dut, program, depth):
    """Hold reset, deposit IMEM directly (unwritten words are JMP-to-self)."""
    await FallingEdge(dut.clk)
    dut.rst_n.value = 0
    for addr in range(8 * depth):  # every bank: far jumps can reach them all
        word = program[addr] if addr < len(program) else (addr & 0x1F)
        poke_imem(dut, addr, word)
    await ClockCycles(dut.clk, 2)


def deposit(dut, model, name, value):
    getattr(sm(dut), name).value = value
    setattr(model.state, name, value)
    # Keep shift counts coherent with side-loaded register values
    if name == "osr":
        count = 8 if value else 0
        sm(dut).osr_count.value = count
        model.state.osr_count = count
    elif name == "isr":
        count = 8 if value else 0
        sm(dut).isr_count.value = count
        model.state.isr_count = count


async def release_reset(dut, model, rng, randomize_state):
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    sm(dut).running.value = 1
    model.reset()
    if randomize_state:
        for name in STATE_REGS:
            deposit(dut, model, name, interesting_byte(rng))
        if rng.random() < 0.25:  # start with the timeout run out: stalls give up
            deposit(dut, model, "t_flag", 1)
    randomize_host_regs(dut, model, rng)


def randomize_host_regs(dut, model, rng):
    """Random CRC, line coder and bit clock setup (host registers), in the DUT and
    the model alike, so SET CRC / SET LINE / WAIT BIT and IN / OUT PINS exercise them."""
    blk = dut.user_project.blk0  # the CRC setup is the block's, shared by its state machines
    for name in ("crc_poly", "crc_init", "crc_check"):
        value = rng.getrandbits(32)
        getattr(blk, name).value = value
        setattr(model, name, value)
    for name in ("crc_poly_b", "crc_init_b", "crc_check_b"):
        value = rng.getrandbits(16)
        getattr(blk, name).value = value
        setattr(model, name, value)
    # Random line coder setup, with short bits and runs so stuffing happens often
    linecfg = rng.getrandbits(12)
    if rng.random() < 0.75:  # mostly stuffing on, with short runs
        linecfg = (linecfg | 1 << 6) & ~0x700 | (rng.choice([0, 1, 2, 3, 6]) << 8)
    sm(dut).linecfg.value = linecfg
    model.linecfg = linecfg
    bitdiv = rng.choice([6, 9, 12, 40, 40])
    sm(dut).bitdiv.value = bitdiv
    model.bitdiv = bitdiv
    bitcfg = rng.getrandbits(4)
    sm(dut).bitcfg.value = bitcfg
    model.bitcfg = bitcfg
    txn = rng.getrandbits(1)
    sm(dut).txn.value = txn
    model.txn = txn
    randomize_aux(dut, model, rng)
    randomize_dmem_regs(dut, model, rng)


def randomize_dmem_regs(dut, model, rng):
    """Random data memory buffers (often routed, small so they fill and empty,
    sometimes rings), WRAP and timeout setup. Written straight into the
    registers, in the DUT and the model alike, so the counts carry on as they
    are, as in the RTL."""
    regs = {
        "route": (0x08 if rng.random() < 0.6 else 0) | (0x80 if rng.random() < 0.5 else 0),
        "rx_base": rng.choice([0, 1, rng.randrange(DMEM_SIZE), DMEM_SIZE - 2]),
        "rx_len": rng.choice([1, 2, 3, rng.randint(1, 12), 0]),
        "rx_ring": int(rng.random() < 0.3),
        "tx_base": rng.choice([0, 1, rng.randrange(DMEM_SIZE), DMEM_SIZE - 2]),
        "tx_len": rng.choice([1, 2, 3, rng.randint(1, 12), 0]),
        "tx_ring": rng.getrandbits(1),
        "wrap_en": int(rng.random() < 0.3),
        "wrap_bot": rng.randrange(8),
        "wrap_top": rng.randrange(4, 32),
        "tmo_lim": rng.choice([0, 1, 2, rng.randint(1, 40), rng.randint(1, 300)]),
        "tmo_pre": rng.choice([0, 0, 0, 1, 3]),
    }
    for name, value in regs.items():
        getattr(sm(dut), name).value = value
        setattr(model, name, value)


def randomize_aux(dut, model, rng):
    """Random seed, RAND mask, jitter, timer prescaler and matcher rules. The
    rules use loose masks and positions so they hit often, and chain and trip
    often; the matcher halts now and then (resume_if_halted restarts it)."""
    lfsr = rng.getrandbits(16) or 1
    sm(dut).lfsr.value = lfsr
    model.state.lfsr = lfsr
    mt_val = mt_mask = mt_rcfg = 0
    for r in range(4):
        value = interesting_byte(rng)
        mask = rng.choice([0x00, 0x00, 0xFF, 0x0F, 0x80, rng.getrandbits(8)])
        pos = rng.choice([15, 15, 0, 1, 2, rng.getrandbits(4)])
        rc = (int(rng.random() < 0.85) << 6) | (rng.getrandbits(1) << 5) | (rng.getrandbits(1) << 4) | pos
        mt_val |= value << (8 * r)
        mt_mask |= mask << (8 * r)
        mt_rcfg |= rc << (7 * r)
    regs = {
        "rand_mask": rng.choice([0xFF, 0x01, 0x03, rng.getrandbits(8)]),
        "jit_mask": rng.choice([0, 0, 0, rng.randint(1, 7)]),
        "tmr_pre": rng.choice([0, 0, 1, 2, rng.randrange(8)]),
        "mt_cfg": (int(rng.random() < 0.3) << 3) | rng.getrandbits(3) | (rng.getrandbits(2) << 4),
        "mt_val": mt_val,
        "mt_mask": mt_mask,
        "mt_rcfg": mt_rcfg,
    }
    for name, value in regs.items():
        getattr(sm(dut), name).value = value
        setattr(model, name, value)
    # side-set pin (PINCTL[2:0], mostly the default pin 1) and the barrier
    # mask (SM0 in it, so WAIT SYNC releases, or not, so it stalls)
    side_pin = rng.choice([1, 1, rng.randrange(8)])
    sm(dut).pinctl.value = side_pin
    model.side_pin = side_pin
    sync_mask = rng.choice([1, 1, 0, 3])
    dut.user_project.spi.sync_mask.value = sync_mask
    model.sync_mask = sync_mask


def resume_if_halted(dut, model):
    """A matcher trip with halt on stops the state machine (checked by the
    scoreboard); start it again, as the host would with CTRL."""
    if not model.running:
        sm(dut).running.value = 1
        model.running = True


async def clock_and_check(dut, model, sb, ui_in, uio7=None):
    """Drive ui_in and uio_in[7] (caller is in the falling-edge half), clock once, compare.

    uio7 defaults to the inverse of ui_in[0], so a read of pin 0 shows which source was used.
    """
    if uio7 is None:
        uio7 = (~ui_in) & 1
    dut.ui_in.value = ui_in
    dut.uio_in.value = 0x01 | (uio7 << 7)  # keep SPI cs_n high
    before = replace(model.state)
    await RisingEdge(dut.clk)
    await ReadOnly()
    instr = model.step(ui_in, uio7)
    sb.check(before, instr, ui_in)


# ---------------------------------------------------------------------------
# Random programs: realistic loops built from implemented instructions
# ---------------------------------------------------------------------------


def random_instr(rng, n):
    op = rng.choices(
        [OP_JMP, OP_WAIT, OP_IN, OP_OUT, OP_MOV, OP_SET, OP_IRQ, OP_PUSH, "EXT"],
        weights=[3, 2, 3, 3, 3, 3, 2, 2, 2],
    )[0]
    # Mostly short or no delays so programs still make progress in 64 cycles
    delay = ds(rng.choice([0, 0, 0, 1, rng.randrange(8)]), rng.choice([None, None, 0, 1]))
    count = rng.choice([0, rng.randint(1, 8), rng.randint(1, 8), rng.randint(9, 31)])
    if op == "EXT":  # extension instructions: PUSH / PULL encoding with bit 4 set
        xop = rng.choices(range(8), weights=[2, 2, 3, 1, 1, 2, 2, 3])[0]
        arg = rng.getrandbits(4)
        if xop == 2:
            arg = int(rng.random() < 0.8)  # mostly arm
        return encode(OP_PUSH, xop, 16 | arg, delay)
    if op == OP_JMP:
        return encode(OP_JMP, rng.randrange(8), rng.randrange(n), delay)
    if op == OP_WAIT:
        if rng.random() < 0.3:  # WAIT IRQ on flags 0-1, which the IRQs below set
            return encode(OP_WAIT, (rng.getrandbits(1) << 2) | 2, rng.randrange(2), delay)
        return encode(OP_WAIT, rng.getrandbits(3), rng.getrandbits(5), delay)
    if op == OP_IN:
        return encode(OP_IN, rng.randrange(8), count, delay)
    if op == OP_OUT:
        dest = rng.choice([d for d in range(8) if OUT_DESTS[d] != "PC"])
        return encode(OP_OUT, dest, count, delay)
    if op == OP_MOV:
        if rng.random() < 0.15:  # MOV Y, X, so JMP X!=Y sometimes falls through
            return encode_mov(2, 1, 0, delay)
        if rng.random() < 0.3:  # ALU: MOV destination 4, [4:2] op, [1:0] operands
            return encode_mov(4, rng.getrandbits(3), rng.getrandbits(2), delay)
        dest = rng.choice([d for d in range(8) if MOV_DESTS[d] != "PC"])
        return encode_mov(dest, rng.randrange(8), rng.randrange(4), delay)
    if op == OP_PUSH:  # mostly non-blocking (the RX FIFO is never read here), IfFull sometimes;
        # blocking PUSH / PULL now and then, which the timeout or the buffers release
        if rng.random() < 0.2:
            return encode(OP_PUSH, rng.choice([1, 5]), 0, delay)
        if rng.random() < 0.3:  # PULL: from the TX buffer when routed
            return encode(OP_PUSH, rng.choice([4, 6]), 0, delay)
        return encode(OP_PUSH, rng.choice([0, 0, 2]), 0, delay)
    if op == OP_IRQ:
        if rng.random() < 0.3:  # SKIP cond (bits 7:5 = 111), or on the timeout (bit 3)
            return encode(OP_IRQ, 0b111, rng.choice([rng.randrange(8), rng.randrange(8), 8, 9]), delay)
        if rng.random() < 0.2:  # a global event flag (index[4])
            return encode(OP_IRQ, rng.getrandbits(1) << 1, 16 | rng.randrange(8), delay)
        if rng.random() < 0.3:  # CALL / RET (bit 7 set)
            return encode(OP_IRQ, 0b100 | (rng.getrandbits(1) << 1), rng.randrange(n), delay)
        # IRQ SET / CLEAR, mostly on flags 0-1, which the WAIT IRQs above use
        clear = rng.random() < 0.25  # mostly SET, so WAIT 1 IRQ finds flags to take
        return encode(OP_IRQ, (clear << 1) | rng.getrandbits(1), rng.choice([0, 1, 0, 1, 2, 3]), delay)
    if rng.random() < 0.3:  # SET LINE, often transmitting, so the line coder gets exercised
        return encode(OP_SET, 5, rng.getrandbits(5) | (rng.getrandbits(1) << 1), delay)
    return encode(OP_SET, rng.randrange(8), rng.getrandbits(5), delay)


def random_program(rng, depth, lead=()):
    """A random program; `lead` (if any) replaces its first words, so they run first."""
    n = rng.randint(max(2, len(lead) + 1), depth)
    body = [random_instr(rng, n) for _ in range(n - 1)]
    if n >= 5 and rng.random() < 0.5:
        # snippets for goals random code rarely reaches
        f = rng.randrange(4)
        snippet = rng.choice([
            # IRQ SET f; WAIT 1 IRQ f (it releases); MOV X, ?status f (each flag's status)
            [encode(OP_IRQ, 0, f, 0), encode(OP_WAIT, 0b100 | 2, f, 0), encode_mov(1, f, 3, 0)],
            # MOV Y, X; JMP X!=Y (not taken)
            [encode_mov(2, 1, 0, 0), encode(OP_JMP, 5, rng.randrange(n), 0)],
            # an ALU operation, then SKIP on its flags (or ALWAYS / NEVER)
            [encode_mov(4, rng.getrandbits(3), rng.getrandbits(2), 0),
             encode(OP_IRQ, 0b111, rng.randrange(8), 0)],
            # the CRC takes OUT PINS bits; an 8-bit OUT queues 7, so MOV X, CRC holds
            [encode(OP_SET, 3, 0b00011, 0), encode(OP_OUT, 0, 8, 0), encode_mov(1, 5, 0, 0)],
            # STORE then LOAD the same byte (the write buffer drains first)
            [encode(OP_PUSH, 6, 16 | rng.getrandbits(2), 0), encode(OP_PUSH, 5, 16 | rng.getrandbits(2), 0)],
            # TMO, then a wait that the timeout ends, then SKIP on it
            [encode(OP_PUSH, 2, 17, 0), encode(OP_WAIT, 0b011, 0, 0), encode(OP_IRQ, 0b111, 8 | rng.getrandbits(1), 0)],
            # TMO; IRQ SET f; WAIT 0 IRQ f (stalls on the set flag until the timeout);
            # then SKIP Z
            [encode(OP_PUSH, 2, 17, 0), encode(OP_IRQ, 0, f, 0), encode(OP_WAIT, 2, f, 0),
             encode(OP_IRQ, 0b111, 0, 0)],
            # WAIT ANY on the pins in X
            [encode(OP_SET, 1, rng.getrandbits(5), 0), encode(OP_PUSH, 1, 16 | rng.choice([1, 2]), 0)],
            # back-to-back STOREs: the second waits for the write buffer
            [encode(OP_PUSH, 6, 16 | 1, 0), encode(OP_PUSH, 6, 16 | 1, 0)],
            # TMO, then blocking PUSHes until the buffer / FIFO fills and the timeout ends them
            [encode(OP_PUSH, 2, 17, 0), encode(OP_PUSH, 1, 0, 0), encode(OP_PUSH, 1, 0, 0),
             encode(OP_PUSH, 1, 0, 0)],
        ])
        i = rng.randrange(n - len(snippet))
        body[i:i + len(snippet)] = snippet
    body[:len(lead)] = lead
    return body + [encode(OP_JMP, 0, rng.randrange(n))]


@cocotb.test()
async def test_random_programs(dut):
    """Constrained-random programs with random ui_in and periodic OSR refills."""
    await start_clock(dut)
    rng = random.Random(cocotb.RANDOM_SEED)
    depth = imem_depth(dut)
    n_programs = int(os.environ.get("PIO_RANDOM_PROGRAMS", 300))
    coverage = Counter()
    dmem = init_dmem(dut, rng)

    for i in range(n_programs):
        # every SKIP condition, from the start of a few programs: random code
        # alone reaches some of them too rarely to count on
        lead = ()
        if i < 32:
            lead = (encode_mov(4, rng.getrandbits(3), rng.getrandbits(2), 0),
                    encode(OP_IRQ, 0b111, i % 8, 0))
        program = random_program(rng, depth, lead)
        model = PioModel(imem_depth=depth, dmem=dmem)
        model.load(program)
        await reset_and_load(dut, program, depth)
        await release_reset(dut, model, rng, randomize_state=True)
        sb = Scoreboard(dut, model, f"program {i}")
        for cyc in range(64):
            if cyc:
                await FallingEdge(dut.clk)
                resume_if_halted(dut, model)
                if rng.random() < 0.15:
                    deposit(dut, model, "osr", interesting_byte(rng))  # stand-in for PULL
            await clock_and_check(dut, model, sb, rng.getrandbits(8))
        coverage += model.coverage

    report, missed = coverage_report(
        coverage, coverage_goals(include_out_pc=False, include_mov_pc=False, include_ext=True)
    )
    dut._log.info(report)
    assert not missed, f"coverage holes: {missed}"


# ---------------------------------------------------------------------------
# Random instruction stream: any 16-bit word at the current PC every cycle
# ---------------------------------------------------------------------------


def keeps_pc_in_imem(model, word):
    for ui_in in (0x00, 0xFF):
        trial = PioModel(imem_depth=model.imem_depth, state=replace(model.state), imem=list(model.imem),
                         sync=list(model.sync))
        trial.imem[model.pc_addr] = word
        trial.step(ui_in, ~ui_in & 1)
        if trial.state.pc >= model.imem_depth:
            return False
    return True


async def run_stream(dut, rng, words, cycles, label, refill_p=0.2):
    """Each cycle, write the next word at the current PC and execute it.

    Words that would take PC past IMEM are retried after a JMP elsewhere
    (up to 4 times) so directed sweeps don't silently lose entries.
    """
    depth = imem_depth(dut)
    model = PioModel(imem_depth=depth, dmem=init_dmem(dut, rng))
    await reset_and_load(dut, [], depth)
    await release_reset(dut, model, rng, randomize_state=True)
    sb = Scoreboard(dut, model, label)
    pending, retries = None, 0
    for cyc in range(cycles):
        if cyc:
            await FallingEdge(dut.clk)
            resume_if_halted(dut, model)
            for name in STATE_REGS:
                if rng.random() < refill_p:
                    deposit(dut, model, name, interesting_byte(rng))
            if rng.random() < 1 / 100:  # often enough that the matcher goals all get hit
                randomize_host_regs(dut, model, rng)
        if model.state.delay_cnt:
            # Nothing issues this cycle, so don't spend a word on it
            await clock_and_check(dut, model, sb, interesting_byte(rng))
            continue
        if pending is None:
            pending = next(words, None)
            if pending is None:
                break
            retries = 0
        if keeps_pc_in_imem(model, pending):
            word, pending = pending, None
        else:
            word = encode(OP_JMP, 0, rng.randrange(depth // 2))
            retries += 1
            if retries > 4:
                pending = None
        poke_imem(dut, model.pc_addr, word)
        model.imem[model.pc_addr] = word
        await clock_and_check(dut, model, sb, interesting_byte(rng))
    return model


def random_words(rng):
    """Uniform 16-bit words, plus extra bit clock WAITs: a WAIT 1 BIT only stalls
    shortly after a WAIT 0 BIT (or another WAIT 1 BIT) drops the held strobe."""
    while True:
        r = rng.random()
        if r < 1 / 16:
            yield encode(OP_WAIT, (rng.getrandbits(1) << 2) | 1, rng.getrandbits(5), rng.getrandbits(5))
        elif r < 2 / 16:  # SET LINE (line coder on/off) and 1-bit IN/OUT PINS through it
            yield encode(OP_SET, 5, rng.getrandbits(5), rng.getrandbits(5))
        elif r < 4 / 16:
            yield encode(rng.choice([OP_IN, OP_OUT]), 0, 1, rng.getrandbits(5))
        elif r < 5 / 16:  # an ALU operation, then SKIP on its flags
            yield encode_mov(4, rng.getrandbits(3), rng.getrandbits(2), rng.getrandbits(5))
            yield encode(OP_IRQ, 0b111, rng.randrange(8), rng.getrandbits(5))
        elif r < 6 / 16:  # the CRC takes OUT PINS bits; MOV X, CRC right after holds
            yield encode(OP_SET, 3, 0b00011, 0)
            yield encode(OP_OUT, 0, 8, 0)
            yield encode_mov(1, 5, 0, 0)
        elif r < 7 / 16:  # SET X / Y, 0; then JMP !X / !Y is taken
            reg = rng.choice([1, 2])
            yield encode(OP_SET, reg, 0, 0)
            yield encode(OP_JMP, 2 * reg - 1, rng.getrandbits(5), 0)
        else:
            yield rng.getrandbits(16)


@cocotb.test()
async def test_random_instruction_stream(dut):
    """Fully random instruction words (all opcodes and fields) vs. the model."""
    await start_clock(dut)
    rng = random.Random(cocotb.RANDOM_SEED + 1)
    cycles = int(os.environ.get("PIO_STREAM_CYCLES", 20000))
    model = await run_stream(dut, rng, random_words(rng), cycles, "stream")

    report, missed = coverage_report(model.coverage, coverage_goals(include_unimplemented=True))
    dut._log.info(report)
    assert not missed, f"coverage holes: {missed}"


# ---------------------------------------------------------------------------
# Corner cases
# ---------------------------------------------------------------------------


@cocotb.test()
async def test_in_out_every_count(dut):
    """Every IN source and OUT destination with every bit count 0..31."""
    await start_clock(dut)
    rng = random.Random(cocotb.RANDOM_SEED + 2)
    sweep = [encode(OP_IN, src, n) for src in range(len(IN_SRCS)) for n in range(32)]
    sweep += [encode(OP_OUT, dest, n) for dest in range(len(OUT_DESTS)) if OUT_DESTS[dest] != "PC" for n in range(32)]
    model = await run_stream(dut, rng, iter(sweep), 4 * len(sweep), "in/out sweep", refill_p=1.0)

    executed = sum(model.coverage[("IN", s)] for s in IN_SRCS) + sum(model.coverage[("OUT", d)] for d in OUT_DESTS)
    assert executed == len(sweep), f"only {executed}/{len(sweep)} sweep instructions executed"


@cocotb.test()
async def test_mov_every_combo(dut):
    """Every MOV dest × src × op (excluding dest PC to keep PC in IMEM)."""
    await start_clock(dut)
    rng = random.Random(cocotb.RANDOM_SEED + 4)
    sweep = [
        encode_mov(dest, src, op)
        for dest in range(len(MOV_DESTS))
        if MOV_DESTS[dest] != "PC"
        for src in range(len(MOV_SRCS))
        for op in range(len(MOV_OPS))
    ]
    model = await run_stream(dut, rng, iter(sweep), 4 * len(sweep), "mov sweep", refill_p=1.0)

    executed = sum(model.coverage[("MOV", d)] for d in MOV_DESTS if d != "PC")
    assert executed == len(sweep), f"only {executed}/{len(sweep)} MOV sweep instructions executed"
    assert all(model.coverage[("MOV_SRC", s)] for s in MOV_SRCS)
    assert all(model.coverage[("MOV_OP", o or "NONE")] for o in MOV_OPS)


@cocotb.test()
async def test_async_reset_mid_program(dut):
    """rst_n asserted between clock edges clears state immediately; program restarts at 0."""
    await start_clock(dut)
    rng = random.Random(cocotb.RANDOM_SEED + 3)
    depth = imem_depth(dut)

    dmem = init_dmem(dut, rng)
    for i in range(20):
        program = random_program(rng, depth)
        model = PioModel(imem_depth=depth, dmem=dmem)
        model.load(program)
        await reset_and_load(dut, program, depth)
        await release_reset(dut, model, rng, randomize_state=True)
        sb = Scoreboard(dut, model, f"reset program {i}")
        for cyc in range(rng.randint(3, 30)):
            if cyc:
                await FallingEdge(dut.clk)
            await clock_and_check(dut, model, sb, rng.getrandbits(8))

        await Timer(rng.randint(1, 4), unit="ns")  # between edges, not on one
        dut.rst_n.value = 0
        await Timer(1, unit="ns")
        await ReadOnly()
        got = dut_state(dut)
        assert not got.diff(PioState()), f"async reset did not clear state: {got}"
        # hold reset over one clock edge: the instruction memory reads
        # synchronously, so it fetches the reset word on an edge in reset
        await RisingEdge(dut.clk)

        await release_reset(dut, model, rng, randomize_state=False)
        sb.history.clear()
        for cyc in range(30):
            if cyc:
                await FallingEdge(dut.clk)
            await clock_and_check(dut, model, sb, rng.getrandbits(8))
