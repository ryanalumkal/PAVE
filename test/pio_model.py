# SPDX-License-Identifier: Apache-2.0
"""Cycle-accurate Python reference model of the PIO state machine in src/project.v.

One instruction executes per clock edge. The model mirrors the RTL's current
semantics (no delay/side-set; 8-bit ISR/OSR; 16-deep TX/RX FIFOs).
Deviations from the RP2040 PIO are listed in DEVIATIONS so they stay visible.
"""

from collections import Counter, deque
from dataclasses import dataclass, field, fields, replace

OP_JMP, OP_WAIT, OP_IN, OP_OUT, OP_PUSH, OP_MOV, OP_IRQ, OP_SET = range(8)
OP_NAMES = ["JMP", "WAIT", "IN", "OUT", "PUSH", "MOV", "IRQ", "SET"]
UNIMPLEMENTED_OPS = ()

JMP_CONDS = ["", "!X", "X--", "!Y", "Y--", "X!=Y", "PIN0", "PIN1"]
IN_SRCS = ["PINS", "X", "Y", "NULL", "TIMER", "RAND", "ISR", "OSR"]
OUT_DESTS = ["PINS", "X", "Y", "NULL", "PINDIRS", "PC", "ISR", "EXEC"]
SET_DESTS = ["PINS", "X", "Y", "CRC", "PINDIRS", "LINE", "FIFO", "OSR"]
MOV_SRCS = ["PINS", "X", "Y", "NULL", "CRC_OK", "CRC", "ISR", "OSR"]
MOV_DESTS = ["PINS", "X", "Y", "FRAME", "ALU", "PC", "ISR", "OSR"]
MOV_OPS = ["", "~", "::", "?"]  # ? = status bit (STATUS_SRCS)
STATUS_SRCS = ["IRQ0", "IRQ1", "IRQ2", "IRQ3", "TXEMPTY", "RXFULL", "OSREMPTY", "ISR==OSR"]
# ALU (MOV destination 4): [4:2] operation, [1:0] operands
ALU_OPS = ["ADD", "SUB", "AND", "OR", "XOR", "CMP", "INC", "DEC"]
ALU_FORMS = ["X,Y", "Y,X", "X,ISR", "X,OSR"]   # binary: d = d op s
ALU_TARGETS = ["X", "Y", "ISR", "OSR"]         # INC / DEC
SKIP_CONDS = ["Z", "!Z", "C", "!C", "GT", "LE", "ALWAYS", "NEVER"]
SKIP_TMO = ["T", "!T"]  # SKIP with bit 3 set: the timeout
# Extension instructions: PUSH / PULL encoding with bit 4 set, [7:5] op, [3:0] arg
EXT_OPS = ["WAIT_EDGE", "WAIT_ANY", "TMO", "TIME16", "MATCH", "LOAD", "STORE", "PEEK"]
ANY_SRCS = ["EV", "PINS_HI", "PINS_LO", "IRQ"]
DMEM_SIZE = 2048

FIFO_DEPTH = 16

DEVIATIONS = [
    "JMP X--/Y-- does not decrement when the register is already 0 (RP2040 wraps to all-ones)",
    "JMP conditions 6/7 are PIN0/PIN1 (jump if pin 0/1 is high); RP2040 has PIN (configurable pin) and !OSRE"
    "WAIT sources: 0 GPIO pin[index[2:0]], 1 BIT (the bit clock; RP2040 has none), 2 IRQ flag "
    "(index[4]: global event flag index[2:0], else block flag index[1:0]; index[3]: WAIT 1 keeps it), "
    "3 SYNC (the chip-wide barrier)",
    "Side-set is one optional pin (PINCTL picks it; pin 1 after reset); delay is 0-7 cycles",
    "MOV destination 4 is the ALU (ADD SUB AND OR XOR CMP INC DEC on X / Y / ISR / OSR, flags Z and C); "
    "IRQ encoding with bits 7:5 = 111 is SKIP cond (skip the next instruction on a flag condition)",
    "The CRC datapath is serial: the first bit of an OUT / IN PINS feed goes in at once, the rest one "
    "per clock after it; an instruction using the CRC holds while bits are still queued",
    "ISR/OSR are 8-bit (RP2040 uses 32-bit)",
    "MOV sources 4/5 are CRC_OK and the CRC's top byte (RP2040: reserved / STATUS)",
    "SET destination 3 controls the CRC unit (RP2040: reserved)",
    "SET destination 5 controls the line coder (NRZI / bit stuffing; RP2040: reserved)",
    "MOV op 3 reads a status bit (IRQ flags, FIFO and OSR state, ISR == OSR); RP2040 has MOV STATUS",
    "SET destination 6 controls FIFO transactions; destination 7 loads OSR with an 8-bit immediate "
    "(the delay field holds its top 3 bits)",
    "MOV PC and OUT PC with 6+ bits set the IMEM bank too (far jumps across the 256 words)",
    "JMP PIN0/PIN1 read the line coder's decoded view while it receives",
    "IRQ sets or clears one of 4 flags shared by the two state machines (index[4]: one of 8 global "
    "event flags shared by all four); its Wait bit is ignored (use WAIT 0 IRQ); a CTRL state machine "
    "reset clears the block's flags",
    "IRQ encodings with bit 7 set are CALL address / RET / SKIP (one-level link register)",
    "SET PINS zero-extends the 5-bit immediate, so uo_out[7:5] are cleared (RP2040 leaves them alone)",
    "Pins 0-3 can also use pads uio[7:4], each in a PINCFG mode (off / push-pull / open drain / input); "
    "PINDIRS[7:4] have no effect",
    "Output pins reset to 0xFF (idle high), not 0",
    "Input pins pass through a 2-flop synchronizer, so the SM sees them 2 cycles late",
    "IN sources 4/5 are TIMER (read and restart) and RAND (LFSR & mask); RP2040: reserved",
    "MOV destination 3 is FRAME: the matcher starts a new frame (RP2040: reserved)",
    "Each instruction's delay can grow by LFSR jitter (AUX jitter mask), up to 14 cycles",
    "The LFSR moves 8 steps per draw (IN RAND, or an instruction completing with jitter on), "
    "not per cycle, so the k-th draw after seeding doesn't depend on timing",
    "The matcher checks every pushed byte against 4 rules and can set an IRQ flag or halt",
    "PUSH / PULL with bit 4 set are extension instructions: WAIT EDGE, WAIT ANY, TMO, TIME16, "
    "MATCH, LOAD, STORE, PEEK (RP2040: bits 4:0 are 0)",
    "A 2 KB data memory shared by the state machines and the host: ROUTE can send PUSH / PULL to a "
    "buffer in it (RX / TX buffer, with marks like FIFO transactions), and LOAD / STORE reach any byte",
    "WRAP is a host register (SMCFG 0xC7), not part of the program",
    "The timeout (TMO) makes stalling instructions give up once it runs out; SKIP T / NT test it",
    "The timer counts to 65535; IN TIMER reads it as 255 past 255, TIME16 all 16 bits",
]

LFSR_RESET = 0xACE1
LFSR_TAPS = 0xB400  # x^16 + x^14 + x^13 + x^11 + 1, Galois, shifting right


def lfsr_next(v):
    return (v >> 1) ^ (LFSR_TAPS if v & 1 else 0)


def lfsr_draw(v):
    """The LFSR after a random draw: 8 steps."""
    for _ in range(8):
        v = lfsr_next(v)
    return v

PINS_RESET = 0xFF
SYNC_STAGES = 2
SYNC_RESET = (0x00, 0xF)  # (ui_in, pads) held in the synchronizer during reset

# PINCFG pad modes, 2 bits per pin (pin k's pad is uio[7-k])
PAD_OFF, PAD_PP, PAD_OD, PAD_IN = range(4)
PINCFG_RESET = PAD_OD  # pin 0 open drain, pins 1-3 off

WAIT_GPIO, WAIT_BIT, WAIT_IRQ, WAIT_SYNC = 0, 1, 2, 3  # WAIT sources


class ModelError(Exception):
    """The model reached a state the RTL can't represent (e.g. PC past IMEM)."""


def ds(delay=0, side=None):
    """Delay/side-set field [12:8]: [4] side-set enable, [3] side value, [2:0] delay."""
    assert 0 <= delay <= 7, "delay is 0-7 cycles"
    field = delay
    if side is not None:
        field |= 0x10 | ((side & 1) << 3)
    return field


def encode(op, sel=0, low=0, delay=0):
    """Generic encoder: [15:13] op, [12:8] delay/side-set (see ds()), [7:5] sel, [4:0] low."""
    return ((op & 7) << 13) | ((delay & 0x1F) << 8) | ((sel & 7) << 5) | (low & 0x1F)


def encode_push(iff=0, blk=1, delay=0):
    return encode(OP_PUSH, ((iff & 1) << 1) | (blk & 1), 0, delay)


def encode_pull(ife=0, blk=1, delay=0):
    return (OP_PUSH << 13) | ((delay & 0x1F) << 8) | (1 << 7) | ((ife & 1) << 6) | ((blk & 1) << 5)


def encode_mov(dest, src, op=0, delay=0):
    """MOV: [7:5] dest, [4:3] op, [2:0] src."""
    return (
        (OP_MOV << 13)
        | ((delay & 0x1F) << 8)
        | ((dest & 7) << 5)
        | ((op & 3) << 3)
        | (src & 7)
    )


def shift_count(instr):
    n = instr & 0x1F
    return 8 if n == 0 or n > 8 else n


def bitrev8(value):
    value &= 0xFF
    return int(f"{value:08b}"[::-1], 2)


def disasm(instr):
    op = instr >> 13
    sel = (instr >> 5) & 7
    low = instr & 0x1F
    field = (instr >> 8) & 0x1F
    suffix = ""
    if field & 0x10:
        suffix += f" side {(field >> 3) & 1}"
    if field & 7:
        suffix += f" [{field & 7}]"
    if op == OP_JMP:
        cond = JMP_CONDS[sel]
        return f"JMP {cond + ', ' if cond else ''}{low}{suffix}"
    if op == OP_WAIT:
        if sel & 3 == WAIT_BIT:
            return f"WAIT {(instr >> 7) & 1} BIT{suffix}"
        if sel & 3 == WAIT_IRQ:
            name = f"EV {low & 7}" if low & 16 else f"IRQ {low & 3}"
            keep = " keep" if low & 8 else ""
            return f"WAIT {(instr >> 7) & 1} {name}{keep}{suffix}"
        if sel & 3 == WAIT_SYNC:
            return f"WAIT SYNC{suffix}"
        return f"WAIT {(instr >> 7) & 1} GPIO {low}{suffix}"
    if op == OP_IN:
        return f"IN {IN_SRCS[sel]}, {low}{suffix}"
    if op == OP_OUT:
        return f"OUT {OUT_DESTS[sel]}, {low}{suffix}"
    if op == OP_PUSH and low & 16:
        arg = low & 15
        if sel == 0:
            return f"WAIT EDGE {'rise' if arg & 8 else 'fall'} {arg & 7}{suffix}"
        if sel == 1:
            return f"WAIT ANY {ANY_SRCS[arg & 3]}{' clear' if arg & 4 else ''}{suffix}"
        if sel == 2:
            return f"TMO {arg & 1}{suffix}"
        if sel in (5, 6):
            reg = ("ISR" if arg & 2 else "OSR") if sel == 5 else ("OSR" if arg & 2 else "ISR")
            return f"{EXT_OPS[sel]} {reg}{', ++' if arg & 1 else ''}{suffix}"
        if sel == 7:
            return f"PEEK {['X', 'Y', 'ISR', 'OSR'][arg & 3]}{' nb' if arg & 4 else ''}{suffix}"
        return f"{EXT_OPS[sel]}{' clear' if sel == 4 and arg & 1 else ''}{suffix}"
    if op == OP_PUSH:
        dir_ = "PULL" if (instr >> 7) & 1 else "PUSH"
        iff = (instr >> 6) & 1
        blk = (instr >> 5) & 1
        flags = []
        if iff:
            flags.append("IfE" if dir_ == "PULL" else "IfF")
        if blk:
            flags.append("Blk")
        extra = f" {' '.join(flags)}" if flags else ""
        return f"{dir_}{extra}{suffix}"
    if op == OP_MOV:
        mov_op = (instr >> 3) & 3
        mov_src = instr & 7
        if sel == 4:
            aop, form = (instr >> 2) & 7, instr & 3
            if aop >= 6:
                return f"{ALU_OPS[aop]} {ALU_TARGETS[form]}{suffix}"
            return f"{ALU_OPS[aop]} {ALU_FORMS[form]}{suffix}"
        if mov_op == 3:
            return f"MOV {MOV_DESTS[sel]}, ?{STATUS_SRCS[mov_src]}{suffix}"
        return f"MOV {MOV_DESTS[sel]}, {MOV_OPS[mov_op]}{MOV_SRCS[mov_src]}{suffix}"
    if op == OP_SET:
        if sel == 7:  # SET OSR, imm8: the delay field is the top 3 bits
            side = f" side {(field >> 3) & 1}" if field & 0x10 else ""
            return f"SET OSR, {((field & 7) << 5) | low:#04x}{side}"
        return f"SET {SET_DESTS[sel]}, {low}{suffix}"
    if op == OP_IRQ:
        if (instr >> 7) & 1:
            if (instr >> 6) & 1:
                if (instr >> 5) & 1:
                    cond = SKIP_TMO[low & 1] if low & 8 else SKIP_CONDS[low & 7]
                    return f"SKIP {cond}{suffix}"
                return f"RET{suffix}"
            return f"CALL {low}{suffix}"
        name = f"EV {low & 7}" if low & 16 else f"{low & 3}"
        return f"IRQ {'CLEAR' if (instr >> 6) & 1 else 'SET'} {name}{suffix}"
    return f"{OP_NAMES[op]} 0x{instr & 0xFF:02X}{suffix}"


class Fifo:
    """The RTL fifo: pointers that count up forever, plus the transaction marks.
    rd_hold: bytes read stay held until rd_commit (rd_rewind re-reads them);
    wr_hold: bytes written stay invisible to the reader until wr_commit."""

    def __init__(self, depth=FIFO_DEPTH):
        self.depth = depth
        self.mem = [0] * depth
        self.clear()

    def clear(self):
        self.wr = self.rd = self.rd_mark = self.wr_mark = 0

    def full(self, rd_hold=False):
        return self.wr - (self.rd_mark if rd_hold else self.rd) >= self.depth

    def empty(self, wr_hold=False):
        return self.rd == (self.wr_mark if wr_hold else self.wr)

    def write(self, value, rd_hold=False):
        if not self.full(rd_hold):
            self.mem[self.wr % self.depth] = value & 0xFF
            self.wr += 1

    def peek(self):
        return self.mem[self.rd % self.depth]

    def read(self, wr_hold=False):
        if self.empty(wr_hold):
            return None
        v = self.peek()
        self.rd += 1
        return v

    def __len__(self):
        return self.wr - self.rd

    def settle(self, rd_hold, wr_hold):
        """End of a cycle: marks follow the pointers unless held."""
        if not rd_hold:
            self.rd_mark = self.rd
        if not wr_hold:
            self.wr_mark = self.wr


def pad_mode(pincfg, k):
    return (pincfg >> (2 * k)) & 3


def pins_in(state, ui_in, pads, pincfg=PINCFG_RESET):
    """SM input pins. Pin k < 4 reads its pad (bit k of pads) in push-pull and
    input mode, and in open-drain mode while PINDIRS[k] is set; else ui_in."""
    value = ui_in & 0xFF
    for k in range(4):
        m = pad_mode(pincfg, k)
        if m in (PAD_PP, PAD_IN) or (m == PAD_OD and state.pins_oe >> k & 1):
            value = (value & ~(1 << k)) | ((pads >> k & 1) << k)
    return value


def pad_drive(state, k, pincfg=PINCFG_RESET):
    """(output enable, value) of pin k's pad."""
    m, d, v = pad_mode(pincfg, k), state.pins_oe >> k & 1, state.pins_out >> k & 1
    if m == PAD_PP:
        return bool(d), bool(d and v)
    if m == PAD_OD:
        return bool(d and not v), False
    return False, False


def od_drive(state, pincfg=PINCFG_RESET):
    """uio[7] output enable (pin 0's pad)."""
    return pad_drive(state, 0, pincfg)[0]


@dataclass
class PioState:
    pc: int = 0
    x: int = 0
    y: int = 0
    isr: int = 0
    osr: int = 0
    pins_out: int = PINS_RESET
    pins_oe: int = 0
    isr_count: int = 0
    osr_count: int = 0
    delay_cnt: int = 0
    # Bit clock (WAIT BIT)
    bc_phase: int = 0
    bc_pending: int = 0
    bc_last: int = 0
    # CRC unit
    crc: int = 0
    crc_feed: int = 0  # {IN, OUT}
    # Line coder
    lc_rx: int = 0
    lc_tx: int = 0
    lc_tx_lvl: int = 0
    lc_tx_last: int = 0
    lc_rx_prev: int = 0
    lc_rx_last: int = 0
    lc_rx_bit: int = 0
    lc_err: int = 0
    lc_tx_run: int = 0
    lc_rx_run: int = 0
    # IRQ flags (shared by both state machines; the model runs SM0 alone)
    irq: int = 0

    # Far jumps (MOV / OUT PC): the IMEM bank in use; CRC setup B in use
    bank: int = 0
    crc_sel: int = 0
    link: int = 0   # CALL's return address, {bank, pc}
    # Random source, timer, matcher
    lfsr: int = LFSR_RESET
    tmr: int = 0
    tmr_cnt: int = 0
    mt_idx: int = 0
    mt_hits: int = 0
    mt_seen: int = 0
    # ALU flags; serial CRC queue; global event flags; barrier (SM0's bits)
    flag_z: int = 0
    flag_c: int = 0
    crc_q: int = 0
    crc_qn: int = 0
    ev: int = 0
    sync_arr: int = 0
    sync_rel: int = 0
    # WAIT EDGE: the pins the last state machine cycle saw; the timeout
    edge_last: int = 0
    tmo_on: int = 0
    t_flag: int = 0
    tmo_cnt: int = 0
    tmo_pc: int = 0
    # Data memory client: RX / TX buffers, write buffer, TX prefetch, LOAD
    rx_cnt: int = 0
    rx_mark: int = 0
    rx_wrapped: int = 0
    tx_cnt: int = 0
    tx_mark: int = 0
    wb_valid: int = 0
    wb_addr: int = 0
    wb_data: int = 0
    pf_full: int = 0
    pf_bad: int = 0
    pf_q: int = 0
    ld_pend: int = 0
    ld_valid: int = 0
    rd_is_ld: int = 0
    ld_addr: int = 0
    ld_data: int = 0
    mem_rv: int = 0   # dmem: the read granted last cycle returns now

    def diff(self, other):
        return [
            (f.name, getattr(self, f.name), getattr(other, f.name))
            for f in fields(self)
            if getattr(self, f.name) != getattr(other, f.name)
        ]

    def __str__(self):
        return " ".join(f"{f.name}={getattr(self, f.name):#04x}" for f in fields(self))


class Dmem:
    """The shared data memory's host side and storage (dmem in the RTL): the
    host's address, write buffer and read-ahead copy, which go before the
    state machines, and the registered read data. The model runs SM0 alone."""

    def __init__(self):
        self.mem = [0] * DMEM_SIZE
        self.reset()

    def reset(self):  # registers only: the memory keeps its contents
        self.haddr = self.hw_addr = self.hw_data = self.hbuf = 0
        self.hw_valid = self.hb_valid = self.hb_bad = self.h_rv = 0
        self.q = 0
        self._ev = {}

    def h_req(self):
        return bool(self.hw_valid or (not self.hb_valid and not self.h_rv))

    def host_set_addr(self, a):
        """MEM_ADDR (takes effect at the end of this cycle, like the RTL)."""
        self._ev["addr"] = a & 0x7FF

    def host_write(self, v):
        """One MEM_WRITE byte."""
        self._ev["write"] = v & 0xFF

    def host_read(self):
        """One MEM_READ byte: the read-ahead copy, then on to the next address."""
        self._ev["adv"] = True
        return self.hbuf if self.hb_valid else None

    def update(self, sm_req, sm_we, sm_addr, sm_wdata):
        """One clock edge. Returns (sm granted, sm read granted)."""
        h_req = self.h_req()
        sm_go = (not h_req) and sm_req
        if h_req:
            a_we, a_re = bool(self.hw_valid), not self.hw_valid
            a_addr = self.hw_addr if self.hw_valid else self.haddr
            a_din = self.hw_data
        else:
            a_we, a_re, a_addr, a_din = sm_we, sm_go and not sm_we, sm_addr, sm_wdata
        a_wr = a_we and (h_req or sm_go)
        ev = self._ev
        h_move = bool(ev)
        h_inval = h_move or (a_wr and a_addr == self.haddr)
        h_rv_new = int(h_req and not self.hw_valid)
        hb_bad_new = int(h_req and not self.hw_valid and h_inval)
        if h_req and self.hw_valid:
            self.hw_valid = 0
        if "write" in ev:
            self.hw_valid, self.hw_addr, self.hw_data = 1, self.haddr, ev["write"]
        if "addr" in ev:
            self.haddr = ev["addr"]
        elif "write" in ev or "adv" in ev:
            self.haddr = (self.haddr + 1) & 0x7FF
        if h_inval:
            self.hb_valid = 0
        elif self.h_rv and not self.hb_bad:
            self.hb_valid, self.hbuf = 1, self.q
        q = self.mem[a_addr] if a_re else self.q
        if a_wr:
            self.mem[a_addr] = a_din & 0xFF
        self.q = q
        self.h_rv, self.hb_bad = h_rv_new, hb_bad_new
        self._ev = {}
        return sm_go, sm_go and not sm_we


@dataclass
class PioModel:
    imem_depth: int = 32
    pincfg: int = PINCFG_RESET
    bitdiv: int = 40   # bit clock period, quarter cycles (BITCLK)
    bitcfg: int = 0    # {resync enable, resync pin}
    crc_poly: int = 0  # CRC setup, MSB-aligned to 32 bits
    crc_init: int = 0
    crc_check: int = 0
    linecfg: int = 0   # line coder setup (LINECFG)
    crc_poly_b: int = 0  # CRC setup B, 16 bits (the top of the register)
    crc_init_b: int = 0
    crc_check_b: int = 0
    txn: int = 0         # SMCFG[4]: FIFO transactions
    # AUX setup (host registers): random mask, jitter mask, timer prescaler,
    # matcher {halt, IRQ on, IRQ flag} and the rules, packed as in the RTL
    rand_mask: int = 0xFF
    jit_mask: int = 0
    tmr_pre: int = 0
    mt_cfg: int = 0
    mt_val: int = 0    # rule r: bits 8r+7:8r
    mt_mask: int = 0
    mt_rcfg: int = 0   # rule r: bits 7r+6:7r = {enable, trip, chain, pos[3:0]}
    side_pin: int = 1    # PINCTL[2:0]
    sync_mask: int = 0   # SYNC: barrier mask (the model runs SM0; the others never arrive)
    route: int = 0       # ROUTE: the model has bits 3 (PUSH to RX buffer) and 7 (PULL from TX buffer)
    rx_base: int = 0     # RXBUF / TXBUF: base, length (0: 2048), ring
    rx_len: int = 0
    rx_ring: int = 0
    tx_base: int = 0
    tx_len: int = 0
    tx_ring: int = 0
    wrap_en: int = 0     # WRAP
    wrap_bot: int = 0
    wrap_top: int = 31
    tmo_lim: int = 0     # timeout: ticks, and 2^tmo_pre cycles a tick
    tmo_pre: int = 0
    running: bool = True
    state: PioState = field(default_factory=PioState)
    imem: list = field(default_factory=list)  # all eight banks: 8 * imem_depth words
    coverage: Counter = field(default_factory=Counter)
    tx_fifo: Fifo = field(default_factory=Fifo)
    rx_fifo: Fifo = field(default_factory=Fifo)
    # Input synchronizer, newest first: the SM reads the last stage
    sync: list = field(default_factory=lambda: [SYNC_RESET] * SYNC_STAGES)
    dmem: Dmem = field(default_factory=Dmem)

    def __post_init__(self):
        if not self.imem:
            self.imem = [i & 0x1F for i in range(8 * self.imem_depth)]  # JMP i (halt)

    def reset(self):
        self.state = PioState()
        self.running = True
        self.sync = [SYNC_RESET] * SYNC_STAGES
        self.tx_fifo.clear()
        self.rx_fifo.clear()
        self.dmem.reset()

    def load(self, program, bank=0):
        for addr, word in enumerate(program):
            self.imem[bank * self.imem_depth + addr] = word

    def tx_push(self, data):
        """Host write into TX FIFO (ignored when full)."""
        self.tx_fifo.write(data, rd_hold=self.txn)

    def rx_pop(self):
        """Host read from RX FIFO; returns None if empty."""
        return self.rx_fifo.read(wr_hold=self.txn)

    @property
    def route_push_mem(self):
        return bool(self.route >> 3 & 1)

    @property
    def route_pull_mem(self):
        return bool(self.route >> 7 & 1)

    @property
    def rx_len12(self):
        return self.rx_len or DMEM_SIZE

    @property
    def tx_len12(self):
        return self.tx_len or DMEM_SIZE

    @property
    def tx_empty(self):
        """What the program sees: the TX buffer's byte read ahead, or the TX FIFO."""
        if self.route_pull_mem:
            return not self.state.pf_full
        return self.tx_fifo.empty()

    @property
    def rx_full(self):
        """What the program sees: the RX buffer (and its write buffer), or the RX FIFO."""
        if self.route_push_mem:
            s = self.state
            return bool(s.wb_valid or (not self.rx_ring and s.rx_cnt == self.rx_len12))
        return self.rx_fifo.full()

    def _pull_byte(self):
        return self.state.pf_q if self.route_pull_mem else self.tx_fifo.peek()

    def _pc_next(self, p):
        """The word after p: WRAP takes wrap_top to wrap_bot."""
        if self.wrap_en and p == self.wrap_top:
            return self.wrap_bot
        return (p + 1) & (self.imem_depth - 1)

    def setup_rxbuf(self, base, length, ring=False):
        """Host RXBUF (in effect at once: call it between steps, as after a reset)."""
        self.rx_base, self.rx_len, self.rx_ring = base & 0x7FF, length % DMEM_SIZE, int(ring)
        s = self.state
        s.rx_cnt = s.rx_mark = s.rx_wrapped = 0

    def setup_txbuf(self, base, length, ring=False):
        """Host TXBUF (in effect at once: call it between steps, with no read
        ahead in flight, as after a reset)."""
        self.tx_base, self.tx_len, self.tx_ring = base & 0x7FF, length % DMEM_SIZE, int(ring)
        s = self.state
        s.tx_cnt = s.tx_mark = s.pf_full = 0

    def _mem_comb(self):
        """The state machine's request this cycle, from registered state."""
        s = self.state
        want_pf = self.route_pull_mem and not s.pf_full and s.tx_cnt != self.tx_len12
        req = bool(s.wb_valid or (not s.mem_rv and (s.ld_pend or want_pf)))
        we = bool(s.wb_valid)
        if we:
            addr = s.wb_addr
        elif s.ld_pend:
            addr = s.ld_addr
        else:
            addr = (self.tx_base + s.tx_cnt) & 0x7FF
        return req, we, addr

    def _mem_update(self, pre, req, we, addr):
        """End of a clock cycle: the memory client's registers (from the values
        at the start of the cycle, pre, and this cycle's events) and dmem."""
        s, d, e = self.state, self.dmem, self._mev
        gnt, gnt_rd = d.update(req, we, addr, pre.wb_data)
        q = self._q_before
        if gnt and pre.wb_valid:
            s.wb_valid = 0
        if e.get("push_mem"):
            s.wb_valid, s.wb_addr, s.wb_data = 1, (self.rx_base + pre.rx_cnt) & 0x7FF, pre.isr
        elif "store" in e:
            s.wb_valid = 1
            s.wb_addr, s.wb_data = e["store"]
        # RX buffer
        rx_inc = 0 if (self.rx_ring and pre.rx_cnt + 1 == self.rx_len12) else pre.rx_cnt + 1
        if e.get("rx_discard"):
            s.rx_cnt = pre.rx_mark
        elif e.get("push_mem"):
            s.rx_cnt = rx_inc
            if rx_inc == 0:
                s.rx_wrapped = 1
        if e.get("rx_commit") and not e.get("rx_discard"):
            s.rx_mark = rx_inc if e.get("push_mem") else pre.rx_cnt
        # TX buffer
        tx_inc = 0 if (self.tx_ring and pre.tx_cnt + 1 == self.tx_len12) else pre.tx_cnt + 1
        if e.get("tx_flush"):
            s.tx_cnt = s.tx_mark = self.tx_len12
        else:
            if e.get("tx_rewind"):
                s.tx_cnt = pre.tx_mark
            elif e.get("pull_mem"):
                s.tx_cnt = tx_inc
            if e.get("tx_commit") and not e.get("tx_rewind"):
                s.tx_mark = tx_inc if e.get("pull_mem") else pre.tx_cnt
        tx_change = bool(e.get("tx_rewind") or e.get("tx_flush"))
        if gnt_rd:
            s.rd_is_ld = pre.ld_pend
        s.pf_bad = int(gnt_rd and not pre.ld_pend and tx_change)
        pf_ret = pre.mem_rv and not pre.rd_is_ld
        if tx_change or e.get("pull_mem"):
            s.pf_full = 0
        elif pf_ret and not pre.pf_bad:
            s.pf_full, s.pf_q = 1, q
            self.coverage[("DMEM", "prefetch")] += 1
        # LOAD
        ld_ret = pre.mem_rv and pre.rd_is_ld and pre.ld_pend
        if e.get("ld_drop"):
            s.ld_pend = s.ld_valid = 0
        else:
            if "ld_start" in e:
                s.ld_pend, s.ld_valid, s.ld_addr = 1, 0, e["ld_start"]
            if ld_ret:
                s.ld_pend = 0
                if not e.get("load_done"):
                    s.ld_valid, s.ld_data = 1, q
            if e.get("load_done"):
                s.ld_valid = 0
        s.mem_rv = int(gnt_rd)

    def _tmo_update(self, pre):
        """End of a state machine cycle (running): the timeout."""
        s = self.state
        if self._tmo_set is not None:
            s.tmo_on, s.t_flag, s.tmo_cnt, s.tmo_pc = self._tmo_set, 0, self.tmo_lim, 0
        elif pre.tmo_on:
            s.tmo_pc = (pre.tmo_pc + 1) & 0x7F
            low = 0x7F >> (7 - self.tmo_pre)
            if (pre.tmo_pc & low) == low:
                if pre.tmo_cnt <= 1:
                    s.tmo_on, s.t_flag, s.tmo_cnt = 0, 1, 0
                    self.coverage[("TMO", "expired")] += 1
                else:
                    s.tmo_cnt = pre.tmo_cnt - 1

    @property
    def pc_addr(self):
        """IMEM address of the current instruction."""
        return self.state.bank * self.imem_depth + self.state.pc

    def current_instr(self):
        if self.state.pc >= self.imem_depth:
            raise ModelError(f"PC {self.state.pc} is past the {self.imem_depth}-word IMEM")
        return self.imem[self.pc_addr]

    def _pre_cycle(self, instr, sm_in, issuing):
        """Bit clock and line coder for one state machine cycle. The bit clock
        updates at once (the instruction only reads its old pending flag); the
        line coder's update is returned, to run after the instruction, because
        the instruction reads its old values. Mirrors the RTL's registers."""
        s, cfg = self.state, self.linecfg
        op, sel, pol, low = instr >> 13, (instr >> 5) & 7, (instr >> 7) & 1, instr & 0x1F
        self._bc_pending_before = s.bc_pending

        # line coder setup and combinational values
        pin, diff, nrzi = cfg & 7, (cfg >> 3) & 1, (cfg >> 4) & 1
        idle, stuff, n, ones = (cfg >> 5) & 1, (cfg >> 6) & 1, (cfg >> 8) & 7, (cfg >> 11) & 1
        wait_bit = op == OP_WAIT and sel & 3 == WAIT_BIT and issuing
        # WAIT 0 BIT, and SET LINE with its restart bit, re-align the bit clock
        realign = (wait_bit and not pol) or (issuing and op == OP_SET and sel == 5 and low & 4)
        consume = wait_bit and pol and s.bc_pending
        strobe = s.bc_phase + 4 >= self.bitdiv
        lc_strobe = strobe and not realign
        rx_lvl = (sm_in >> pin) & 1
        rx_d = int(rx_lvl == s.lc_rx_prev) if nrzi else rx_lvl
        rx_stuff = s.lc_rx and stuff and s.lc_rx_run == n
        tx_stuff = s.lc_tx and stuff and s.lc_tx_run == n
        suppress = lc_strobe and (rx_stuff or tx_stuff)
        tx_sbit = 0 if ones else 1 - s.lc_tx_last
        rx_sbit = 0 if ones else 1 - s.lc_rx_last
        lc_out = issuing and op == OP_OUT and sel == 0 and s.lc_tx
        tx_bit = (s.osr & 1) if lc_out else tx_sbit
        tx_new = (s.lc_tx_lvl if tx_bit else 1 - s.lc_tx_lvl) if nrzi else tx_bit
        set_line = issuing and op == OP_SET and sel == 5
        self._lc_tx_new = tx_new  # OUT PINS while transmitting writes this

        # bit clock
        bc_pin = (sm_in >> (self.bitcfg & 7)) & 1
        edge = bool(self.bitcfg & 8) and not s.lc_tx and bc_pin != s.bc_last
        nxt = s.bc_phase + 4
        s.bc_last = bc_pin
        if realign or edge:
            s.bc_phase = self.bitdiv >> 1
        elif strobe:
            s.bc_phase = (nxt - self.bitdiv) & 0xFFFF
        else:
            s.bc_phase = nxt & 0xFFFF
        if realign:
            s.bc_pending = 0
        elif strobe and not suppress:
            s.bc_pending = 1
        elif consume:
            s.bc_pending = 0
        if suppress:
            self.coverage[("LINE", "stuff_rx" if rx_stuff else "stuff_tx")] += 1

        def run_next(run, last, d):
            if ones:
                return min(run + 1, 7) if d else 0
            return min(run + 1, 7) if d == last else 1

        pre = replace(s)

        def post():
            if set_line:
                s.lc_rx, s.lc_tx = low & 1, (low >> 1) & 1
                if low & 4:
                    s.lc_tx_lvl = s.lc_rx_prev = idle
                    s.lc_tx_run = s.lc_rx_run = 0
                    s.lc_err = 0
            else:
                if lc_strobe and pre.lc_rx:
                    s.lc_rx_prev = rx_lvl
                    if rx_stuff:
                        if rx_d != rx_sbit:
                            s.lc_err = 1
                        s.lc_rx_run = run_next(0, rx_sbit, rx_sbit)
                        s.lc_rx_last = rx_sbit
                    else:
                        s.lc_rx_bit = rx_d
                        s.lc_rx_run = run_next(pre.lc_rx_run, pre.lc_rx_last, rx_d)
                        s.lc_rx_last = rx_d
                if lc_out or (lc_strobe and tx_stuff):
                    s.lc_tx_lvl = tx_new
                    s.lc_tx_last = tx_bit
                    s.lc_tx_run = (run_next(pre.lc_tx_run, pre.lc_tx_last, tx_bit) if lc_out
                                   else run_next(0, tx_sbit, tx_sbit))
            if lc_strobe and tx_stuff:  # the stuffed bit goes out on its own strobe
                s.pins_out = (s.pins_out & ~(1 << pin)) | (tx_new << pin)
                if diff:
                    p1 = (pin + 1) & 7
                    s.pins_out = (s.pins_out & ~(1 << p1)) | ((1 - tx_new) << p1)
                s.pins_out &= 0xFF

        return post

    def _lc_pins_out(self):
        """pins_out with the coded pin (and its complement) set to the next level."""
        s, cfg = self.state, self.linecfg
        pin, diff = cfg & 7, (cfg >> 3) & 1
        value = (s.pins_out & ~(1 << pin)) | (self._lc_tx_new << pin)
        if diff:
            p1 = (pin + 1) & 7
            value = (value & ~(1 << p1)) | ((1 - self._lc_tx_new) << p1)
        return value & 0xFF

    def _in_pins(self, sm_in):
        """IN PINS / JMP PIN value: while receiving, the decoded bit replaces the
        coded pin, and on a differential line the complement pin reads 1 while
        both pins are equal (SE0 / SE1)."""
        s = self.state
        if not s.lc_rx:
            return sm_in
        pin = self.linecfg & 7
        value = (sm_in & ~(1 << pin) & 0xFF) | (s.lc_rx_bit << pin)
        if (self.linecfg >> 3) & 1:
            p1 = (pin + 1) & 7
            bad = int((sm_in >> pin & 1) == (sm_in >> p1 & 1))
            value = (value & ~(1 << p1) & 0xFF) | (bad << p1)
        return value

    def _crc_cfg(self):
        """(polynomial, check value) of the CRC setup in use, MSB-aligned."""
        if self.state.crc_sel:
            return self.crc_poly_b << 16, self.crc_check_b << 16
        return self.crc_poly, self.crc_check

    def _status(self, src):
        s = self.state
        return [s.irq & 1, s.irq >> 1 & 1, s.irq >> 2 & 1, s.irq >> 3 & 1,
                int(self.tx_empty), int(self.rx_full), int(s.osr_count == 0),
                int(s.isr == s.osr)][src]

    def _crc_step(self, d):
        c, poly = self.state.crc, self._crc_cfg()[0]
        fb = (d & 1) ^ (c >> 31)
        self.state.crc = ((c << 1) & 0xFFFFFFFF) ^ (poly if fb else 0)

    def _crc_feed(self, seq, count):
        """Serial CRC: bit 0 of seq goes in now, bits 1..count-1 queue (crc_q,
        exactly as the RTL register holds them, unused high bits included)."""
        self._crc_step(seq)
        self.state.crc_q = (seq >> 1) & 0x7F
        self.state.crc_qn = (count - 1) & 7
        self._crc_fed = True

    def crc_use(self, instr):
        """The instruction uses the CRC, so it holds while bits are queued."""
        op, sel, s = instr >> 13, (instr >> 5) & 7, self.state
        mov_op, mov_src = (instr >> 3) & 3, instr & 7
        return ((op == OP_OUT and sel == 0 and s.crc_feed & 1) or
                (op == OP_IN and sel == 0 and s.crc_feed & 2) or
                (op == OP_SET and sel == 3) or
                (op == OP_MOV and sel != 4 and mov_op != 3 and mov_src in (4, 5)))

    def _end_cycle(self):
        """Per-clock updates that run whether or not anything issued: the CRC
        queue drains one bit, and the barrier (SM0 alone; the others never
        arrive) arrives / releases."""
        s = self.state
        if s.crc_qn and not self._crc_fed:
            self._crc_step(s.crc_q)
            s.crc_q >>= 1
            s.crc_qn -= 1
        mask = self.sync_mask & 0xF
        go = mask != 0 and ((s.sync_arr | ~mask) & 0xF) == 0xF
        arr = (s.sync_arr & ~mask) if go else s.sync_arr
        rel = (s.sync_rel | (s.sync_arr & mask)) if go else s.sync_rel
        # a timed-out WAIT SYNC leaves the barrier (as a reset of SM0 would)
        s.sync_arr = (arr | (self._arrive & ~s.sync_rel)) & 1 & ~self._leave
        s.sync_rel = (rel & ~self._take) & 1 & ~self._leave

    def step(self, ui_in, uio7=0, pads=None):
        """Execute one clock edge with `ui_in` and the pads sampled at that edge.
        pads is bit k = pin k's pad (uio[7-k]); by default only uio[7] (= uio7)
        is given and the other pads read high.

        The SM sees the inputs from SYNC_STAGES edges earlier; these ones enter
        the synchronizer."""
        s = self.state
        if pads is None:
            pads = 0xE | (uio7 & 1)
        synced_ui, synced_pads = self.sync[-1]
        self.sync = [(ui_in & 0xFF, pads & 0xF)] + self.sync[:-1]
        ui_in = pins_in(s, synced_ui, synced_pads, self.pincfg)
        instr = self.current_instr()
        self._crc_fed = False
        self._arrive = self._take = self._leave = 0
        self._mev = {}        # data memory events of this cycle
        self._tmo_set = None  # TMO issued: 1 arm, 0 disarm
        pre = replace(s)      # the registers at the start of the cycle
        mreq = self._mem_comb()
        self._q_before = self.dmem.q
        if not self.running:  # halted: nothing runs, nothing counts
            self._end_cycle()
            self._mem_update(pre, *mreq)
            s.edge_last = ui_in  # (followed while halted)
            return instr
        # random source and timer: the instruction sees this cycle's values
        low = 0x7F >> (7 - self.tmr_pre)
        tick = (s.tmr_cnt & low) == low
        self._tmr_val16 = 0xFFFF if s.tmr == 0xFFFF else s.tmr + tick
        self._tmr_val = min(0xFF, self._tmr_val16)
        self._tmr_read = False
        self._rand = s.lfsr & self.rand_mask & 0xFF
        self._jit = (s.lfsr >> 8) & self.jit_mask & 7
        self._halt = False
        self._draw = False
        held = s.delay_cnt == 0 and s.crc_qn != 0 and self.crc_use(instr)
        post = self._pre_cycle(instr, ui_in, s.delay_cnt == 0 and not held)
        try:
            if held:  # the CRC is still taking queued bits: nothing issues
                self.coverage[("CRC", "hold")] += 1
                return instr
            return self._execute(instr, ui_in)
        finally:
            post()
            self._end_cycle()
            self.tx_fifo.settle(rd_hold=self.txn, wr_hold=False)
            self.rx_fifo.settle(rd_hold=False, wr_hold=self.txn)
            self._mem_update(pre, *mreq)
            self._tmo_update(pre)
            s.edge_last = ui_in
            if self._draw:
                s.lfsr = lfsr_draw(s.lfsr)
            if self._tmr_read:
                s.tmr = s.tmr_cnt = 0
            else:
                s.tmr, s.tmr_cnt = self._tmr_val16, (s.tmr_cnt + 1) & 0x7F
            if self._halt:
                self.running = False

    def _rule(self, r):
        """Rule r: (value, mask, enable, trip, chain, pos)."""
        rc = self.mt_rcfg >> (7 * r) & 0x7F
        return (self.mt_val >> (8 * r) & 0xFF, self.mt_mask >> (8 * r) & 0xFF,
                rc >> 6 & 1, rc >> 5 & 1, rc >> 4 & 1, rc & 0xF)

    def _match(self, byte):
        """The matcher sees a pushed byte: hit flags, position, trip actions."""
        s = self.state
        hit = trip = 0
        for r in range(4):
            value, mask, en, tr, chain, pos = self._rule(r)
            prev = 1 if r == 0 else s.mt_hits >> (r - 1) & 1
            if en and (byte ^ value) & mask == 0 and pos in (15, s.mt_idx) and (not chain or prev):
                hit |= 1 << r
                trip |= tr << r
                self.coverage[("MATCH", "hit")] += 1
                if chain and r:
                    self.coverage[("MATCH", "chain")] += 1
        s.mt_hits |= hit
        s.mt_seen |= trip
        s.mt_idx = min(15, s.mt_idx + 1)
        if trip:
            self.coverage[("MATCH", "trip")] += 1
            if self.mt_cfg & 4:
                if self.mt_cfg & 16:  # global event flag {mt_cfg[5], mt_cfg[1:0]}
                    s.ev |= 1 << ((self.mt_cfg >> 3 & 4) | (self.mt_cfg & 3))
                    self.coverage[("MATCH", "event")] += 1
                else:
                    s.irq |= 1 << (self.mt_cfg & 3)
            if self.mt_cfg & 8:
                self._halt = True
                self.coverage[("MATCH", "halt")] += 1
        return hit, trip

    def _ext(self, instr, xop, ui_in, next_pc):
        """An extension instruction (PUSH / PULL encoding, bit 4 set). Returns
        True if it stalls. While the timeout's T is set, the ones that wait
        give up instead (without their effect)."""
        s, arg = self.state, instr & 0xF
        name = EXT_OPS[xop]

        def wait_or_give_up(cond):
            if cond:
                s.pc = next_pc
                self.coverage[("EXT", name, "release")] += 1
                return False
            if s.t_flag:
                s.pc = next_pc
                self.coverage[("EXT", name, "timeout")] += 1
                return False
            self.coverage[("EXT", name, "stall")] += 1
            return True

        if xop == 0:  # WAIT EDGE
            pin, pol = arg & 7, arg >> 3 & 1
            return wait_or_give_up((ui_in >> pin & 1) == pol and (s.edge_last >> pin & 1) != pol)
        if xop == 1:  # WAIT ANY: X = the source bits in the mask X
            src = [s.ev, ui_in, ~ui_in & 0xFF, s.irq][arg & 3]
            hit = src & s.x
            self.coverage[("WAIT_ANY", ANY_SRCS[arg & 3])] += 1
            if not hit and not s.t_flag:
                self.coverage[("EXT", name, "stall")] += 1
                return True
            if hit and arg & 4:  # clear the flags that fired
                if arg & 3 == 0:
                    s.ev &= ~hit
                elif arg & 3 == 3:
                    s.irq &= ~hit
            self.coverage[("EXT", name, "release" if hit else "timeout")] += 1
            s.x = hit
            s.pc = next_pc
            return False
        if xop == 2:  # TMO
            self._tmo_set = arg & 1
            self.coverage[("EXT", name, "arm" if arg & 1 else "disarm")] += 1
        elif xop == 3:  # TIME16: {Y, X} = the timer, which restarts
            s.x, s.y = self._tmr_val16 & 0xFF, self._tmr_val16 >> 8
            self._tmr_read = True
            self.coverage[("EXT", name, "wide" if self._tmr_val16 > 0xFF else "narrow")] += 1
        elif xop == 4:  # MATCH: the matcher on ISR, no push
            hit, trip = self._match(s.isr)
            s.flag_z, s.flag_c = int(hit != 0), int(trip != 0)
            if arg & 1:
                s.isr = s.isr_count = 0
            self.coverage[("EXT", name, "hit" if hit else "miss")] += 1
        elif xop == 5:  # LOAD
            cur = ((s.y & 7) << 8) | s.x
            ld_ret = s.mem_rv and s.rd_is_ld and s.ld_pend
            if not (s.ld_addr == cur and (s.ld_valid or ld_ret)):
                if not s.ld_pend:
                    self._mev["ld_start"] = cur
                self.coverage[("EXT", name, "stall")] += 1
                return True  # (never gives up: the memory always answers)
            byte = s.ld_data if s.ld_valid else self._q_before
            if arg & 2:
                s.isr, s.isr_count = byte, 8
            else:
                s.osr, s.osr_count = byte, 8
            if arg & 1:
                s.x, s.y = self._yx_inc()
            self._mev["load_done"] = True
            self.coverage[("EXT", name, "valid" if s.ld_valid else "bypass")] += 1
        elif xop == 6:  # STORE
            if s.wb_valid:
                self.coverage[("EXT", name, "stall")] += 1
                return True
            self._mev["store"] = (((s.y & 7) << 8) | s.x, s.osr if arg & 2 else s.isr)
            if arg & 1:
                s.x, s.y = self._yx_inc()
            self.coverage[("EXT", name, "done")] += 1
        else:  # PEEK: the byte the next PULL takes, which stays
            if self.tx_empty:
                if arg & 4:  # non-blocking
                    self.coverage[("EXT", name, "empty")] += 1
                    s.pc = next_pc
                    return False
                return wait_or_give_up(False)
            v = self._pull_byte()
            if arg & 3 == 0:
                s.x = v
            elif arg & 3 == 1:
                s.y = v
            elif arg & 3 == 2:
                s.isr, s.isr_count = v, 8
            else:
                s.osr, s.osr_count = v, 8
            self.coverage[("EXT", name, "release")] += 1
        s.pc = next_pc
        return False

    def _yx_inc(self):
        v = ((self.state.y << 8) | self.state.x) + 1
        return v & 0xFF, (v >> 8) & 0xFF

    def _alu(self, instr):
        s = self.state
        aop, form = (instr >> 2) & 7, instr & 3
        regs = [s.x, s.y, s.isr, s.osr]
        if aop >= 6:  # INC / DEC
            d, v = regs[form], 1
        else:
            d = s.y if form == 1 else s.x
            v = [s.y, s.x, s.isr, s.osr][form]
        if aop in (1, 5, 7):  # SUB, CMP, DEC: d + ~v + 1
            total = d + (~v & 0xFF) + 1
        elif aop in (0, 6):
            total = d + v
        else:
            total = None
        if total is None:
            res = [0, 0, d & v, d | v, d ^ v][aop]
            carry = 0
        else:
            res, carry = total & 0xFF, total >> 8 & 1
        s.flag_z, s.flag_c = int(res == 0), carry
        if aop != 5:  # CMP: flags only
            if aop >= 6:
                name = ALU_TARGETS[form].lower()
            else:
                name = "y" if form == 1 else "x"
            setattr(s, name, res)
        self.coverage[("ALU", ALU_OPS[aop])] += 1

    def _execute(self, instr, ui_in):
        s = self.state
        if s.delay_cnt:
            s.delay_cnt -= 1
            self.coverage[("DELAY", "wait")] += 1
            return instr
        stalled = False
        op = instr >> 13
        sel = (instr >> 5) & 7
        low = instr & 0x1F
        count = shift_count(instr)
        mask = 0xFF >> (8 - count)
        pc_mask = self.imem_depth - 1  # RTL PC is just wide enough for IMEM, so it wraps
        next_pc = self._pc_next(s.pc)  # (WRAP)
        if self.wrap_en and s.pc == self.wrap_top:
            self.coverage[("WRAP", "wrapped")] += 1
        if not (op == OP_PUSH and (instr >> 4) & 1 and sel == 5):
            self._mev["ld_drop"] = True  # anything but LOAD drops a LOAD in progress

        if op == OP_JMP:
            if sel == 0:
                taken = True
            elif sel == 1:
                taken = s.x == 0
            elif sel == 2:
                taken = s.x != 0
                if taken:
                    s.x = (s.x - 1) & 0xFF
            elif sel == 3:
                taken = s.y == 0
            elif sel == 4:
                taken = s.y != 0
                if taken:
                    s.y = (s.y - 1) & 0xFF
            elif sel == 5:
                taken = s.x != s.y
            else:  # PIN0 / PIN1 (the line coder's view while it receives)
                taken = bool((self._in_pins(ui_in) >> (sel - 6)) & 1)
            self.coverage[("JMP", JMP_CONDS[sel] or "ALWAYS", "taken" if taken else "not_taken")] += 1
            s.pc = (low & pc_mask) if taken else next_pc

        elif op == OP_WAIT:
            pol = (instr >> 7) & 1
            if sel & 3 == WAIT_BIT:
                done = not pol or self._bc_pending_before
                self.coverage[("WAIT_BIT", "realign" if not pol else ("release" if done else "stall"))] += 1
            elif sel & 3 == WAIT_IRQ:
                glob, keep = low >> 4 & 1, low >> 3 & 1
                flags, bit = (s.ev, low & 7) if glob else (s.irq, low & 3)
                done = (flags >> bit & 1) == pol
                if done and pol and not keep:
                    if glob:
                        s.ev &= ~(1 << bit)
                    else:
                        s.irq &= ~(1 << bit)
                self.coverage[("WAIT_IRQ", f"pol{pol}", "release" if done else "stall")] += 1
                if glob:
                    self.coverage[("WAIT_EV", "keep" if keep else "take", "release" if done else "stall")] += 1
            elif sel & 3 == WAIT_SYNC:
                done = bool(s.sync_rel)
                if done:
                    self._take = 1
                elif s.t_flag:  # timed out: leaves the barrier
                    self._leave = 1
                else:
                    self._arrive = 1
                self.coverage[("WAIT_SYNC", "release" if done else "stall")] += 1
            else:
                done = ((ui_in >> (low & 7)) & 1) == pol
            self.coverage[("WAIT", f"pol{pol}", "release" if done else "stall")] += 1
            if done:
                s.pc = next_pc
            elif s.t_flag:  # the timeout ran out: go on without waiting
                s.pc = next_pc
                self.coverage[("TMO", "abort_wait")] += 1
            else:
                stalled = True

        elif op == OP_IN:
            in_pins = self._in_pins(ui_in)
            src = {0: in_pins, 1: s.x, 2: s.y, 3: 0, 4: self._tmr_val, 5: self._rand,
                   6: s.isr, 7: s.osr}[sel]
            if sel == 0 and s.crc_feed & 2:  # highest of the n bits first
                self._crc_feed(bitrev8(((in_pins & mask) << (8 - count)) & 0xFF), count)
            if sel == 5:
                self._draw = True
            if sel == 4:  # TIMER: read and restart
                self._tmr_read = True
                if self._tmr_val == 0xFF:
                    self.coverage[("TIMER", "saturated")] += 1
            s.isr = ((s.isr << count) | (src & mask)) & 0xFF
            s.isr_count = min(8, s.isr_count + count)
            self.coverage[("IN", IN_SRCS[sel])] += 1
            self.coverage[("IN_COUNT", count)] += 1
            s.pc = next_pc

        elif op == OP_OUT:
            data = s.osr & mask
            if sel == 0 and s.crc_feed & 1:  # LSB first
                self._crc_feed(s.osr, count)
            if sel == 0:
                if s.lc_tx:  # line coder: only the coded pin(s) change
                    s.pins_out = self._lc_pins_out()
                else:
                    s.pins_out = (s.pins_out & ~mask & 0xFF) | data
            elif sel == 1:
                s.x = data
            elif sel == 2:
                s.y = data
            elif sel == 4:
                s.pins_oe = (s.pins_oe & ~mask & 0xFF) | data
            elif sel == 6:
                s.isr = data
            s.pc = data & pc_mask if sel == 5 else next_pc
            if sel == 5 and count >= 6:  # far jump
                s.bank = data >> 5 & 7
            s.osr = s.osr >> count
            s.osr_count = max(0, s.osr_count - count)
            self.coverage[("OUT", OUT_DESTS[sel])] += 1
            self.coverage[("OUT_COUNT", count)] += 1

        elif op == OP_PUSH and (instr >> 4) & 1:
            stalled = self._ext(instr, sel, ui_in, next_pc)

        elif op == OP_PUSH:
            is_pull = (instr >> 7) & 1
            flag_6 = (instr >> 6) & 1
            blk = (instr >> 5) & 1
            if is_pull:
                if flag_6 and s.osr_count != 0:
                    s.pc = next_pc
                    self.coverage[("PULL", "IfE_skip")] += 1
                elif self.tx_empty:
                    if not blk:
                        s.pc = next_pc
                        self.coverage[("PULL", "empty_skip")] += 1
                    elif s.t_flag:
                        s.pc = next_pc
                        self.coverage[("TMO", "abort_pull")] += 1
                    else:
                        stalled = True
                        self.coverage[("PULL", "empty_stall")] += 1
                elif self.route_pull_mem:
                    s.osr = s.pf_q
                    s.osr_count = 8
                    s.pc = next_pc
                    self._mev["pull_mem"] = True
                    self.coverage[("DMEM", "pull")] += 1
                else:
                    s.osr = self.tx_fifo.read()
                    s.osr_count = 8
                    s.pc = next_pc
                    self.coverage[("PULL", "ok")] += 1
            else:
                # the matcher sees every byte pushed, or dropped by a non-blocking PUSH
                if not (flag_6 and s.isr_count != 8) and (not self.rx_full or not blk):
                    self._match(s.isr)
                if flag_6 and s.isr_count != 8:
                    s.pc = next_pc
                    self.coverage[("PUSH", "IfF_skip")] += 1
                elif self.rx_full:
                    if not blk:
                        s.pc = next_pc
                        self.coverage[("PUSH", "full_skip")] += 1
                    elif s.t_flag:
                        s.pc = next_pc
                        self.coverage[("TMO", "abort_push")] += 1
                    else:
                        stalled = True
                        self.coverage[("PUSH", "full_stall")] += 1
                elif self.route_push_mem:
                    self._mev["push_mem"] = True  # the write buffer takes ISR (as it was)
                    if self.rx_ring and s.rx_cnt + 1 == self.rx_len12:
                        self.coverage[("DMEM", "rx_wrap")] += 1
                    s.isr = 0
                    s.isr_count = 0
                    s.pc = next_pc
                    self.coverage[("DMEM", "push")] += 1
                else:
                    self.rx_fifo.write(s.isr & 0xFF)
                    s.isr = 0
                    s.isr_count = 0
                    s.pc = next_pc
                    self.coverage[("PUSH", "ok")] += 1

        elif op == OP_MOV:
            mov_op = (instr >> 3) & 3
            mov_src = instr & 7
            src_val = {
                0: ui_in,
                1: s.x,
                2: s.y,
                3: 0,
                4: int(s.crc == self._crc_cfg()[1] and not s.lc_err),
                5: s.crc >> 24,
                6: s.isr,
                7: s.osr,
            }.get(mov_src, 0) & 0xFF
            if mov_op == 1:
                result = (~src_val) & 0xFF
            elif mov_op == 2:
                result = bitrev8(src_val)
            elif mov_op == 3:
                result = self._status(mov_src)
                self.coverage[("STATUS", STATUS_SRCS[mov_src])] += 1
            else:
                result = src_val
            if sel == 0:
                s.pins_out = result
            elif sel == 1:
                s.x = result
            elif sel == 2:
                s.y = result
            elif sel == 3:  # FRAME: the matcher starts a new frame
                s.mt_idx = s.mt_hits = 0
            elif sel == 4:  # ALU
                self._alu(instr)
            elif sel == 6:
                s.isr = result
            elif sel == 7:
                s.osr = result
                s.osr_count = 8
            s.pc = (result & pc_mask) if sel == 5 else next_pc
            if sel == 5:  # far jump: bits 7:5 are the bank
                s.bank = result >> 5 & 7
            self.coverage[("MOV", MOV_DESTS[sel])] += 1
            if sel != 4:
                self.coverage[("MOV_SRC", MOV_SRCS[mov_src])] += 1
                self.coverage[("MOV_OP", MOV_OPS[mov_op] or "NONE")] += 1

        elif op == OP_SET:
            if sel == 0:
                s.pins_out = low
            elif sel == 1:
                s.x = low
            elif sel == 2:
                s.y = low
            elif sel == 3:
                s.crc_feed = (low >> 1) & 3
                if low & 1:
                    s.crc_sel = low >> 4 & 1
                    s.crc = (self.crc_init_b << 16) if s.crc_sel else self.crc_init
                elif low & 8:
                    s.crc = (s.crc << 8) & 0xFFFFFFFF
            elif sel == 4:
                s.pins_oe = low
            elif sel == 6:  # FIFO transactions: RX commit / discard, TX commit / rewind; TX flush
                # the memory buffers' marks are always on
                for bit, name in enumerate(("rx_commit", "rx_discard", "tx_commit", "tx_rewind", "tx_flush")):
                    if low >> bit & 1:
                        self._mev[name] = True
                if low & 16:
                    self.tx_fifo.rd = self.tx_fifo.rd_mark = self.tx_fifo.wr
                if self.txn:
                    rx, tx = self.rx_fifo, self.tx_fifo
                    if low & 2:  # discard wins over commit
                        rx.wr = rx.wr_mark
                    if low & 1:
                        rx.wr_mark = rx.wr
                    if low & 8:  # rewind wins over commit
                        tx.rd = tx.rd_mark
                    if low & 4:
                        tx.rd_mark = tx.rd
            elif sel == 7:  # SET OSR, imm8 (no delay: the field is the immediate)
                s.osr = ((instr >> 3) & 0xE0) | low
                s.osr_count = 8
            self.coverage[("SET", SET_DESTS[sel])] += 1
            s.pc = next_pc

        elif (instr >> 7) & 1:  # CALL / RET / SKIP
            if (instr >> 6) & 1 and (instr >> 5) & 1:
                z, c = s.flag_z, s.flag_c
                if low & 8:  # the timeout: [0] clear T, set !T
                    skip = (not s.t_flag) if low & 1 else bool(s.t_flag)
                    self.coverage[("SKIP", SKIP_TMO[low & 1])] += 1
                else:
                    skip = [z, not z, c, not c, c and not z, (not c) or z, True, False][low & 7]
                    self.coverage[("SKIP", SKIP_CONDS[low & 7])] += 1
                s.pc = self._pc_next(next_pc) if skip else next_pc
                self.coverage[("SKIP", "skip" if skip else "next")] += 1
            elif (instr >> 6) & 1:
                s.bank, s.pc = s.link >> 5 & 7, s.link & 0x1F
                self.coverage[("CALL", "ret")] += 1
            else:
                s.link = (s.bank << 5) | next_pc
                s.pc = low
                self.coverage[("CALL", "call")] += 1
        else:  # IRQ: set or clear a flag (index[4]: a global event flag)
            clear = (instr >> 6) & 1
            if low & 16:
                if clear:
                    s.ev &= ~(1 << (low & 7))
                else:
                    s.ev |= 1 << (low & 7)
                self.coverage[("EV", "clear" if clear else "set")] += 1
            elif clear:
                s.irq &= ~(1 << (low & 3))
            else:
                s.irq |= 1 << (low & 3)
            self.coverage[("IRQ", "clear" if clear else "set")] += 1
            s.pc = next_pc

        field = (instr >> 8) & 0x1F
        if field & 0x10:  # side-set (PINCTL pin, 1 after reset), even while stalled
            p = self.side_pin & 7
            s.pins_out = (s.pins_out & ~(1 << p) & 0xFF) | (((field >> 3) & 1) << p)
            self.coverage[("SIDE", (field >> 3) & 1)] += 1
        if not stalled:
            s.delay_cnt = (0 if (op == OP_SET and sel == 7) else field & 7) + self._jit
            if self.jit_mask:
                self._draw = True
            if self._jit:
                self.coverage[("JITTER", "added")] += 1
        return instr


def coverage_goals(include_unimplemented=False, include_out_pc=True, include_mov_pc=True,
                   include_ext=False):
    goals = set()
    if include_ext:  # extension instructions, data memory, timeout, WRAP (looping programs)
        goals |= {("EXT", "WAIT_EDGE", o) for o in ("release", "stall", "timeout")}
        goals |= {("EXT", "WAIT_ANY", o) for o in ("release", "stall", "timeout")}
        goals |= {("WAIT_ANY", src) for src in ANY_SRCS}
        goals |= {("EXT", "TMO", o) for o in ("arm", "disarm")} | {("EXT", "TIME16", "narrow")}
        goals |= {("EXT", "MATCH", o) for o in ("hit", "miss")}
        goals |= {("EXT", "LOAD", o) for o in ("stall", "bypass")}
        goals |= {("EXT", "STORE", o) for o in ("done", "stall")}
        # (PEEK / PUSH / PULL giving up on a timeout depend on the buffer setup:
        # test_dmem.py checks them)
        goals |= {("EXT", "PEEK", o) for o in ("release", "stall", "empty")}
        goals |= {("TMO", o) for o in ("expired", "abort_wait")}
        goals |= {("DMEM", o) for o in ("push", "pull", "prefetch", "rx_wrap")}
        goals |= {("SKIP", c) for c in SKIP_TMO} | {("WRAP", "wrapped")}
    for cond in ["ALWAYS"] + JMP_CONDS[1:]:
        outcomes = ["taken"] if cond == "ALWAYS" else ["taken", "not_taken"]
        goals |= {("JMP", cond, o) for o in outcomes}
    goals |= {("WAIT", f"pol{p}", o) for p in (0, 1) for o in ("stall", "release")}
    goals |= {("WAIT_BIT", o) for o in ("realign", "stall", "release")}
    goals |= {("WAIT_IRQ", f"pol{p}", o) for p in (0, 1) for o in ("stall", "release")}
    goals |= {("IRQ", o) for o in ("set", "clear")}
    goals |= {("CALL", o) for o in ("call", "ret")}
    goals |= {("LINE", o) for o in ("stuff_rx", "stuff_tx")}
    goals |= {("IN", s) for s in IN_SRCS}
    goals |= {("OUT", d) for d in OUT_DESTS if include_out_pc or d != "PC"}
    goals |= {("SET", d) for d in SET_DESTS}
    goals |= {("IN_COUNT", n) for n in range(1, 9)}
    goals |= {("OUT_COUNT", n) for n in range(1, 9)}
    mov_dests = [d for d in MOV_DESTS if include_mov_pc or d != "PC"]
    goals |= {("MOV", d) for d in mov_dests}
    goals |= {("MOV_SRC", s) for s in MOV_SRCS}
    goals |= {("MOV_OP", o or "NONE") for o in MOV_OPS}
    goals |= {("STATUS", src) for src in STATUS_SRCS}
    goals |= {("SIDE", v) for v in (0, 1)} | {("DELAY", "wait")}
    goals |= {("MATCH", o) for o in ("hit", "chain", "trip", "halt")} | {("JITTER", "added")}
    goals |= {("ALU", o) for o in ALU_OPS}
    goals |= {("SKIP", c) for c in SKIP_CONDS} | {("SKIP", o) for o in ("skip", "next")}
    goals |= {("EV", o) for o in ("set", "clear")} | {("CRC", "hold")}
    if include_unimplemented:
        goals |= {("UNIMPL", OP_NAMES[op]) for op in UNIMPLEMENTED_OPS}
    return goals


def coverage_report(coverage, goals):
    missed = sorted(goals - set(coverage), key=str)
    hit = len(goals) - len(missed)
    lines = [f"Functional coverage: {hit}/{len(goals)} bins ({100 * hit / len(goals):.1f}%)"]
    for key in sorted(goals, key=str):
        lines.append(f"  {'/'.join(str(k) for k in key):<28} {coverage.get(key, 0)}")
    return "\n".join(lines), missed
