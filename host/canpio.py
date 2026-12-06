# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""Classical CAN (2.0A, 11-bit identifiers) as state machine programs.

Nothing in the chip is specific to CAN: the line coder does CAN's bit
stuffing (a bit of the opposite value after 5 equal bits), the CRC unit
checks CRC15, the bit clock follows the bus edges, and the two state machines
split the work. Loaded over SPI like any other program.

    SM0  transmitter (banks 0 and 2): sends the frame the host queued, reads
         every bit back from the bus and backs off when it loses arbitration
         (the frame is re-sent from the TX FIFO, so a lost frame is retried
         as soon as the bus is free). Also drives the ACK slot for SM1, since
         SM0 owns the pin.
    SM1  receiver (banks 1, 3 and half of 2): receives every frame, checks
         its CRC, ACKs good frames from other nodes and hands them to the host.

Pin: state machine pin 0, the bus, dominant = 0. Either an open-drain pad
(uio[7], pin0=PAD_OD: a wired-AND bus, as on the I2C link of the test rig) or
a CAN transceiver with TXD on uo_out[0] and RXD on ui_in[0] (pad=False).

IRQ flags (shared by the two state machines):
    F_GO     host: a frame is queued; SM0 clears it when the frame is done
    F_TXING  SM0: our own frame is on the bus (SM1 doesn't ACK or keep it)
    F_IDLE   SM1: the bus has been recessive for 11 bits (SM0 may start)
    F_ACK    SM1 -> SM0: drive the ACK slot now

TX FIFO (SM0, transactions on): [nbits - 1, frame bits from SOF to the end
of the CRC, LSB first]; the stuff bits are the line coder's. RX FIFO of SM0:
one byte per frame sent, the level seen in the ACK slot (0 = ACKed).

RX FIFO (SM1, transactions on): each good frame from another node,
[ID[10:3], ID[2:0] RTR IDE r0 (bits 5:0), DLC, data...], committed once its
CRC has checked out.

Not handled: extended (29-bit) frames are not received (their CRC never
checks out, so they're dropped without an ACK), and no error or overload
frames are sent: a bad frame is dropped, and a lost or broken transmission is
retried.
"""

import pioemu as P

PINS, X, Y, NULL, PINDIRS, PC, ISR, OSR = P.PINS, P.X, P.Y, P.NULL, P.PINDIRS, P.PC, P.ISR, P.OSR

F_GO, F_TXING, F_IDLE, F_ACK = 0, 1, 2, 3
L_RX, L_TX, L_RESTART = P.LINE_RX, P.LINE_TX, P.LINE_RESTART
CPB_MAX = 64      # state machine cycles per bit: the clock divider keeps it in 24-64
CPB_MIN = 24
IDLE_BITS = 11    # ACK delimiter, EOF and intermission: then the bus is free


def timing(sm_hz, bitrate):
    """(clock divider, state machine cycles per bit) for a bit rate."""
    div = max(1, -(-sm_hz // (bitrate * CPB_MAX)))
    cpb = sm_hz / div / bitrate
    assert cpb >= CPB_MIN, "state machine clock too slow for this bit rate"
    return div, cpb


def _nops(a, cycles, words):
    """Exactly `words` no-op words lasting `cycles` cycles in all (at most 8 each)."""
    assert words <= cycles <= 8 * words, (cycles, words)
    for i in range(words):
        n = cycles // words + (1 if i < cycles % words else 0)
        a(P.mov(NULL, NULL, delay=n - 1))


def program(cpb):
    """Both state machines' code (all four banks) for cpb cycles per bit."""
    half = cpb / 2
    a = P.Asm()

    # ---- bank 0: SM0, idle and transmit -------------------------------------
    a.org(0)
    a.label("idle")
    a(P.status(X, F_ACK))
    a.jmp("ack", P.X_DEC)                         # SM1 wants the ACK slot driven
    a(P.status(X, F_GO))
    a.jmp("idle", P.NOT_X)
    a(P.status(X, F_IDLE))
    a.jmp("idle", P.NOT_X)
    a(P.irq(F_TXING),
      P.set_(P.SET_LINE, L_TX | L_RESTART),       # first strobe half a bit from now
      P.pull(), P.out(Y, 8))                      # Y: frame bits - 1
    a.label("tx")
    a(P.pull(ife=1),
      P.mov(ISR, NULL), P.in_(OSR, 1), P.mov(X, ISR),   # X: the bit about to go out
      P.wait_bit())
    # out at the strobe (a bit boundary); read the bus back near mid-bit
    # (jmp PIN0 sees the pin 2 cycles late, through the synchronizer)
    d = max(0, min(14, round(half) - 1))
    a(P.out(PINS, 1, delay=min(7, d)), P.mov(NULL, NULL, delay=d - min(7, d)))
    a.jmp("t1", P.PIN0)
    a.jmp("lost", P.X_DEC)                        # sent recessive, bus dominant
    a.jmp("nx")
    a.label("t1")
    a.jmp("lost", P.NOT_X)                        # sent dominant, bus recessive: bit error
    a.label("nx")
    a.jmp("tx", P.Y_DEC)
    a.far("txend")
    a.label("lost")                               # back off; the frame is sent again
    a(P.set_(P.SET_LINE, 0), P.irq(F_TXING, clear=True),
      P.set_(P.SET_FIFO, P.FIFO_TX_REWIND))
    a.label("rel")
    a(P.set_(PINS, 1))
    a.jmp("idle")
    a.label("ack")
    a(P.set_(PINS, 0), P.wait_irq(0, F_ACK))
    a.jmp("rel")

    # ---- bank 2, words 0-12: SM0, the end of a frame -------------------------
    a.org(2)
    a.label("txend")
    a(P.wait_bit(),                               # the last bit (and any stuff bit) is out
      P.set_(P.SET_LINE, 0), P.set_(PINS, 1),     # CRC delimiter
      P.wait_bit(realign=True), P.wait_bit(),     # mid-delimiter
      P.wait_bit(),                               # mid-ACK slot
      P.mov(ISR, NULL), P.in_(PINS, 1), P.push(blk=0),   # 0: ACKed
      P.set_(P.SET_FIFO, P.FIFO_TX_COMMIT | P.FIFO_RX_COMMIT),
      P.irq(F_TXING, clear=True), P.irq(F_GO, clear=True),
      P.mov(PC, NULL))                            # bank 0 word 0: idle

    # ---- bank 1: SM1, wait for a free bus, then the arbitration field --------
    a.org(1)
    a.label("iw0")
    a(P.set_(Y, IDLE_BITS - 1))
    a.label("iw")
    a(P.wait_bit())
    a.jmp("iwr", P.PIN0)
    a.jmp("iw0")
    a.label("iwr")
    a.jmp("iw", P.Y_DEC)
    a(P.irq(F_IDLE))
    a(P.wait(0, 0),                               # SOF
      P.set_(P.SET_LINE, L_RX | L_RESTART),       # strobes mid-bit from here on
      P.irq(F_IDLE, clear=True),
      P.set_(P.SET_CRC, P.CRC_RESTART | P.CRC_IN),
      P.wait_bit())                               # SOF (a 0 leaves the CRC at 0)
    a(P.set_(X, 7))
    a.call("inb1")
    a(P.push(blk=0))                              # ID[10:3]
    a(P.set_(X, 2))
    a.call("inb1")                                # ID[2:0]
    a(P.set_(Y, 1), P.wait_bit(), P.in_(PINS, 1))  # RTR: Y = 1 if set
    a.jmp("r", P.PIN0)
    a(P.set_(Y, 0))
    a.label("r")
    a(P.set_(X, 1))
    a.call("inb1")                                # IDE, r0
    a(P.push(blk=0))
    a.far("dlc")
    a.org(1, 28)
    _inb(a, "inb1")

    # ---- bank 3: SM1, DLC, data and CRC ---------------------------------------
    a.org(3)
    a.label("dlc")
    a(P.wait_bit(), P.in_(PINS, 1))               # DLC[3]: 8 or more is 8 bytes
    a.jmp("big", P.PIN0)
    a(P.set_(X, 2))
    a.call("inb3")
    a(P.mov(X, ISR), P.push(blk=0))               # X = DLC
    a.jmp("dl0")
    a.label("big")
    a(P.set_(X, 2))
    a.call("inb3")
    a(P.push(blk=0), P.set_(X, 8))
    a.label("dl0")
    a.jmp("d1", P.NOT_Y)
    a(P.set_(X, 0))                               # remote frame: no data
    a.label("d1")
    a(P.mov(Y, X))
    a.jmp("dl", P.Y_DEC)
    a.jmp("crc")
    a.label("dl")
    a(P.set_(X, 7))
    a.call("inb3")
    a(P.push(blk=0))
    a.jmp("dl", P.Y_DEC)
    a.label("crc")
    a(P.set_(X, 14))
    a.call("inb3")
    a(P.mov(Y, P.MOV_CRC_OK),
      P.wait_bit(),                               # CRC delimiter (after any stuff bit)
      P.set_(P.SET_LINE, 0))                      # raw pin: no stuffing from here
    a.far("post")
    a.org(3, 28)
    _inb(a, "inb3")

    # ---- bank 2, words 16-31: SM1, ACK -----------------------------------------
    # From the mid-delimiter strobe, F_ACK is set at cycle 9 + delay; SM0 sees
    # it and pulls the bus low about 4 cycles later: aim for the bit boundary.
    a.org(2, 16)
    a.label("post")
    a.jmp("bad", P.NOT_Y)                         # CRC error
    a(P.status(X, F_TXING))
    a.jmp("bad", P.X_DEC)                         # our own frame
    _nops(a, max(2, min(16, round(half) - 13)), 2)
    a(P.irq(F_ACK),
      P.wait_bit())                               # mid-ACK (re-aligned on our edge)
    _nops(a, max(2, min(16, round(half) - 8)), 2)
    a(P.irq(F_ACK, clear=True),
      P.set_(P.SET_FIFO, P.FIFO_RX_COMMIT))
    a.jmp("iwf")
    a.label("bad")
    a(P.set_(P.SET_FIFO, P.FIFO_RX_DISCARD))
    a.label("iwf")
    a.far("iw0")
    return a


def _inb(a, label):
    """Shift X + 1 bits into ISR, one per strobe."""
    a.label(label)
    a(P.wait_bit(), P.in_(PINS, 1))
    a.jmp(label, P.X_DEC)
    a(P.ret())


# ---------------------------------------------------------------------------
# Frames
# ---------------------------------------------------------------------------

def crc15(bits):
    crc = 0
    for b in bits:
        nxt = b ^ ((crc >> 14) & 1)
        crc = (crc << 1) & 0x7FFF
        if nxt:
            crc ^= 0x4599
    return crc


def frame_bits(ident, data=(), rtr=False, dlc=None):
    """SOF to the end of the CRC, unstuffed."""
    data = [] if rtr else list(data)
    dlc = len(data) if dlc is None else dlc
    assert 0 <= ident < 0x800 and len(data) <= 8 and 0 <= dlc <= 15
    bits = [0] + [(ident >> (10 - i)) & 1 for i in range(11)] + [int(rtr), 0, 0]
    bits += [(dlc >> (3 - i)) & 1 for i in range(4)]
    for byte in data:
        bits += [(byte >> (7 - i)) & 1 for i in range(8)]
    crc = crc15(bits)
    return bits + [(crc >> (14 - i)) & 1 for i in range(15)]


def tx_bytes(bits):
    """TX FIFO bytes for SM0: [nbits - 1, bits packed LSB first]."""
    out = [len(bits) - 1]
    for i in range(0, len(bits), 8):
        out.append(sum(b << j for j, b in enumerate(bits[i:i + 8])))
    return out


def parse(rx):
    """SM1's RX bytes -> [(ident, data, rtr)]."""
    frames = []
    while len(rx) >= 3:
        ident = (rx[0] << 3) | ((rx[1] >> 3) & 7)
        rtr = bool(rx[1] & 4)
        n = 0 if rtr else min(rx[2], 8)
        frames.append((ident, list(rx[3:3 + n]), rtr))
        rx = rx[3 + n:]
    return frames


# ---------------------------------------------------------------------------
# Driver: generators like usbpio's (run() / arun() there drive them)
# ---------------------------------------------------------------------------

def _flags(mask, block):
    return ((yield P.cmd_irq_flags(mask))[1] >> (4 * block)) & 15


def _exec(*instrs):
    for i in instrs:
        yield P.cmd_exec(i)


class Can:
    def __init__(self, sm_hz, bitrate=500_000, block=0):
        self.div, self.cpb = timing(sm_hz, bitrate)
        self.block = block
        self.s0, self.s1, self.sb = P.block_sms(block)

    def setup(self, pad=True, pins=True):
        """Load and start the block's two state machines. pad: the bus is the
        open-drain pad uio[7]; otherwise a transceiver on uo_out[0] (TXD) /
        ui_in[0] (RXD). pins: also set PINCFG and give pin 0 to this block's
        first state machine (OWNER); False if the caller sets them up itself."""
        yield P.cmd_select(self.sb)
        yield P.cmd_ctrl(P.CTRL_SM_RST | P.CTRL_FIFO_CLR)
        if pins:
            yield P.cmd_pincfg(P.PAD_OD if pad else P.PAD_OFF)
            yield P.cmd_owner(*P.owner_masks({0: 2 * self.block}))
        yield P.cmd_clkdiv(self.div)
        yield P.cmd_linecfg(pin=0, idle=1, stuff=5, stuff_ones=False)
        yield P.cmd_bitclk(self.cpb, resync_pin=0)
        yield P.cmd_select(self.s1)
        for t in P.cmd_crc(*P.CRC_CAN15):
            yield t
        yield P.cmd_select(self.s0)
        banks = program(self.cpb).assemble()
        for b in sorted(banks):
            yield P.cmd_smcfg(bank=b)
            yield P.cmd_write_imem(0, banks[b])
        yield P.cmd_smcfg(bank=0, txn=True)
        yield P.cmd_select(self.s1)
        yield P.cmd_smcfg(bank=1, txn=True)
        yield P.cmd_select(self.sb)
        yield P.cmd_ctrl(P.CTRL_SM_RST)
        yield P.cmd_select(self.s0)
        yield from _exec(P.set_(PINS, 1), P.set_(PINDIRS, 1))   # recessive
        yield P.cmd_select(self.sb)
        yield P.cmd_ctrl(P.CTRL_RUN)

    def queue(self, ident, data=(), rtr=False, dlc=None):
        """Queue one frame; False if the previous one isn't done yet."""
        yield P.cmd_select(self.s0)
        if (yield from _flags(self.s0, self.block)) & (1 << F_GO):
            return False
        yield P.cmd_write_tx(tx_bytes(frame_bits(ident, data, rtr, dlc)))
        yield from _exec(P.irq(F_GO))
        return True

    def result(self):
        """None while the frame is going out (or waiting for the bus), then
        True if it was ACKed."""
        yield P.cmd_select(self.s0)
        st = (yield P.cmd_status())[0]
        if st & P.ST_RX_EMPTY:
            return None
        return (yield P.cmd_read_rx(1))[1] == 0

    def send(self, ident, data=(), rtr=False, dlc=None, polls=1000):
        """Queue a frame and wait until it has gone out: True if ACKed."""
        for _ in range(polls):
            if (yield from self.queue(ident, data, rtr, dlc)):
                break
        else:
            raise TimeoutError("previous CAN frame never finished")
        for _ in range(polls):
            res = yield from self.result()
            if res is not None:
                return res
        raise TimeoutError("CAN frame never went out")

    def received(self, limit=64):
        """Frames received since the last call: [(ident, data, rtr)]."""
        yield P.cmd_select(self.s1)
        rx = []
        for _ in range(limit):
            st = (yield P.cmd_status())[0]
            if st & P.ST_RX_EMPTY:
                break
            rx += (yield P.cmd_read_rx(1))[1:]
        yield P.cmd_select(self.s0)
        return parse(rx)
