# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""Low-speed USB as state machine programs, and the host-side driver for them.

Runs on CPython (the cocotb tests) and MicroPython. Packet builders and the
line codec are in usbls.py.

Pins: physical pins 1-3 on push-pull pads: uio[6] D+, uio[5] D-, uio[4] the
device's pull-up (1.5 kOhm to D-). The state machines use pin base 1, so their
pin 0 is D+, pin 1 is D- and pin 2 the pull-up. The line coder does NRZI and
bit stuffing on D+, with D- as its complement; while receiving, JMP PIN0 reads
the decoded bit and JMP PIN1 reads 1 during SE0.

Byte order: bits shift into ISR first-received-first, so every byte the
programs push arrives bit-reversed (rev8); the driver turns them back.
"""

import pioemu as P
import usbls as U
from pioemu import ISR, NULL, OSR, PC, PINDIRS, PINS, X, Y

# State machine pin values (pin base 1): bit 0 D+, bit 1 D-, bit 2 pull-up
DEV_J, DEV_SE0, DEV_IDLE_DIRS, DEV_TX_DIRS = 0b110, 0b100, 0b100, 0b111
DEV_NO_PULLUP_DIRS = 0b000
HOST_J, HOST_SE0, HOST_IDLE_DIRS, HOST_TX_DIRS = 0b010, 0b000, 0b000, 0b011

SYNC = 0x80  # 0000 0001, LSB first
EOP_SE0_BITS = 2
KEEPALIVE_BITS = 1500  # 1 ms

# Device flags (the shared IRQ flags)
F_OUT_READY = 0    # driver: an OUT / SETUP DATA packet may be accepted (cleared when one is)
F_AWAIT_ACK = 2    # device: an IN reply went out, waiting for the host's ACK
F_EXPECT_DATA = 3  # device: an OUT / SETUP token to us came, its DATA packet should follow
# Host flags
F_DONE = 0         # host: the transaction finished (reply, if any, in the RX FIFO)
F_KEEPALIVE = 1    # driver: send a keep-alive EOP every 1 ms while idle
F_GO = 2           # driver: the transaction's packets are all in the TX FIFO: send them

L_RX, L_TX, L_RESTART = P.LINE_RX, P.LINE_TX, P.LINE_RESTART


def rev(value, n=8):
    return int(("{:0%db}" % n).format(value & ((1 << n) - 1))[::-1], 2)


def _in_bits(a, n, label):
    """Shift n bits into ISR, one per bit clock strobe (X counts)."""
    a(P.set_(X, n - 1))
    a.label(label)
    a(P.wait_bit(), P.in_(PINS, 1))
    a.jmp(label, P.X_DEC)


def _rx_bytes(a, label, eop):
    """Bytes into the RX FIFO, one push per 8 bits, until SE0 (then eop)."""
    a.label(label)
    a(P.wait_bit())
    a.jmp(eop, P.PIN1)
    a(P.in_(PINS, 1), P.push(iff=1, blk=0))
    a.jmp(label)


def _tx_routines(a, tx_dirs, idle_dirs, se0, prefix, eop=True, sync=False):
    """txon: wait until the bus is J, then for the turnaround, and start
    driving J with the line coder transmitting: the first bit goes out 2.5
    bit times after J (with sync, txon goes on to send SYNC). txbits: send
    X + 1 bits from OSR, refilling it from the TX FIFO when empty. eop: SE0
    SE0 J after the last bit, then release."""
    a.label(prefix + "txon")
    a(P.wait_bit(),                               # past the last bit: the EOP has begun
      P.wait(1, 1),                               # D- high: J
      P.set_(P.SET_LINE, L_TX | L_RESTART),       # re-aligns the bit clock to now
      P.wait_bit(), P.wait_bit(),
      P.set_(PINDIRS, tx_dirs))
    a(P.set_osr(SYNC) if sync else P.ret())       # with sync: on into tx8
    a.label(prefix + "tx8")
    a(P.set_(X, 7))
    a.label(prefix + "txbits")
    a(P.pull(ife=1), P.wait_bit(), P.out(PINS, 1))
    a.jmp(prefix + "txbits", P.X_DEC)
    a(P.ret())
    if not eop:
        return
    a.label(prefix + "eop")
    a(P.wait_bit(),                               # the last bit, and any stuffed bit, is out
      P.set_(PINS, se0),
      P.wait_bit(), P.wait_bit(),
      P.wait_bit(side=1),                         # D- high: J (side-set is pin 1)
      P.set_(PINDIRS, idle_dirs), P.ret())


# ---------------------------------------------------------------------------
# Device: SM0 runs all four banks; SM1 watches for bus reset
# ---------------------------------------------------------------------------

def device_program():
    """Y holds the device address as its 7 bits arrive (rev7).

    TX FIFO (transactions on): the armed IN reply [hdr, nbits - 1, SYNC, PID,
    data..., CRC16]. hdr is the IN token's last byte as it arrives (rev8), so
    only that endpoint (at this address) gets the reply; others get NAK. A
    STALL handshake can be armed the same way. The reply is resent until the
    host ACKs it, then the TX FIFO drains.

    RX FIFO (transactions on): each accepted OUT / SETUP transaction: the
    token and the DATA packet, committed as the device ACKs it.
    """
    a = P.Asm()
    # ---- bank 0: wait for a packet and read its PID ------------------------
    a.org(0)
    a.label("idle")
    a(P.set_(P.SET_FIFO, P.FIFO_RX_DISCARD))
    a.label("idle2")                              # (keeps an uncommitted token)
    a(P.wait(0, 0),                               # D+ low: not inside a K (a packet's tail)
      P.wait(1, 0),                               # K: SYNC starts
      P.set_(P.SET_LINE, L_RX | L_RESTART))
    a.label("sync")
    a(P.wait_bit())
    a.jmp("pid", P.PIN0)                          # decoded 1: the end of SYNC
    a.jmp("idle", P.PIN1)                         # SE0
    a.jmp("sync")
    a.label("pid")
    _in_bits(a, 8, "pb")
    a(P.mov(OSR, ISR, P.MOV_BITREV),              # OSR = the PID byte
      P.push(blk=0))
    a.far("disp")
    a.org(0, 16)                                  # token, continued (OSR = PID >> 2)
    a.label("tok2")
    a(P.out(X, 1))                                # p2: 1 SETUP, 0 OUT / IN
    a.jmp("t2", P.NOT_X)
    a.label("setup")
    a(P.push(blk=0),                              # the token's last byte
      P.irq(F_EXPECT_DATA))
    a.jmp("idle2")
    a.label("t2")
    a(P.out(X, 1))                                # p3: 1 IN, 0 OUT
    a.jmp("setup", P.NOT_X)
    a.far("in")
    # SM1: bus reset (SE0 for 8 bit times) pushes an event byte
    a.org(0, 25)
    a.label("reset_watch")
    a(P.set_(X, 7))
    a.label("rw")
    a.jmp("reset_watch", P.PIN0)
    a.jmp("reset_watch", P.PIN1)
    a(P.wait_bit())
    a.jmp("rw", P.X_DEC)
    a(P.push(blk=0))
    a.jmp("reset_watch")

    # ---- bank 1: dispatch on {p1, p0}, read a token --------------------------
    a.org(1)
    a(P.mov(PC, NULL))                            # 0 special: idle
    a.jmp("token")                                # 1 token
    a.jmp("hshk")                                 # 2 handshake
    a.far("data")                                 # 3 data (words 3-4)
    a.label("ack")                                # the host ACKed our IN reply
    a(P.irq(F_AWAIT_ACK, clear=True),
      P.set_(P.SET_FIFO, P.FIFO_TX_COMMIT | P.FIFO_RX_DISCARD),
      P.mov(PC, NULL))
    a.org(1, 8)
    a.label("disp")
    a(P.out(PC, 2))
    a.label("token")
    a(P.set_(P.SET_CRC, P.CRC_RESTART | P.CRC_IN | P.CRC_SETUP_B))   # CRC5
    _in_bits(a, 7, "ta")                          # the address
    a(P.mov(X, ISR))
    a.jmp(0, P.X_NE_Y)                            # not ours: idle
    a(P.wait_bit(), P.in_(PINS, 1), P.push(blk=0))  # + endpoint bit 0: second byte
    _in_bits(a, 8, "tb")                          # ISR = the last byte (rev8)
    a(P.mov(X, P.MOV_CRC_OK))
    a.jmp(0, P.NOT_X)
    a.far("tok2")
    a.label("hshk")
    a(P.status(X, F_AWAIT_ACK))
    a.jmp(0, P.NOT_X)
    a(P.out(X, 2))                                # {p3, p2} = 0: ACK
    a.jmp("ack", P.NOT_X)
    a(P.mov(PC, NULL))

    # ---- bank 2: DATA after OUT / SETUP; IN --------------------------------
    a.org(2)
    a.label("data")
    a(P.status(X, F_EXPECT_DATA))
    a.jmp("idle_l", P.NOT_X)
    a(P.irq(F_EXPECT_DATA, clear=True),
      P.set_(P.SET_CRC, P.CRC_RESTART | P.CRC_IN))  # CRC16
    _rx_bytes(a, "db", "deop")
    a.label("deop")
    a(P.mov(X, P.MOV_CRC_OK))
    a.jmp("idle_l", P.NOT_X)                      # bad: no reply, dropped
    a(P.status(X, F_OUT_READY))
    a.jmp("nak", P.NOT_X)
    a(P.irq(F_OUT_READY, clear=True),
      P.set_(P.SET_FIFO, P.FIFO_RX_COMMIT),
      P.set_osr(U.pid_byte(U.PID_ACK)))
    a.jmp("hs")
    a.label("in2")
    a(P.pull(), P.status(X, P.STATUS_ISR_EQ_OSR))
    a.jmp("inrw", P.NOT_X)
    a(P.irq(F_AWAIT_ACK))
    a.far("send_data")
    a.label("idle_l")
    a(P.mov(PC, NULL))
    a.org(2, 24)
    a.label("in")
    a(P.set_(P.SET_FIFO, P.FIFO_TX_REWIND | P.FIFO_RX_DISCARD),
      P.status(X, P.STATUS_TX_EMPTY))
    a.jmp("in2", P.NOT_X)
    a.label("nak")
    a(P.set_osr(U.pid_byte(U.PID_NAK)))
    a.label("hs")
    a.far("send_hs")
    a.label("inrw")
    a(P.set_(P.SET_FIFO, P.FIFO_TX_REWIND))
    a.jmp("nak")

    # ---- bank 3: transmit ---------------------------------------------------
    a.org(3)
    a.label("send_hs")                            # OSR = the handshake PID
    a(P.mov(ISR, OSR))
    a.call("d_txon")
    a(P.set_osr(SYNC))
    a.call("d_tx8")
    a(P.mov(OSR, ISR))
    a.call("d_tx8")
    a.jmp("tail")
    a.org(3, 8)
    a.label("send_data")                          # OSR = hdr; the reply follows in the FIFO
    a.call("d_txon")
    a(P.pull(), P.out(X, 8))
    a.call("d_txbits")
    a.label("tail")                               # EOP, release, idle
    a(P.wait_bit(), P.set_(PINS, DEV_SE0), P.wait_bit(), P.wait_bit(),
      P.wait_bit(side=1), P.set_(PINDIRS, DEV_IDLE_DIRS), P.mov(PC, NULL))
    _tx_routines(a, DEV_TX_DIRS, DEV_IDLE_DIRS, DEV_SE0, "d_", eop=False)
    return a


# ---------------------------------------------------------------------------
# Host: SM0
# ---------------------------------------------------------------------------

REPLY_TIMEOUT_BITS = 18


def host_program(sm_hz=50_000_000, lossy_ack=False):
    """TX FIFO, per transaction: packets [nbits - 1, bytes...] (the program
    sends SYNC), at most 16 bytes, which is a token and an 8-byte DATA packet.
    The driver writes them all and then sets F_GO, so a slow host (one byte
    at a time over JTAG) never leaves a packet short. When the FIFO runs empty
    the program receives the reply; a DATA reply that arrives intact is ACKed
    (bank 3). The reply goes to the RX FIFO, and F_DONE is set. While idle,
    with F_KEEPALIVE, an EOP goes out every 1 ms.

    lossy_ack (fault injection): before ACKing, IN RAND; the ACK is dropped
    when the random byte (ANDed with the RAND mask) is 0, so the device never
    hears it and must resend. Host(ack_loss=k) sets the mask for a 2^-k chance
    and seeds the random source, so a run fails the same way every time."""
    a = P.Asm()
    # ---- bank 0: idle (keep-alive) ------------------------------------------
    a.org(0)
    a.label("top")
    a(P.set_(Y, KEEPALIVE_BITS // 250 - 1))
    a.label("ka1")
    a(P.status(X, F_GO))
    a.jmp("go_f", P.X_DEC)
    a(P.set_osr(249), P.mov(X, OSR))
    a.label("ka2")
    a(P.wait_bit())
    a.jmp("ka2", P.X_DEC)
    a.jmp("ka1", P.Y_DEC)
    a(P.status(X, F_KEEPALIVE))
    a.jmp("top", P.NOT_X)
    a(P.set_(PINDIRS, HOST_TX_DIRS), P.wait_bit(), P.set_(PINS, HOST_SE0),
      P.wait_bit(), P.wait_bit(), P.wait_bit(side=1), P.set_(PINDIRS, HOST_IDLE_DIRS))
    a.jmp("top")
    a.label("go_f")
    a(P.irq(F_GO, clear=True))
    a.far("go")
    a.org(0, 24)
    a.label("done")
    a(P.set_(P.SET_FIFO, P.FIFO_TX_FLUSH),       # drop anything left (a driver error)
      P.irq(F_DONE))
    a.jmp("top")

    # ---- bank 1: send the queued packets --------------------------------------
    a.org(1)
    a.label("go")
    a(P.status(X, P.STATUS_TX_EMPTY))
    a.jmp("rx_f", P.X_DEC)                        # all sent: receive the reply
    a(P.pull(), P.out(Y, 8))                      # Y: bits in the packet - 1
    a.call("h_txon")                              # and SYNC
    a(P.mov(X, Y))
    a.call("h_txbits")
    a.call("h_eop")
    a.jmp("go")
    a.label("rx_f")
    a.far("rx")
    _tx_routines(a, HOST_TX_DIRS, HOST_IDLE_DIRS, HOST_SE0, "h_", sync=True)

    # ---- bank 2: receive the reply ---------------------------------------------
    a.org(2)
    a.label("rx")
    # wait for K (raw D+: the line coder is off), polling every 3 cycles so
    # SYNC is caught at once; the count is the reply timeout
    polls = round(REPLY_TIMEOUT_BITS * sm_hz / U.BIT_HZ / 3)
    assert polls <= 255, "state machine clock too fast for the reply timeout"
    a(P.set_(P.SET_LINE, 0), P.set_osr(polls), P.mov(X, OSR))
    a.label("rw")
    a.jmp("k", P.PIN0)
    a.jmp("rw", P.X_DEC, delay=1)
    a.jmp("done_f")                               # timeout
    a.label("k")
    a(P.set_(P.SET_LINE, L_RX | L_RESTART))
    a.label("sy")
    a(P.wait_bit())
    a.jmp("pid", P.PIN0)
    a.jmp("done_f", P.PIN1)
    a.jmp("sy")
    a.label("pid")
    _in_bits(a, 8, "pb")
    a(P.mov(OSR, ISR, P.MOV_BITREV), P.push(blk=0),
      P.out(X, 1))                                # p0
    a.jmp("done_f", P.NOT_X)                      # handshake
    a(P.set_(P.SET_CRC, P.CRC_RESTART | P.CRC_IN))
    _rx_bytes(a, "db", "de")
    a.label("de")
    a(P.mov(X, P.MOV_CRC_OK))
    a.jmp("done_f", P.NOT_X)
    a.far("ack")                                  # intact: ACK it
    a.label("done_f")
    a.far("done")

    # ---- bank 3: ACK an intact DATA reply ---------------------------------------
    a.org(3)
    a.label("ack")
    if lossy_ack:
        a(P.in_(P.RAND, 8), P.mov(X, ISR))
        a.jmp("ack_end", P.NOT_X)                 # dropped
    a.call("a_txon")                              # and SYNC
    a(P.set_osr(U.handshake(U.PID_ACK)[0]))
    a.call("a_tx8")
    a.call("a_eop")
    a.label("ack_end")
    a.far("done")
    _tx_routines(a, HOST_TX_DIRS, HOST_IDLE_DIRS, HOST_SE0, "a_", sync=True)
    return a


# ---------------------------------------------------------------------------
# Driver. Each method is a generator: it yields SPI transactions (byte lists)
# and is sent each reply. run() drives one with a blocking transfer function
# (ESP32, JTAG rig); arun() with an async one (cocotb).
# ---------------------------------------------------------------------------

RES_OK, RES_TIMEOUT, RES_ERROR = 0, 1, 2


def run(gen, xfer):
    try:
        tx = next(gen)
        while True:
            tx = gen.send(xfer(tx))
    except StopIteration as e:
        return e.value


async def arun(gen, xfer):
    try:
        tx = next(gen)
        while True:
            tx = gen.send(await xfer(tx))
    except StopIteration as e:
        return e.value


def _packet(data):
    """TX FIFO bytes for one packet: [nbits - 1, SYNC, data...]."""
    return [8 * (1 + len(data)) - 1, SYNC] + list(data)


def _load(program, sm_mask, base, txn):
    """Load a multi-bank program (SMCFG home bank, then WRITE_IMEM per bank)."""
    banks = program.assemble()
    yield P.cmd_select(sm_mask)
    for b in sorted(banks):
        yield P.cmd_smcfg(base=base, bank=b, txn=txn)
        yield P.cmd_write_imem(0, banks[b])
    yield P.cmd_smcfg(base=base, bank=0, txn=txn)


PIN_SETUP = (P.PAD_OD, P.PAD_PP, P.PAD_PP, P.PAD_PP)   # PINCFG: uio[6:4] push-pull


def _line_setup(sm_hz, block):
    if block is not None:   # pads, and pins 1-3 to the block's first state machine
        yield P.cmd_pincfg(*PIN_SETUP)
        yield P.cmd_owner(*P.owner_masks({k: 2 * block for k in (1, 2, 3)}))
    yield P.cmd_linecfg(pin=0, diff=True, nrzi=True, idle=0, stuff=6)
    yield P.cmd_bitclk(sm_hz / U.BIT_HZ, resync_pin=0)


def _read_fifo(limit=64):
    """All bytes in the selected state machine's RX FIFO."""
    out = []
    for _ in range(limit):
        st = (yield P.cmd_status())[0]
        if st & P.ST_RX_EMPTY:
            break
        out += (yield P.cmd_read_rx(1))[1:]
    return out


def _flags(mask, block=0):
    """The IRQ flags of the block (SELECT mask stays as given)."""
    return ((yield P.cmd_irq_flags(mask))[1] >> (4 * block)) & 15


def _exec(*instrs):
    for i in instrs:
        yield P.cmd_exec(i)


class Host:
    """Chip as USB host (SM0).

    ack_loss=k (1-8) drops each ACK the host would send with probability
    2^-k, from the given seed: the same seed drops the same ACKs."""

    def __init__(self, sm_hz, block=0, ack_loss=0, seed=0xACE1):
        assert 0 <= ack_loss <= 8
        self.sm_hz, self.block = sm_hz, block
        self.ack_loss, self.seed = ack_loss, seed
        self.s0, self.s1, self.sb = P.block_sms(block)

    def setup(self, pins=True):
        """pins: also set the pads (PINCFG) and give pins 1-3 to this block's
        first state machine (OWNER); False if the caller sets them up itself."""
        yield P.cmd_select(self.sb)
        yield P.cmd_ctrl(P.CTRL_SM_RST | P.CTRL_FIFO_CLR)   # halt
        yield from _line_setup(self.sm_hz, self.block if pins else None)
        yield P.cmd_select(self.s0)
        for t in P.cmd_crc(*P.CRC_USB16):
            yield t
        yield from _load(host_program(self.sm_hz, lossy_ack=self.ack_loss > 0),
                         self.s0, base=1, txn=False)
        if self.ack_loss:
            yield P.cmd_rand_mask((1 << self.ack_loss) - 1)
            yield P.cmd_seed(self.seed)
        yield P.cmd_ctrl(P.CTRL_SM_RST)
        yield from _exec(P.set_(PINS, HOST_J), P.set_(PINDIRS, HOST_IDLE_DIRS))
        yield P.cmd_ctrl(P.CTRL_RUN)

    def keepalive(self, on):
        yield P.cmd_select(self.s0)
        yield from _exec(P.irq(F_KEEPALIVE, clear=not on))

    def bus_reset(self, on):
        """Drive SE0 (on), or release the bus back to J."""
        yield P.cmd_select(self.s0)
        if on:
            yield from _exec(P.set_(PINS, HOST_SE0), P.set_(PINDIRS, HOST_TX_DIRS))
        else:
            yield from _exec(P.set_(PINDIRS, HOST_IDLE_DIRS), P.set_(PINS, HOST_J))

    def transaction(self, *packets, polls=400):
        """Send a token (and a DATA packet); (result, reply bytes). An intact
        DATA reply is ACKed by the chip within the turnaround time."""
        yield P.cmd_select(self.s0)
        yield from _exec(P.irq(F_DONE, clear=True))
        queue = []
        for pkt in packets:
            queue += [8 * len(pkt) - 1] + list(pkt)
        assert len(queue) <= P.FIFO_DEPTH, "a token and at most 8 data bytes"
        yield P.cmd_write_tx(queue)
        yield from _exec(P.irq(F_GO))
        for _ in range(polls):
            if (yield from _flags(self.s0, self.block)) & (1 << F_DONE):
                break
        else:
            raise TimeoutError("USB transaction never finished")
        reply = [rev(b) for b in (yield from _read_fifo())]
        if not reply:
            return RES_TIMEOUT, []
        if (reply[0] & 3) == 3 and U.check(reply) is None:   # DATA with a bad CRC
            return RES_ERROR, reply
        return RES_OK, reply


class Device:
    """Chip as USB device (SM0; SM1 watches for bus reset)."""

    def __init__(self, sm_hz, block=0):
        self.sm_hz, self.block = sm_hz, block
        self.s0, self.s1, self.sb = P.block_sms(block)
        self.addr = 0
        self.records = []

    def setup(self, addr=0, pullup=True, pins=True):
        yield P.cmd_select(self.sb)
        yield P.cmd_ctrl(P.CTRL_SM_RST | P.CTRL_FIFO_CLR)
        yield from _line_setup(self.sm_hz, self.block if pins else None)
        yield P.cmd_select(self.s0)
        for t in P.cmd_crc(*P.CRC_USB16):
            yield t
        for t in P.cmd_crc(*P.CRC_USB5, setup_b=True):
            yield t
        yield from _load(device_program(), self.s0, base=1, txn=True)
        yield P.cmd_select(self.s1)
        yield P.cmd_smcfg(base=1, bank=0, txn=False)
        yield P.cmd_select(self.sb)
        yield P.cmd_ctrl(P.CTRL_SM_RST)
        yield P.cmd_select(self.s1)
        yield from _exec(P.jmp(device_program().labels["reset_watch"] % P.IMEM_DEPTH))
        yield P.cmd_select(self.s0)
        dirs = DEV_IDLE_DIRS if pullup else DEV_NO_PULLUP_DIRS
        yield from _exec(P.set_(PINS, DEV_J), P.set_(PINDIRS, dirs))
        yield from self.set_address(addr)
        yield from _exec(P.irq(F_OUT_READY))
        yield P.cmd_select(self.sb)
        yield P.cmd_ctrl(P.CTRL_RUN)

    def set_address(self, addr):
        self.addr = addr
        yield P.cmd_select(self.s0)
        yield from _exec(P.set_osr(rev(addr, 7)), P.mov(Y, OSR))

    def received(self):
        """The next accepted OUT / SETUP transaction: (token PID, endpoint, DATA
        packet), or None. Call accept() to take the next one."""
        yield P.cmd_select(self.s0)
        data = [rev(b) for b in (yield from _read_fifo())]
        while data:
            tok = None
            while data and (data[0] & 3) == 1 and len(data) >= 3:   # token(s)
                tok, data = data[:3], data[3:]
            if tok is None:
                break
            n = len(data)  # one DATA packet per transaction
            self.records.append((tok[0] & 0xF, ((tok[1] >> 7) | (tok[2] << 1)) & 0xF, data[:n]))
            data = data[n:]
        return self.records.pop(0) if self.records else None

    def accept(self):
        """Allow the next OUT / SETUP DATA packet (until then: NAK)."""
        yield P.cmd_select(self.s0)
        yield from _exec(P.irq(F_OUT_READY))

    def arm(self, packet, ep=0):
        """Reply to the next IN on endpoint ep with packet (DATA, or a STALL
        handshake); resent until the host ACKs it."""
        hdr = rev(U.token(U.PID_IN, self.addr, ep)[2])
        yield P.cmd_select(self.s0)
        yield P.cmd_write_tx([hdr] + _packet(packet))

    def in_done(self):
        """The armed reply was ACKed (or nothing is armed)."""
        yield P.cmd_select(self.s0)
        return bool((yield P.cmd_status())[0] & P.ST_TX_EMPTY)

    def bus_reset(self):
        """True if the bus was reset since the last call (address goes back to 0)."""
        yield P.cmd_select(self.s1)
        events = yield from _read_fifo()
        if events:
            yield from self.set_address(0)
        yield P.cmd_select(self.s0)
        return bool(events)


if __name__ == "__main__":
    for name, prog in (("device", device_program()), ("host", host_program())):
        prog.assemble()
        print(name, prog.used())
