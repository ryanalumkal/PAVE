# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""Line-level low-speed USB models for tb_pair's external USB port (usb_ext_*).

The models drive and sample D+/D- in simulated time, with their own bit rate
(nominal 1.5 Mbit/s, optionally off by a fraction to test clock recovery).
"""

from cocotb.triggers import Edge, First, ReadOnly, Timer
from cocotb.utils import get_sim_time

import usbls as U

BIT_PS = 666_667  # 1.5 Mbit/s


class UsbLine:
    """The external USB port of tb_pair: drive with send(), sample with receive()."""

    def __init__(self, tb, rate_error=0.0):
        self.tb = tb
        self.bit_ps = int(BIT_PS / (1.0 + rate_error))
        tb.usb_ext_oe.value = 0
        tb.usb_ext_dp.value = 0
        tb.usb_ext_dm.value = 0
        tb.usb_ext_pu.value = 0
        self.eop_end_ps = None    # when our last packet's EOP ended (J)
        self.start_ps = None      # when the last received packet started (first K)
        self.rx_eop_ps = None     # when its EOP ended

    def state(self):
        dp, dm = int(self.tb.usb_dp.value), int(self.tb.usb_dm.value)
        return {(0, 1): U.J, (1, 0): U.K, (0, 0): U.SE0}.get((dp, dm), "1")

    def _drive(self, s):
        self.tb.usb_ext_dp.value = int(s == U.K)
        self.tb.usb_ext_dm.value = int(s == U.J)

    async def send_states(self, states):
        self.tb.usb_ext_oe.value = 1
        for s in states:
            self._drive(s)
            await Timer(self.bit_ps, unit="ps")
        self.tb.usb_ext_oe.value = 0
        self.eop_end_ps = get_sim_time("ps") - self.bit_ps

    async def send(self, packet, gap_bits=3):
        await Timer(gap_bits * self.bit_ps, unit="ps")
        await self.send_states(U.encode_line(packet))

    async def receive(self, timeout_bits=40):
        """Next packet's bytes (raises ValueError on a coding error), or None on timeout."""
        deadline = get_sim_time("ps") + timeout_bits * self.bit_ps
        while self.state() != U.K:  # wait for the first K of SYNC
            left = deadline - get_sim_time("ps")
            if left <= 0:
                return None
            await First(Edge(self.tb.usb_dp), Timer(left, unit="ps"))
            await ReadOnly()  # D+ and D- settle in different delta cycles
        self.start_ps = get_sim_time("ps")
        samples, next_ps = [], self.start_ps + self.bit_ps // 2
        while True:
            wait = max(1, next_ps - get_sim_time("ps"))
            fired = await First(Edge(self.tb.usb_dp), Edge(self.tb.usb_dm), Timer(wait, unit="ps"))
            await ReadOnly()
            now = get_sim_time("ps")
            if isinstance(fired, Timer) or now >= next_ps:
                s = self.state()
                samples.append(s)
                next_ps += self.bit_ps
                if s == U.SE0:
                    break
                if len(samples) > 200:
                    raise ValueError("no EOP")
            else:  # transition: next sample half a bit later
                next_ps = now + self.bit_ps // 2
        # Rest of the EOP: SE0, then J
        while self.state() == U.SE0:
            await Edge(self.tb.usb_dm)
            await ReadOnly()
        if self.state() != U.J:
            raise ValueError("EOP ends in %s" % self.state())
        self.rx_eop_ps = get_sim_time("ps")
        return U.decode_line(samples)

    def bits_since(self, t_ps):
        return (self.start_ps - t_ps) / self.bit_ps
