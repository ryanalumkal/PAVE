# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""Protocol tests on the DE1-SoC rig (fpga/de1soc), run from an ESP32.

Copy pioemu.py and pio_host.py to the board, then run this file:

    mpremote cp host/pioemu.py host/esp32/pio_host.py :
    mpremote run host/esp32/rig_test.py

Set the DE1-SoC to SW[1:0] = 00 (1 MHz state machine clock) and press KEY[0].
Wiring (ESP32 GPIO -> DE1-SoC GPIO_0 header pin) is in fpga/de1soc/README.md.

Two kinds of test:
  - chip A <-> chip B inside the FPGA (UART, SPI and I2C links), ESP32 as host
  - chip A <-> an ESP32 peripheral (UART, I2C controller/target, SPI controller)
"""

import time

from machine import I2C, SPI, UART, Pin, SoftSPI

import pioemu as P
from pio_host import PioHost

# State machine clock set by the DE1-SoC switches:
# SW[1:0] = 00 1 MHz, 01 5 MHz, 10 12.5 MHz, 11 25 MHz
CLK_HZ = 1_000_000
BIT_HZ = CLK_HZ // P.BIT_CYCLES  # UART baud, SPI SCK and I2C SCL of the chip's programs
HOST_SPI_HZ = min(CLK_HZ // 10, 1_000_000)  # host interface: at most clk/8
PEER_HZ = min(BIT_HZ // 2, 100_000)  # ESP32 SPI/I2C controllers: half the programs' rate or less

# ESP32-S3 GPIO numbers. They avoid the strapping pins (0, 3, 45, 46), flash and
# octal PSRAM (26-37), native USB (19, 20) and the UART0 console (43, 44).
PIN_HOST_SCK, PIN_HOST_MOSI, PIN_HOST_MISO = 12, 11, 13  # the S3's default SPI2 pins
PIN_CS_A, PIN_CS_B = 10, 9
PIN_LINK0, PIN_LINK1 = 4, 5
PIN_A_UI0, PIN_A_UI1, PIN_A_UI2 = 6, 7, 15     # -> chip A ui_in[2:0]
PIN_A_UO0, PIN_A_UO1, PIN_A_UO2 = 16, 17, 18   # <- chip A uo_out[2:0]
PIN_SDA = 8                                     # <-> shared open-drain SDA

LINK_NONE, LINK_I2C, LINK_UART, LINK_SPI = 0, 1, 2, 3
ADDR = 0x52

host_spi = SPI(2, baudrate=HOST_SPI_HZ, polarity=0, phase=0,
               sck=Pin(PIN_HOST_SCK), mosi=Pin(PIN_HOST_MOSI), miso=Pin(PIN_HOST_MISO))
chip_a = PioHost(host_spi, Pin(PIN_CS_A))
chip_b = PioHost(host_spi, Pin(PIN_CS_B))
link0 = Pin(PIN_LINK0, Pin.OUT, value=0)
link1 = Pin(PIN_LINK1, Pin.OUT, value=0)


def set_link(n):
    link0.value(n & 1)
    link1.value((n >> 1) & 1)


def release_pins():
    """Put every ESP32 pin on chip A's protocol lines back to a quiet state."""
    for pin in (PIN_A_UI0, PIN_A_UI1, PIN_A_UI2):
        Pin(pin, Pin.OUT, value=1)  # idle-high UART / SCL / CS_N
    for pin in (PIN_A_UO0, PIN_A_UO1, PIN_A_UO2, PIN_SDA):
        Pin(pin, Pin.IN)


def fresh(link):
    """Both chips halted, reset and flushed; links set; ESP32 pins quiet."""
    release_pins()
    set_link(link)
    chip_a.reset()
    chip_b.reset()


def check(cond, what):
    if not cond:
        raise AssertionError(what)


# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------


def test_status():
    fresh(LINK_NONE)
    for name, chip in (("A", chip_a), ("B", chip_b)):
        st = chip.status()
        check(st == P.STATUS_AFTER_RESET, "chip %s status 0x%02x, expected 0x29" % (name, st))


def test_uart_loopback():
    fresh(LINK_UART)
    chip_a.load(P.UART_TX)  # line idles high before the receiver starts
    chip_b.load(P.UART_RX)
    data = [0x48, 0x65, 0x00, 0xFF]
    chip_a.stream(data)
    got = chip_b.stream(n_rx=len(data))
    check(got == data, "B received %r" % got)


def test_spi_loopback():
    fresh(LINK_SPI)
    chip_a.load(P.SPI_CONTROLLER)  # CS_N goes high before the target starts
    chip_b.load(P.SPI_TARGET)
    chip_b.write_tx([0x11, 0x22, 0x33])
    got = chip_a.spi_transfer([0xCA, 0xFE, 0x99])
    check(got == [0x11, 0x22, 0x33], "controller read %r" % got)
    got = chip_b.stream(n_rx=3)
    check(got == [0xCA, 0xFE, 0x99], "target received %r" % got)


def test_i2c_loopback():
    fresh(LINK_I2C)
    chip_a.load(P.I2C_CONTROLLER)
    chip_b.load(P.I2C_TARGET)
    writes = [ADDR << 1, 0x10, 0x9C]
    acks, _ = chip_a.i2c_transaction(writes)
    check(acks == [True] * 3, "ACKs %r" % acks)
    got = chip_b.stream(n_rx=3)
    check(got == writes, "target received %r" % got)


def test_uart_tx_to_esp32():
    fresh(LINK_NONE)
    uart = UART(1, baudrate=BIT_HZ, tx=PIN_A_UI0, rx=PIN_A_UO0, timeout=50)
    chip_a.load(P.UART_TX)
    time.sleep_ms(5)
    uart.read()  # drop anything seen while the line came up
    data = b"Hello, PIO!"
    chip_a.stream(data)
    time.sleep_ms(5)
    got = uart.read(len(data))
    uart.deinit()
    check(got == data, "ESP32 received %r" % got)


def test_uart_rx_from_esp32():
    fresh(LINK_NONE)
    uart = UART(1, baudrate=BIT_HZ, tx=PIN_A_UI0, rx=PIN_A_UO0)
    chip_a.load(P.UART_RX)
    data = b"\x55\xaa\x00"  # 3 bytes: the RX FIFO holds 4
    uart.write(data)
    time.sleep_ms(5)
    got = chip_a.stream(n_rx=len(data))
    uart.deinit()
    check(bytes(got) == data, "chip A received %r" % got)


def test_i2c_target_from_esp32():
    """ESP32 I2C controller -> I2C_TARGET (SCL on A_UI1, SDA on the shared pad)."""
    fresh(LINK_NONE)
    chip_a.load(P.I2C_TARGET)
    i2c = I2C(0, scl=Pin(PIN_A_UI1), sda=Pin(PIN_SDA), freq=PEER_HZ)
    # writeto() returns how many data bytes were ACKed (a NACKed address raises OSError).
    # Two transactions back to back: the target finds the STOP itself, no re-arming.
    for data in (bytes([0x10, 0x9C]), bytes([0x42])):
        acks = i2c.writeto(ADDR, data)
        check(acks == len(data), "writeto returned %d ACKs, expected %d" % (acks, len(data)))
        got = chip_a.stream(n_rx=1 + len(data))
        check(got == [ADDR << 1] + list(data), "chip A received %r" % got)


def test_i2c_controller_to_esp32():
    """I2C_CONTROLLER -> ESP32 I2CTarget (needs MicroPython with machine.I2CTarget).
    Fit a ~1 kOhm series resistor on the SCL wire (A_UO1 is push-pull)."""
    try:
        from machine import I2CTarget
    except ImportError:
        return "SKIP (no machine.I2CTarget in this MicroPython)"
    fresh(LINK_NONE)
    mem = bytearray(8)
    target = I2CTarget(1, ADDR, mem=mem, scl=Pin(PIN_A_UO1), sda=Pin(PIN_SDA))
    try:
        chip_a.load(P.I2C_CONTROLLER)
        acks, _ = chip_a.i2c_transaction([ADDR << 1, 0x02, 0xAB, 0xCD])  # memaddr 2
        check(acks == [True] * 4, "ACKs %r" % acks)
        check(mem[2:4] == b"\xab\xcd", "target memory %r" % bytes(mem))
        acks, _ = chip_a.i2c_transaction([(ADDR + 1) << 1])
        check(acks == [False], "wrong address must be NACKed")
    finally:
        target.deinit()


def test_spi_target_from_esp32():
    """ESP32 SoftSPI controller (MOSI A_UI0, SCK A_UI1, CS_N A_UI2, MISO A_UO0) -> SPI_TARGET."""
    fresh(LINK_NONE)
    cs = Pin(PIN_A_UI2, Pin.OUT, value=1)
    spi = SoftSPI(baudrate=PEER_HZ, polarity=0, phase=0,
                  sck=Pin(PIN_A_UI1), mosi=Pin(PIN_A_UI0), miso=Pin(PIN_A_UO0))
    chip_a.load(P.SPI_TARGET)
    replies = [0x3C, 0xA5, 0x7E]
    chip_a.write_tx(replies)
    time.sleep_ms(1)
    sent = [0x01, 0x80, 0xF0]
    got = []
    cs.value(0)
    time.sleep_us(50)
    for byte in sent:  # one byte per call: the target needs ~8 clk between bytes
        buf = bytearray(1)
        spi.write_readinto(bytes([byte]), buf)
        got.append(buf[0])
    cs.value(1)
    check(got == replies, "ESP32 read %r" % got)
    got = chip_a.stream(n_rx=3)
    check(got == sent, "chip A received %r" % got)


TESTS = [
    test_status,
    test_uart_loopback,
    test_spi_loopback,
    test_i2c_loopback,
    test_uart_tx_to_esp32,
    test_uart_rx_from_esp32,
    test_i2c_target_from_esp32,
    test_i2c_controller_to_esp32,
    test_spi_target_from_esp32,
]


def main():
    passed = failed = 0
    for test in TESTS:
        try:
            note = test()
            print("%-30s %s" % (test.__name__, note or "PASS"))
            passed += note is None
        except Exception as e:  # report and keep going
            print("%-30s FAIL: %r" % (test.__name__, e))
            failed += 1
    release_pins()
    set_link(LINK_NONE)
    print("%d passed, %d failed, %d skipped" % (passed, failed, len(TESTS) - passed - failed))


if __name__ == "__main__":
    main()
