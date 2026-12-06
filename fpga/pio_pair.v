/*
 * Copyright (c) 2026 Ryan Neil Alumkal
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

/* Two copies of the protocol emulator and the wiring between them. Used by the
   two-chip simulation testbench (test/tb_pair.v) and the DE1-SoC test rig
   (fpga/de1soc/de1soc_top.v), so both exercise the same links.

   Each chip has its own SPI host pins (*_spi = uio_in[3:0]: SCK, -, MOSI, CS_N).
   `link` selects how the state machine pins are wired:

     0  none: each chip's ui_in comes from *_ui_ext
     1  I2C:  shared open-drain SDA on uio[7]; b.ui[1] (SCL) <- a.uo[1]
     2  UART: b.ui[0] (RX) <- a.uo[0] (TX)
     3  SPI:  b.ui[2:0] (CS_N, SCK, MOSI) <- a.uo[2:0]; a.ui[0] (MISO) <- b.uo[0]

   SDA: *_sda_low say whether each chip pulls the line low. sda_in is the line
   level both chips read on uio_in[7]; the instantiating module resolves it
   (wired-AND with any external device and a pull-up).

   USB: usb_on[0] / usb_on[1] put chip A / B on a shared low-speed USB bus
   (D+ on uio[6], D- on uio[5]), which an external device can also drive
   (usb_ext_*). The bus has the host's pull-downs, and D- is pulled up (J) while
   a chip on the bus drives its pull-up pin (uio[4]) or usb_ext_pu is set. A chip
   off the bus reads 0 on uio[6:5].
*/
module pio_pair (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [1:0] link,
    input  wire [7:0] a_ui_ext,
    input  wire [7:0] b_ui_ext,
    input  wire [3:0] a_spi,
    input  wire [3:0] b_spi,
    input  wire       sda_in,
    input  wire [1:0] usb_on,
    input  wire       usb_ext_oe,
    input  wire       usb_ext_dp,
    input  wire       usb_ext_dm,
    input  wire       usb_ext_pu,
    output wire       usb_dp,
    output wire       usb_dm,
    output wire [7:0] a_uo_out,
    output wire [7:0] a_uio_out,
    output wire [7:0] a_uio_oe,
    output wire [7:0] b_uo_out,
    output wire [7:0] b_uio_out,
    output wire [7:0] b_uio_oe,
    output wire       a_sda_low,
    output wire       b_sda_low
);

  assign a_sda_low = a_uio_oe[7] && !a_uio_out[7];
  assign b_sda_low = b_uio_oe[7] && !b_uio_out[7];

  wire a_usb = usb_on[0] && a_uio_oe[6];
  wire b_usb = usb_on[1] && b_uio_oe[6];
  wire usb_pu = usb_ext_pu || (usb_on[0] && a_uio_oe[4] && a_uio_out[4])
                           || (usb_on[1] && b_uio_oe[4] && b_uio_out[4]);
  assign usb_dp = a_usb ? a_uio_out[6] : b_usb ? b_uio_out[6] : usb_ext_oe ? usb_ext_dp : 1'b0;
  assign usb_dm = a_usb ? a_uio_out[5] : b_usb ? b_uio_out[5] : usb_ext_oe ? usb_ext_dm : usb_pu;
  wire [1:0] a_usb_in = usb_on[0] ? {usb_dp, usb_dm} : 2'b00;
  wire [1:0] b_usb_in = usb_on[1] ? {usb_dp, usb_dm} : 2'b00;

  wire [7:0] a_ui_in = (link == 2'd3) ? {a_ui_ext[7:1], b_uo_out[0]} : a_ui_ext;
  wire [7:0] b_ui_in = (link == 2'd1) ? {b_ui_ext[7:2], a_uo_out[1], b_ui_ext[0]} :
                       (link == 2'd2) ? {b_ui_ext[7:1], a_uo_out[0]} :
                       (link == 2'd3) ? {b_ui_ext[7:3], a_uo_out[2:0]} :
                                        b_ui_ext;

  tt_um_ryanalumkal chip_a (
      .ui_in  (a_ui_in),
      .uo_out (a_uo_out),
      .uio_in ({sda_in, a_usb_in, 1'b0, a_spi}),
      .uio_out(a_uio_out),
      .uio_oe (a_uio_oe),
      .ena    (1'b1),
      .clk    (clk),
      .rst_n  (rst_n)
  );

  tt_um_ryanalumkal chip_b (
      .ui_in  (b_ui_in),
      .uo_out (b_uo_out),
      .uio_in ({sda_in, b_usb_in, 1'b0, b_spi}),
      .uio_out(b_uio_out),
      .uio_oe (b_uio_oe),
      .ena    (1'b1),
      .clk    (clk),
      .rst_n  (rst_n)
  );

endmodule
