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

  wire [7:0] a_ui_in = (link == 2'd3) ? {a_ui_ext[7:1], b_uo_out[0]} : a_ui_ext;
  wire [7:0] b_ui_in = (link == 2'd1) ? {b_ui_ext[7:2], a_uo_out[1], b_ui_ext[0]} :
                       (link == 2'd2) ? {b_ui_ext[7:1], a_uo_out[0]} :
                       (link == 2'd3) ? {b_ui_ext[7:3], a_uo_out[2:0]} :
                                        b_ui_ext;

  tt_um_ryanalumkal chip_a (
      .ui_in  (a_ui_in),
      .uo_out (a_uo_out),
      .uio_in ({sda_in, 3'b000, a_spi}),
      .uio_out(a_uio_out),
      .uio_oe (a_uio_oe),
      .ena    (1'b1),
      .clk    (clk),
      .rst_n  (rst_n)
  );

  tt_um_ryanalumkal chip_b (
      .ui_in  (b_ui_in),
      .uo_out (b_uo_out),
      .uio_in ({sda_in, 3'b000, b_spi}),
      .uio_out(b_uio_out),
      .uio_oe (b_uio_oe),
      .ena    (1'b1),
      .clk    (clk),
      .rst_n  (rst_n)
  );

endmodule
