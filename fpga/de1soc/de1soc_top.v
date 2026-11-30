/*
 * Copyright (c) 2026 Ryan Neil Alumkal
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

/* DE1-SoC test rig: two copies of the protocol emulator (chips A and B, see
   fpga/pio_pair.v), driven by an ESP32 over the 40-pin GPIO_0 header (JP1).

   GPIO_0 (3.3 V)   header  dir   signal
   [0]              1       in    HOST_SCK        shared SPI host clock
   [1]              2       in    HOST_MOSI       shared SPI host data in
   [2]              3       out   HOST_MISO       the selected chip's MISO
   [3]              4       in    HOST_CS_A_N     selects chip A (weak pull-up)
   [4]              5       in    HOST_CS_B_N     selects chip B (weak pull-up)
   [5]              6       in    LINK0           link select (pio_pair.v), driven by the ESP32
   [6]              7       in    LINK1
   [7]              8       in    A_UI0           chip A ui_in[0]  (link 0: UART RX, SPI MOSI)
   [8]              9       in    A_UI1           chip A ui_in[1]  (link 0: I2C/SPI SCL/SCK)
   [9]              10      in    A_UI2           chip A ui_in[2]  (link 0: SPI CS_N)
   [10]             13      out   A_UO0           chip A uo_out[0] (UART TX, MOSI, MISO)
   [11]             14      out   A_UO1           chip A uo_out[1] (SCL, SCK)
   [12]             15      out   A_UO2           chip A uo_out[2] (SPI CS_N)
   [13]             16      i/o   SDA             open drain, shared by A, B and the header
   header 11 = 5 V, 12 = GND, 29 = 3.3 V, 30 = GND

   SW[1:0]  state machine clock: 00 1 MHz, 01 5 MHz, 10 12.5 MHz, 11 25 MHz
   KEY[0]   reset (both chips; also reset at power-up and on a clock change)
   LEDR[7:0] chip A uo_out, LEDR[8] chip A running, LEDR[9] chip B running

   Header inputs into the chips (A_UI*, SDA) pass through 2-flop synchronizers
   on the state machine clock, so they arrive 2 cycles late. The on-chip links
   between A and B are direct, like two chips wired together.
*/
module de1soc_top (
    input  wire        CLOCK_50,
    input  wire [3:0]  KEY,
    input  wire [9:0]  SW,
    output wire [9:0]  LEDR,
    inout  wire [35:0] GPIO_0
);

  // ---- State machine clock: CLOCK_50 / (2 * half) --------------------------
  reg  [4:0] half;
  always @(*) begin
    case (SW[1:0])
      2'b00:   half = 5'd25;  // 1 MHz
      2'b01:   half = 5'd5;   // 5 MHz
      2'b10:   half = 5'd2;   // 12.5 MHz
      default: half = 5'd1;   // 25 MHz
    endcase
  end

  reg [4:0] div_cnt = 5'd0;
  reg       sm_clk  = 1'b0;
  always @(posedge CLOCK_50) begin
    if (div_cnt >= half - 5'd1) begin
      div_cnt <= 5'd0;
      sm_clk  <= ~sm_clk;
    end else begin
      div_cnt <= div_cnt + 5'd1;
    end
  end

  // ---- Reset: power-up, KEY[0], or a change of clock rate -----------------
  reg [1:0] sw_q = 2'b00;
  reg [7:0] por  = 8'd0;  // counts sm_clk cycles held in reset
  reg [1:0] rst_sync = 2'b00;
  always @(posedge sm_clk) begin
    sw_q <= SW[1:0];
    if (!KEY[0] || sw_q != SW[1:0])
      por <= 8'd0;
    else if (!por[7])
      por <= por + 8'd1;
    rst_sync <= {rst_sync[0], por[7]};
  end
  wire rst_n = rst_sync[1];

  // ---- Header pins ----------------------------------------------------------
  wire host_sck   = GPIO_0[0];
  wire host_mosi  = GPIO_0[1];
  wire host_cs_a  = GPIO_0[3];
  wire host_cs_b  = GPIO_0[4];
  wire [1:0] link = GPIO_0[6:5];

  reg [3:0] ui_sync1, ui_sync2;  // {SDA, A_UI2, A_UI1, A_UI0}
  always @(posedge sm_clk) begin
    ui_sync1 <= {GPIO_0[13], GPIO_0[9:7]};
    ui_sync2 <= ui_sync1;
  end

  wire [7:0] a_uo_out, a_uio_out, a_uio_oe;
  wire [7:0] b_uo_out, b_uio_out, b_uio_oe;
  wire       a_sda_low, b_sda_low;
  wire       sda_low = a_sda_low || b_sda_low;

  // Each chip sees its own SPI pins; the deselected chip just sees CS_N high
  pio_pair pair (
      .clk      (sm_clk),
      .rst_n    (rst_n),
      .link     (link),
      .a_ui_ext ({5'b00000, ui_sync2[2:0]}),
      .b_ui_ext (8'h00),
      .a_spi    ({host_sck, 1'b0, host_mosi, host_cs_a}),
      .b_spi    ({host_sck, 1'b0, host_mosi, host_cs_b}),
      .sda_in   (!sda_low && ui_sync2[3]),  // our own drive is seen at once
      .a_uo_out (a_uo_out),
      .a_uio_out(a_uio_out),
      .a_uio_oe (a_uio_oe),
      .b_uo_out (b_uo_out),
      .b_uio_out(b_uio_out),
      .b_uio_oe (b_uio_oe),
      .a_sda_low(a_sda_low),
      .b_sda_low(b_sda_low)
  );

  // MISO (uio[2]) is 0 from a deselected chip, so OR the two
  assign GPIO_0[2]  = a_uio_out[2] | b_uio_out[2];
  assign GPIO_0[10] = a_uo_out[0];
  assign GPIO_0[11] = a_uo_out[1];
  assign GPIO_0[12] = a_uo_out[2];
  assign GPIO_0[13] = sda_low ? 1'b0 : 1'bz;  // open drain

  // Inputs and unused header pins are not driven
  assign GPIO_0[1:0]   = 2'bzz;
  assign GPIO_0[9:3]   = 7'bzzzzzzz;
  assign GPIO_0[35:14] = 22'bz;

  assign LEDR[7:0] = a_uo_out;
  assign LEDR[8]   = a_uio_out[6];
  assign LEDR[9]   = b_uio_out[6];

  wire _unused = &{KEY[3:1], SW[9:2], a_uio_oe, b_uio_oe[6:0], b_uo_out, a_uio_out[7:3],
                   a_uio_out[1:0], b_uio_out[7], b_uio_out[5:3], b_uio_out[1:0], 1'b0};

endmodule
