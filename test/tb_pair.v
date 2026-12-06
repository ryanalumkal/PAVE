`default_nettype none
`timescale 1ns / 1ps

/* Two-chip testbench for the protocol tests (test_protocols.py). The chips and
   the links between them are in fpga/pio_pair.v (shared with the DE1-SoC rig):

     link 0 none, 1 I2C (shared SDA, b.SCL <- a.uo[1]), 2 UART (b.ui[0] <- a.uo[0]),
     3 SPI (b.ui[2:0] <- a.uo[2:0], a.ui[0] <- b.uo[0])

   SDA has a pull-up and is low if either chip or sda_pull (a software model)
   pulls it low. usb_* is the low-speed USB bus (test_usb.py).
*/
module tb_pair ();

  initial begin
    $dumpfile("tb_pair.fst");
    $dumpvars(0, tb_pair);
    #1;
  end

  reg        clk;
  reg        rst_n;
  reg        ena;
  reg  [1:0] link;
  reg  [7:0] a_ui_ext;
  reg  [7:0] b_ui_ext;
  reg  [3:0] a_spi;
  reg  [3:0] b_spi;
  reg        sda_pull;
  reg  [1:0] usb_on;      // chip A / B on the USB bus
  reg        usb_ext_oe;  // software USB model
  reg        usb_ext_dp;
  reg        usb_ext_dm;
  reg        usb_ext_pu;
  wire       usb_dp, usb_dm;

  wire [7:0] a_uo_out, a_uio_out, a_uio_oe;
  wire [7:0] b_uo_out, b_uio_out, b_uio_oe;
  wire       a_sda_low, b_sda_low;

  wire sda = !(a_sda_low || b_sda_low || sda_pull);
  wire scl = (link == 2'd1) ? a_uo_out[1] : a_ui_ext[1];

  pio_pair pair (
      .clk      (clk),
      .rst_n    (rst_n),
      .link     (link),
      .a_ui_ext (a_ui_ext),
      .b_ui_ext (b_ui_ext),
      .a_spi    (a_spi),
      .b_spi    (b_spi),
      .sda_in   (sda),
      .usb_on   (usb_on),
      .usb_ext_oe(usb_ext_oe),
      .usb_ext_dp(usb_ext_dp),
      .usb_ext_dm(usb_ext_dm),
      .usb_ext_pu(usb_ext_pu),
      .usb_dp   (usb_dp),
      .usb_dm   (usb_dm),
      .a_uo_out (a_uo_out),
      .a_uio_out(a_uio_out),
      .a_uio_oe (a_uio_oe),
      .b_uo_out (b_uo_out),
      .b_uio_out(b_uio_out),
      .b_uio_oe (b_uio_oe),
      .a_sda_low(a_sda_low),
      .b_sda_low(b_sda_low)
  );

endmodule
