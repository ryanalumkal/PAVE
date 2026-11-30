`default_nettype none
`timescale 1ns / 1ps

/* DE1-SoC rig top level (fpga/de1soc/de1soc_top.v) in simulation, with the
   testbench playing the ESP32 on the GPIO_0 header. */
module tb_de1soc ();

  initial begin
    $dumpfile("tb_de1soc.fst");
    $dumpvars(0, tb_de1soc);
    #1;
  end

  reg        CLOCK_50;
  reg  [3:0] KEY;
  reg  [9:0] SW;
  wire [9:0] LEDR;
  wire [35:0] GPIO_0;

  // ESP32 side. a_spi / b_spi are shaped like spi_host.py expects
  // ({SCK, -, MOSI, CS_N}); only one is active at a time, so OR SCK and MOSI.
  reg  [3:0] a_spi;
  reg  [3:0] b_spi;
  reg  [1:0] link;
  reg  [2:0] a_ui;      // -> A_UI2..0
  reg        sda_pull;  // the ESP32 pulling SDA low

  assign GPIO_0[0]   = a_spi[3] | b_spi[3];
  assign GPIO_0[1]   = a_spi[1] | b_spi[1];
  assign GPIO_0[3]   = a_spi[0];
  assign GPIO_0[4]   = b_spi[0];
  assign GPIO_0[6:5] = link;
  assign GPIO_0[9:7] = a_ui;
  assign GPIO_0[13]  = sda_pull ? 1'b0 : 1'bz;
  pullup (GPIO_0[13]);  // the 4.7 kOhm on the SDA wire

  wire       miso     = GPIO_0[2];
  wire [7:0] host_uio = {5'b00000, miso, 2'b00};  // MISO on bit 2, as spi_host.py reads it
  wire [2:0] a_uo     = GPIO_0[12:10];
  wire       sda      = GPIO_0[13];
  wire       sm_clk   = dut.sm_clk;

  de1soc_top dut (
      .CLOCK_50(CLOCK_50),
      .KEY     (KEY),
      .SW      (SW),
      .LEDR    (LEDR),
      .GPIO_0  (GPIO_0)
  );

endmodule
