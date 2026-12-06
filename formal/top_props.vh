// Formal properties of the top level (pads, synchronizers, pin mapping).
// Included inside tt_um_ryanalumkal by src/project.v under `ifdef FORMAL.
// pins_out / pins_oe here are the physical pins, after the pin mapping.

  reg        f_past_valid = 1'b0;
  reg        f_rst_n_q;
  reg        f_live_q;   // f_live held at the last edge too
  reg [7:0]  f_ui_q1, f_ui_q2;   // ui_in one and two edges ago
  reg [3:0]  f_pad_q1, f_pad_q2; // pad inputs (uio_in[4:7]) one and two edges ago
  reg [3:0]  f_irq, f_irq_set, f_irq_clr;
  // No async reset at or since the last clock edge
  wire       f_live = f_past_valid && f_rst_n_q && rst_n;

  always @(posedge clk) begin
    f_past_valid <= 1'b1;
    f_rst_n_q    <= rst_n;
    f_live_q     <= f_live;
    f_ui_q1      <= ui_in;
    f_ui_q2      <= f_ui_q1;
    f_pad_q1     <= pad_in;
    f_pad_q2     <= f_pad_q1;
    f_irq        <= irq;
    f_irq_set    <= irq_set0 | irq_set1;
    f_irq_clr    <= irq_clr0 | irq_clr1;
  end

  // Pad mode of SM pin k (PINCFG) and the pad that carries it
  wire [1:0] f_m0 = pincfg[1:0], f_m1 = pincfg[3:2], f_m2 = pincfg[5:4], f_m3 = pincfg[7:6];
  // Spec of each pad's read path: the pad in PP and IN, in OD only while PINDIRS
  // is set, otherwise ui_in
  function f_reads_pad(input [1:0] m, input dir);
    f_reads_pad = (m == 2'd1) || (m == 2'd3) || (m == 2'd2 && dir);
  endfunction
  // Spec of each pad's output enable and output value
  function f_pad_oe(input [1:0] m, input dir, input val);
    f_pad_oe = (m == 2'd1) ? dir : (m == 2'd2) ? (dir && !val) : 1'b0;
  endfunction

  always @(*) begin
    // ---- Pins / host interface -------------------------------------------
    // the SPI host pins never change; a pad that is OFF keeps its status output
    p_uio_oe_host_fixed: assert (uio_oe[3:0] == 4'b0100 &&
                                 (f_m1 != 2'd0 || uio_oe[6]) &&
                                 (f_m2 != 2'd0 || uio_oe[5]) &&
                                 (f_m3 != 2'd0 || uio_oe[4]));
    p_uio_out_only_on_outputs: assert ((uio_out & ~uio_oe) == 8'h00);
    // uio[7] (pin 0) drives as its mode says; open drain only ever drives 0
    p_od_drives_low_only: assert (f_m0 == 2'd1 || uio_out[7] == 1'b0);
    p_od_enable: assert (uio_oe[7] == f_pad_oe(f_m0, pins_oe[0], pins_out[0]) &&
                         uio_out[7] == (f_m0 == 2'd1 && pins_oe[0] && pins_out[0]));
    // pins 1-3 on uio[6:4]
    p_pad_drive: assert (
        uio_oe[6] == (f_m1 == 2'd0 || f_pad_oe(f_m1, pins_oe[1], pins_out[1])) &&
        uio_oe[5] == (f_m2 == 2'd0 || f_pad_oe(f_m2, pins_oe[2], pins_out[2])) &&
        uio_oe[4] == (f_m3 == 2'd0 || f_pad_oe(f_m3, pins_oe[3], pins_out[3])) &&
        (f_m1 != 2'd1 || uio_out[6] == (pins_oe[1] && pins_out[1])) &&
        (f_m2 != 2'd1 || uio_out[5] == (pins_oe[2] && pins_out[2])) &&
        (f_m3 != 2'd1 || uio_out[4] == (pins_oe[3] && pins_out[3])));
    // each of pins 0-3 reads its pad or ui_in as its mode says; pins 4-7 read
    // ui_in (all through the input synchronizer)
    p_od_readback: assert (
      sm_in[0] == (f_reads_pad(f_m0, pins_oe[0]) ? pad_sync[0] : ui_sync[0]) &&
      sm_in[1] == (f_reads_pad(f_m1, pins_oe[1]) ? pad_sync[1] : ui_sync[1]) &&
      sm_in[2] == (f_reads_pad(f_m2, pins_oe[2]) ? pad_sync[2] : ui_sync[2]) &&
      sm_in[3] == (f_reads_pad(f_m3, pins_oe[3]) ? pad_sync[3] : ui_sync[3]) &&
      sm_in[7:4] == ui_sync[7:4]);
    // the synchronizer delays every input by exactly 2 clock edges
    if (f_live && f_live_q)
      p_sync_two_cycles: assert (ui_sync == f_ui_q2 && pad_sync == f_pad_q2);

    // ---- Pin mapping: each physical pin shows its owner's SM pin, rotated
    //      by that state machine's pin base ----------------------------------
    p_pin_map: assert (
      uo_out[0] == (owner[0] ? out1[3'd0 - base1] : out0[3'd0 - base0]) &&
      uo_out[3] == (owner[3] ? out1[3'd3 - base1] : out0[3'd3 - base0]) &&
      uo_out[7] == (owner[7] ? out1[3'd7 - base1] : out0[3'd7 - base0]) &&
      pins_oe[1] == (owner[1] ? oe1[3'd1 - base1] : oe0[3'd1 - base0]));
    // ---- IRQ flags: a set wins over a clear; nothing else changes them ----
    if (f_live && f_live_q)
      p_irq_flags: assert (irq == ((f_irq & ~f_irq_clr) | f_irq_set));
    if (!rst_n)
      p_reset_syncs: assert (ui_sync == 8'h00 && pad_sync == 4'hF && pincfg == 8'h02);
    if (!rst_n)
      p_reset_map: assert (owner == 8'h00 && base0 == 3'd0 && base1 == 3'd0 &&
                           bank0 == 2'd0 && bank1 == 2'd1 && host_sel == 2'b01 && irq == 4'd0);
  end
