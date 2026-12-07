// Formal properties of the top level (pads, synchronizers, pin mapping).
// Included inside tt_um_ryanalumkal by src/project.v under `ifdef FORMAL.
// pins_out / pins_oe here are the physical pins, after the pin mapping.

  reg        f_past_valid = 1'b0;
  reg        f_rst_n_q;
  reg        f_live_q;   // f_live held at the last edge too
  reg [7:0]  f_ui_q1, f_ui_q2;   // ui_in one and two edges ago
  reg [3:0]  f_pad_q1, f_pad_q2; // pad inputs (uio_in[4:7]) one and two edges ago
  reg [3:0]  f_mem_rd;  // data memory read grants at the last edge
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
    f_mem_rd     <= mem_gnt & ~mem_we;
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
    // ---- Data memory: one access a cycle, only to a state machine that asks,
    //      and a read's byte comes back exactly one cycle after its grant ----
    p_mem_one_grant: assert ((mem_gnt & (mem_gnt - 4'd1)) == 4'd0);
    p_mem_gnt_requested: assert ((mem_gnt & ~mem_req) == 4'd0);
    if (f_live)
      p_mem_rvalid: assert (mem_rvalid == f_mem_rd);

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

    // ---- Pin mapping: each physical pin shows its owner's pin (the blocks
    //      rotate each state machine's pins by its pin base: block_props) ----
    p_pin_map: assert (
      uo_out[0] == ({owner_hi[0], owner_lo[0]} == 2'd0 ? out0[0] : {owner_hi[0], owner_lo[0]} == 2'd1 ? out1[0] :
                    {owner_hi[0], owner_lo[0]} == 2'd2 ? out2[0] : out3[0]) &&
      uo_out[5] == ({owner_hi[5], owner_lo[5]} == 2'd0 ? out0[5] : {owner_hi[5], owner_lo[5]} == 2'd1 ? out1[5] :
                    {owner_hi[5], owner_lo[5]} == 2'd2 ? out2[5] : out3[5]) &&
      pins_oe[2] == ({owner_hi[2], owner_lo[2]} == 2'd0 ? oe0[2] : {owner_hi[2], owner_lo[2]} == 2'd1 ? oe1[2] :
                     {owner_hi[2], owner_lo[2]} == 2'd2 ? oe2[2] : oe3[2]));
    if (!rst_n)
      p_reset_syncs: assert (ui_sync == 8'h00 && pad_sync == 4'hF && pincfg == 8'h02);
    if (!rst_n)
      p_reset_map: assert (owner_lo == 8'h00 && owner_hi == 8'h00 && host_sel == 4'b0001 &&
                           irq_b0 == 4'd0 && irq_b1 == 4'd0);
  end
