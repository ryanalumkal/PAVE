// Black box of IHP's RM_IHPSG13_1P_1024x16_c2_bm_bist single-port SRAM macro,
// for synthesis only (the hardened macro is in macro/; its simulation model is
// in test/models/). The shared data memory (dmem in project.v).
module RM_IHPSG13_1P_1024x16_c2_bm_bist (
    input         A_CLK,
    input         A_MEN,
    input         A_WEN,
    input         A_REN,
    input   [9:0] A_ADDR,
    input  [15:0] A_DIN,
    input         A_DLY,
    output [15:0] A_DOUT,
    input  [15:0] A_BM,
    input         A_BIST_CLK,
    input         A_BIST_EN,
    input         A_BIST_MEN,
    input         A_BIST_WEN,
    input         A_BIST_REN,
    input   [9:0] A_BIST_ADDR,
    input  [15:0] A_BIST_DIN,
    input  [15:0] A_BIST_BM
);

endmodule
