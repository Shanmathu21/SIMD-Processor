`timescale 1ns/1ps
// ============================================================================
// mm_pe - one processing element (outer-product version)
//
//   stage 1  a_r, b_r  <= a, b              (DSP48 A/B input registers)
//   stage 2  prod      <= a_r * b_r         (DSP48 M register)
//   stage 3  acc       <= (clr ? 0 : acc) + prod   when acc_en  (P register)
//   stage 4  sh        <= acc               when cap  (shadow register)
//
// The shadow register holds the finished result of the previous tile, so it
// can be read out while acc already works on the next tile.
// 16x16 signed multiply, 48-bit accumulate -> one DSP48E1 per PE.
// ============================================================================
module mm_pe #(
    parameter DW = 16,
    parameter AW = 48
)(
    input  wire                 clk,
    input  wire signed [DW-1:0] a,
    input  wire signed [DW-1:0] b,
    input  wire                 acc_en,      // aligned with stage 3
    input  wire                 acc_clr,     // first product of a tile
    input  wire                 cap,         // aligned with stage 4
    output reg  signed [AW-1:0] sh
);
    reg signed [DW-1:0]   a_r, b_r;
    reg signed [2*DW-1:0] prod;
    reg signed [AW-1:0]   acc;

    always @(posedge clk) begin
        a_r  <= a;
        b_r  <= b;
        prod <= a_r * b_r;
        if (acc_en) acc <= (acc_clr ? {AW{1'b0}} : acc) + {{(AW-2*DW){prod[2*DW-1]}}, prod};
        if (cap)    sh  <= acc;
    end
endmodule
