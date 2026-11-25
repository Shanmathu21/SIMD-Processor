`timescale 1ns/1ps
// ============================================================================
// mm_pe - one processing element (outer-product version, v2.5 lane mode)
//
//   stage 1  a_r, b_r  <= a, b              (DSP48 A/B input registers)
//            c1        <= c                 (lane mode only)
//   stage 2  prod      <= a_r * b_r         (DSP48 M register)
//            c2        <= c1                (DSP48 C register)
//   stage 3  MMUL : acc <= (clr ? 0 : acc) + prod     when acc_en
//            lane : acc <= c2 + prod                  when lane_en (v2.5)
//   stage 4  sh        <= acc               when cap  (shadow register)
//
// The shadow register holds the finished result of the previous tile, so it
// can be read out while acc already works on the next tile.
//
// v2.5: the 8 PEs of row 0 double as the 8 vector lanes. In lane mode the
// DSP computes A*B + C in one pass (VADD/VSUB: B = 1, C = +/-y; VMUL: C = 0;
// VAXPY: B = s, C = y), the result is in acc (lane_res). For the other 56
// PEs c and lane_en are tied to 0 and the logic is removed by synthesis.
// 16x16 signed multiply, 48-bit accumulate -> one DSP48E1 per PE.
// ============================================================================
module mm_pe #(
    parameter DW = 16,
    parameter AW = 48
)(
    input  wire                 clk,
    input  wire signed [DW-1:0] a,
    input  wire signed [DW-1:0] b,
    input  wire signed [AW-1:0] c,           // lane mode addend (stage 1)
    input  wire                 acc_en,      // aligned with stage 3
    input  wire                 acc_clr,     // first product of a tile
    input  wire                 lane_en,     // aligned with stage 3 (v2.5)
    input  wire                 cap,         // aligned with stage 4
    output wire signed [AW-1:0] acc_q,       // accumulator / lane result
    output reg  signed [AW-1:0] sh
);
    reg signed [DW-1:0]   a_r, b_r;
    reg signed [2*DW-1:0] prod;
    reg signed [AW-1:0]   acc, c1, c2;

    wire signed [AW-1:0] prod_x = {{(AW-2*DW){prod[2*DW-1]}}, prod};

    always @(posedge clk) begin
        a_r  <= a;
        b_r  <= b;
        c1   <= c;
        prod <= a_r * b_r;
        c2   <= c1;
        if (lane_en)     acc <= c2 + prod_x;
        else if (acc_en) acc <= (acc_clr ? {AW{1'b0}} : acc) + prod_x;
        if (cap)         sh  <= acc;
    end

    assign acc_q = acc;
endmodule
