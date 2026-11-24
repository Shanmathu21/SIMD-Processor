`timescale 1ns/1ps
// ============================================================================
// mm_pe - one processing element: acc += p * q
// 16x16 signed multiply, 48-bit accumulate -> maps onto one DSP48E1.
// acc_en / acc_clr are aligned with the product register (2-clock latency
// from p,q to acc).
// ============================================================================
(* use_dsp = "yes" *)
module mm_pe #(
    parameter DW = 16,
    parameter AW = 48
)(
    input  wire                 clk,
    input  wire                 rst,
    input  wire signed [DW-1:0] p,
    input  wire signed [DW-1:0] q,
    input  wire                 acc_en,
    input  wire                 acc_clr,     // 1 = first term: load instead of add
    output reg  signed [AW-1:0] acc
);
    reg signed [2*DW-1:0] prod;

    always @(posedge clk) begin
        prod <= p * q;
        if (rst)
            acc <= 0;
        else if (acc_en)
            acc <= (acc_clr ? 0 : acc) + prod;
    end
endmodule
