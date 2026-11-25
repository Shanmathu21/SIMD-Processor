`timescale 1ns/1ps
// ============================================================================
// mm_pe_array - 8x8 PE array, OUTER-PRODUCT dataflow  (block "pe_array_8x8")
//
// Every clock (mac_v = 1):  PE(i,j):  C[i][j] += a_vec[i] * b_vec[j]
//   a_vec = one column of the A tile, broadcast along PE row i (fan-out 8)
//   b_vec = one row of the B tile,    broadcast down PE column j (fan-out 8)
// After K clocks PE(i,j) holds C[i][j] of the output tile. No pre-skew,
// no LUTRAM, no shifting between PEs.
//
// mac_first clears the accumulators (first k of a tile); mac_last marks the
// last k. Three clocks later all 64 results are copied into the shadow
// registers in ONE clock and tile_ready pulses. The next tile starts
// accumulating immediately; the sequencer reads the shadow rows out
// (pe_rd_row -> row_acc, one row per clock) while the array keeps working.
// ============================================================================
module mm_pe_array #(
    parameter N  = 8,
    parameter DW = 16,
    parameter AW = 48
)(
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 aclk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_RESET aresetn" *)
    input  wire                  aclk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 aresetn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire                  aresetn,
    input  wire [N*DW-1:0]       a_vec,
    input  wire [N*DW-1:0]       b_vec,
    input  wire                  mac_v,
    input  wire                  mac_first,
    input  wire                  mac_last,
    input  wire [$clog2(N)-1:0]  pe_rd_row,
    output wire [N*AW-1:0]       row_acc,
    output reg                   tile_ready     // shadow registers loaded this clock
);
    wire rst = ~aresetn;

    // control pipeline, aligned with the PE stages (one copy for all PEs)
    reg v1, f1, l1, v2, f2, l2;
    always @(posedge aclk) begin
        if (rst) begin
            v1 <= 1'b0; f1 <= 1'b0; l1 <= 1'b0;
            v2 <= 1'b0; f2 <= 1'b0; l2 <= 1'b0;  tile_ready <= 1'b0;
        end else begin
            v1 <= mac_v;  f1 <= mac_first;  l1 <= mac_last;      // stage 1 (a_r, b_r)
            v2 <= v1;     f2 <= f1;         l2 <= l1;            // stage 2 (prod)
            tile_ready <= v2 & l2;                              // stage 3 done -> capture
        end
    end

    wire [AW-1:0] sh_w [0:N*N-1];

    genvar i, j;
    generate
        for (i = 0; i < N; i = i + 1) begin : g_row
            for (j = 0; j < N; j = j + 1) begin : g_col
                mm_pe #(.DW(DW), .AW(AW)) u_pe (
                    .clk(aclk),
                    .a(a_vec[i*DW +: DW]),
                    .b(b_vec[j*DW +: DW]),
                    .acc_en(v2), .acc_clr(f2),
                    .cap(tile_ready),
                    .sh(sh_w[i*N + j])
                );
            end
        end
        for (j = 0; j < N; j = j + 1) begin : g_rd
            assign row_acc[j*AW +: AW] = sh_w[pe_rd_row*N + j];
        end
    endgenerate
endmodule
