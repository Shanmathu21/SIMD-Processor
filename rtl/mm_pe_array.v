`timescale 1ns/1ps
// ============================================================================
// mm_pe_array - 8x8 PE array, OUTER-PRODUCT dataflow  (block "pe_array_8x8")
//
// v2.5: PE row 0 doubles as 8 vector lanes for VADD/VSUB/VMUL/VAXPY. When
// vmode = 1 its A/B inputs come from the vector_unit (lane_x, lane_b) instead
// of the broadcast, and it computes A*B + lane_c; lane_res is valid 3 clocks
// after lane_v. Rows 1-7 get mac_v = 0 during vector instructions (the
// sequencer is idle), so they do not accumulate. MMUL is unchanged.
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
    output reg                   tile_ready,    // shadow registers loaded this clock
    // ---------------- v2.5: PE row 0 as 8 vector lanes (driven by vector_unit)
    input  wire                  vmode,         // 1 while a vector instruction runs
    input  wire                  lane_v,        // lane_x/b/c valid this clock
    input  wire [N*DW-1:0]       lane_x,        // A input of PE(0,j)
    input  wire [N*DW-1:0]       lane_b,        // B input of PE(0,j)
    input  wire [N*AW-1:0]       lane_c,        // addend of PE(0,j)
    output wire [N*AW-1:0]       lane_res,      // A*B + C of PE(0,j), 3 clocks after lane_v
    output reg                   lane_res_v
);
    wire rst = ~aresetn;

    // control pipeline, aligned with the PE stages (one copy for all PEs)
    reg v1, f1, l1, v2, f2, l2, lv1, lv2;
    always @(posedge aclk) begin
        if (rst) begin
            v1 <= 1'b0; f1 <= 1'b0; l1 <= 1'b0;
            v2 <= 1'b0; f2 <= 1'b0; l2 <= 1'b0;  tile_ready <= 1'b0;
            lv1 <= 1'b0; lv2 <= 1'b0;  lane_res_v <= 1'b0;
        end else begin
            v1 <= mac_v;  f1 <= mac_first;  l1 <= mac_last;      // stage 1 (a_r, b_r)
            v2 <= v1;     f2 <= f1;         l2 <= l1;            // stage 2 (prod)
            tile_ready <= v2 & l2;                              // stage 3 done -> capture
            lv1 <= lane_v;  lv2 <= lv1;  lane_res_v <= lv2;     // v2.5 lane pipeline
        end
    end

    wire [AW-1:0] sh_w [0:N*N-1];

    genvar i, j;
    generate
        for (i = 0; i < N; i = i + 1) begin : g_row
            for (j = 0; j < N; j = j + 1) begin : g_col
                if (i == 0) begin : g_lane
                    // v2.5: row 0 = vector lane j. The select sits in front of the
                    // DSP input registers (a_r, b_r), so no logic is added after them.
                    wire [AW-1:0] acc_q;
                    mm_pe #(.DW(DW), .AW(AW)) u_pe (
                        .clk(aclk),
                        .a(vmode ? lane_x[j*DW +: DW] : a_vec[0 +: DW]),
                        .b(vmode ? lane_b[j*DW +: DW] : b_vec[j*DW +: DW]),
                        .c(lane_c[j*AW +: AW]),
                        .acc_en(v2), .acc_clr(f2), .lane_en(lv2),
                        .cap(tile_ready),
                        .acc_q(acc_q),
                        .sh(sh_w[i*N + j])
                    );
                    assign lane_res[j*AW +: AW] = acc_q;
                end else begin : g_mac
                    mm_pe #(.DW(DW), .AW(AW)) u_pe (
                        .clk(aclk),
                        .a(a_vec[i*DW +: DW]),
                        .b(b_vec[j*DW +: DW]),
                        .c({AW{1'b0}}),
                        .acc_en(v2), .acc_clr(f2), .lane_en(1'b0),
                        .cap(tile_ready),
                        .acc_q(),
                        .sh(sh_w[i*N + j])
                    );
                end
            end
        end
        for (j = 0; j < N; j = j + 1) begin : g_rd
            assign row_acc[j*AW +: AW] = sh_w[pe_rd_row*N + j];
        end
    endgenerate
endmodule
