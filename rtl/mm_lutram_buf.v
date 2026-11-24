`timescale 1ns/1ps
// ============================================================================
// mm_lutram_buf - LUTRAM tile buffer, ping/pong   (block "LUTRAM" in the BD)
//
// One small LUTRAM per PE for A and one for B (N*N of each).
//
// WRITE side (from mm_tile_ctrl): one BRAM row of A and one BRAM row of B
// arrive per clock. Every element goes straight into the LUTRAM of the PE
// that needs it, already pre-skewed for Cannon's algorithm:
//
//      PE(i,j) must start with  A[i][k]  and  B[k][j],  k = -(i+j) mod N
//
//   A row r  (normal)  : element e -> PE(r, j) with e = -(r+j) mod N
//   A row k  (TA mode) : row k of A^T = column k of A,
//                        element i -> PE(i, j) with (i+j+k) mod N == 0
//   B row k            : element j -> PE(i, j) with (i+j+k) mod N == 0
//
// The skew is fixed wiring (constant indices) plus one compare per PE,
// so it costs no clock cycles.
//
// READ side (to mm_pe_array): ALL N*N A values and ALL N*N B values of one
// slot are presented at once (asynchronous LUTRAM read). The PE array
// copies them into Reg A / Reg B in a single clock ("fire").
//
// Slots: the tile controller uses slot 0 = ping and slot 1 = pong.
// SLOTS = 32 because the RAM32M primitive is 32 deep anyway.
// ============================================================================
module mm_lutram_buf #(
    parameter N     = 8,
    parameter DW    = 16,
    parameter SLOTS = 32
)(
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 aclk CLK" *)
    input  wire                      aclk,
    // write side
    input  wire                      lut_wr_v,
    input  wire [$clog2(N)-1:0]      lut_wr_row,
    input  wire [$clog2(SLOTS)-1:0]  lut_wr_slot,
    input  wire                      lut_wr_ta,
    input  wire [N*DW-1:0]           lut_wr_a,
    input  wire [N*DW-1:0]           lut_wr_b,
    // read side
    input  wire [$clog2(SLOTS)-1:0]  lut_rd_slot,
    output wire [N*N*DW-1:0]         a_all,      // PE(i,j) at [(i*N+j)*DW +: DW]
    output wire [N*N*DW-1:0]         b_all
);
    localparam LB = $clog2(N);

    genvar i, j;
    generate
        for (i = 0; i < N; i = i + 1) begin : g_row
            for (j = 0; j < N; j = j + 1) begin : g_col
                localparam [LB-1:0] IL   = i;
                localparam [LB-1:0] JL   = j;
                localparam integer  AIDX = (N - ((i + j) % N)) % N;  // skewed column of A

                wire [LB-1:0] diag  = IL + JL + lut_wr_row;          // (i+j+k) mod N
                wire          we_a  = lut_wr_v & (lut_wr_ta ? (diag == 0) : (lut_wr_row == IL));
                wire          we_b  = lut_wr_v & (diag == 0);
                wire [DW-1:0] din_a = lut_wr_ta ? lut_wr_a[i*DW +: DW] : lut_wr_a[AIDX*DW +: DW];
                wire [DW-1:0] din_b = lut_wr_b[j*DW +: DW];

                (* ram_style = "distributed" *) reg [DW-1:0] lut_a [0:SLOTS-1];
                (* ram_style = "distributed" *) reg [DW-1:0] lut_b [0:SLOTS-1];

                always @(posedge aclk) begin
                    if (we_a) lut_a[lut_wr_slot] <= din_a;
                    if (we_b) lut_b[lut_wr_slot] <= din_b;
                end

                assign a_all[(i*N+j)*DW +: DW] = lut_a[lut_rd_slot];
                assign b_all[(i*N+j)*DW +: DW] = lut_b[lut_rd_slot];
            end
        end
    endgenerate
endmodule
