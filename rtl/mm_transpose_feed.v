`timescale 1ns/1ps
// ============================================================================
// mm_transpose_feed - operand feed for the outer-product PE array
//                                                   (block "transpose_feed")
//
// Outer product: every clock the PE array needs ONE COLUMN of the A tile
// (8 values, one per PE row) and ONE ROW of the B tile (8 values, one per
// PE column). The BRAMs give rows, so:
//
//   A, normal (ta = 0) : A is stored row-major. The sequencer reads 8 rows of
//                        an 8x8 A block in 8 clocks; this block writes them
//                        into one of two 8x8 register banks and, 8 clocks
//                        later, reads the bank out column by column.
//                        Double-buffered: while one bank is read the other
//                        is written, so the output is one column EVERY clock.
//   A, ta = 1          : A is stored as A^T, so a BRAM row already IS a
//                        column of A - passed straight through.
//   B                  : a BRAM row of B is already the row the PEs need.
//
// To keep A, B and the control flags aligned, every path has the same
// latency: N clocks (delay line / transpose) + 1 output register = N + 1.
//
// Input (from the sequencer, aligned with the BRAM read data):
//   in_v / in_pos (0..N-1 inside an 8-row block) / in_first / in_last
//   A block rows must arrive as N consecutive slots (pos 0..N-1, no gaps).
// Output (to the PE array): a_vec, b_vec, mac_v, mac_first, mac_last.
// ============================================================================
module mm_transpose_feed #(
    parameter N  = 8,
    parameter DW = 16
)(
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 aclk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_RESET aresetn" *)
    input  wire                 aclk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 aresetn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire                 aresetn,
    input  wire                 ta,
    input  wire                 in_v,
    input  wire [$clog2(N)-1:0] in_pos,
    input  wire                 in_first,
    input  wire                 in_last,
    input  wire [N*DW-1:0]      a_row,
    input  wire [N*DW-1:0]      b_row,
    output reg  [N*DW-1:0]      a_vec,
    output reg  [N*DW-1:0]      b_vec,
    output reg                  mac_v,
    output reg                  mac_first,
    output reg                  mac_last
);
    localparam LB = $clog2(N);
    wire rst = ~aresetn;

    // ------------------------------------------------ delay lines (N clocks)
    // data: no reset -> Vivado maps them onto SRL shift registers
    reg [N*DW-1:0] a_dly [0:N-1];
    reg [N*DW-1:0] b_dly [0:N-1];
    reg [LB-1:0]   p_dly [0:N-1];
    reg [N-1:0]    v_dly, f_dly, l_dly, s_dly;
    reg            wsel;                         // bank being written

    integer d;
    always @(posedge aclk) begin
        a_dly[0] <= a_row;
        b_dly[0] <= b_row;
        p_dly[0] <= in_pos;
        for (d = 1; d < N; d = d + 1) begin
            a_dly[d] <= a_dly[d-1];
            b_dly[d] <= b_dly[d-1];
            p_dly[d] <= p_dly[d-1];
        end
    end

    always @(posedge aclk) begin
        if (rst) begin
            v_dly <= {N{1'b0}};  f_dly <= {N{1'b0}};  l_dly <= {N{1'b0}};  s_dly <= {N{1'b0}};
            wsel  <= 1'b0;
        end else begin
            v_dly <= {v_dly[N-2:0], in_v};
            f_dly <= {f_dly[N-2:0], in_first};
            l_dly <= {l_dly[N-2:0], in_last};
            s_dly <= {s_dly[N-2:0], wsel};           // bank this slot went into
            if (in_v && in_pos == N-1) wsel <= ~wsel; // block complete -> other bank
        end
    end

    // ------------------------------------------------ transpose banks
    // bank0_row[r] / bank1_row[r] hold row r (N lanes) of the 8x8 block
    wire [N*DW-1:0] bank0_row [0:N-1];
    wire [N*DW-1:0] bank1_row [0:N-1];
    genvar r, i;
    generate
        for (r = 0; r < N; r = r + 1) begin : g_row
            reg [N*DW-1:0] q0, q1;
            always @(posedge aclk) begin
                if (in_v && !ta && in_pos == r && wsel == 1'b0) q0 <= a_row;
                if (in_v && !ta && in_pos == r && wsel == 1'b1) q1 <= a_row;
            end
            assign bank0_row[r] = q0;
            assign bank1_row[r] = q1;
        end
    endgenerate

    // read side: N clocks after slot c, output column c of that block
    wire          rsel = s_dly[N-1];
    wire [LB-1:0] rcol = p_dly[N-1];
    wire [N*DW-1:0] col;
    generate
        for (i = 0; i < N; i = i + 1) begin : g_col
            wire [N*DW-1:0] rowsel = rsel ? bank1_row[i] : bank0_row[i];
            assign col[i*DW +: DW] = rowsel[rcol*DW +: DW];   // A[i][k0 + rcol]
        end
    endgenerate

    // ------------------------------------------------ output register (broadcast)
    always @(posedge aclk) begin
        a_vec <= ta ? a_dly[N-1] : col;
        b_vec <= b_dly[N-1];
        if (rst) begin
            mac_v <= 1'b0;  mac_first <= 1'b0;  mac_last <= 1'b0;
        end else begin
            mac_v     <= v_dly[N-1];
            mac_first <= f_dly[N-1];
            mac_last  <= l_dly[N-1];
        end
    end
endmodule
