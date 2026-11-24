`timescale 1ns/1ps
// ============================================================================
// mm_pe_array - 8x8 PE array, Cannon dataflow     (block "8x8 PE array")
//
// Every PE(i,j) has Reg A, Reg B (the Figure 5 muxes) and one MAC:
//   pe_fire  : Reg A <= a_all(i,j), Reg B <= b_all(i,j)   (all PEs, 1 clock)
//   pe_shift : Reg A <= Reg A of PE(i, j-1)  -> A moves RIGHT (wrap)
//              Reg B <= Reg B of PE(i-1, j)  -> B moves DOWN  (wrap)
//   pe_mac_v : Reg A * Reg B is a valid term this clock
//   pe_mac_first : first term of an output tile (clears the accumulator)
//
// With the pre-skew done by mm_lutram_buf, after N MAC clocks PE(i,j) holds
//   C[i][j] = sum_k A[i][k] * B[k][j].
// Further K steps (fire again) keep accumulating.
//
// Read-out: pe_rd_row selects one PE row; row_acc = its N accumulators.
// pe_busy is high while a MAC term is still in flight.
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
    input  wire [N*N*DW-1:0]     a_all,
    input  wire [N*N*DW-1:0]     b_all,
    input  wire                  pe_fire,
    input  wire                  pe_shift,
    input  wire                  pe_mac_v,
    input  wire                  pe_mac_first,
    input  wire [$clog2(N)-1:0]  pe_rd_row,
    output wire [N*AW-1:0]       row_acc,
    output wire                  pe_busy
);
    wire rst = ~aresetn;

    // MAC control aligned with the product register inside each PE
    reg v_m, f_m;
    always @(posedge aclk) begin
        if (rst) begin v_m <= 1'b0; f_m <= 1'b0; end
        else     begin v_m <= pe_mac_v; f_m <= pe_mac_first; end
    end

    wire [N*N*DW-1:0] ra_bus, rb_bus;        // all Reg A / Reg B (neighbour wiring)
    wire [AW-1:0]     acc_w [0:N*N-1];

    genvar i, j;
    generate
        for (i = 0; i < N; i = i + 1) begin : g_row
            for (j = 0; j < N; j = j + 1) begin : g_col
                localparam integer ME   = i*N + j;
                localparam integer LEFT = i*N + ((j + N - 1) % N);   // PE(i, j-1)
                localparam integer UP   = ((i + N - 1) % N)*N + j;   // PE(i-1, j)

                reg signed [DW-1:0] reg_a, reg_b;
                always @(posedge aclk) begin
                    if (pe_fire) begin
                        reg_a <= a_all[ME*DW +: DW];
                        reg_b <= b_all[ME*DW +: DW];
                    end else if (pe_shift) begin
                        reg_a <= ra_bus[LEFT*DW +: DW];
                        reg_b <= rb_bus[UP*DW +: DW];
                    end
                end
                assign ra_bus[ME*DW +: DW] = reg_a;
                assign rb_bus[ME*DW +: DW] = reg_b;

                mm_pe #(.DW(DW), .AW(AW)) u_pe (
                    .clk(aclk), .rst(rst),
                    .p(reg_a), .q(reg_b),
                    .acc_en(v_m), .acc_clr(f_m),
                    .acc(acc_w[ME])
                );
            end
        end

        for (j = 0; j < N; j = j + 1) begin : g_rd
            assign row_acc[j*AW +: AW] = acc_w[pe_rd_row*N + j];
        end
    endgenerate

    assign pe_busy = pe_mac_v | v_m;
endmodule
