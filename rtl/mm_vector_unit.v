`timescale 1ns/1ps
// ============================================================================
// mm_vector_unit - row engine on the compute side of the BRAMs
//                                              (block "vector_unit", v2.4)
//
// v2.4: MOV - copies a range of BRAM rows from one matrix memory to another
//       (A, B or C, source != destination), one 128-bit row per clock,
//       entirely inside the PL. Typical use: a result in Matrix C becomes
//       the operand of the next MMUL (C -> B or C -> A) without a DMA round
//       trip through DDR.
// v2.5 will add the 8-lane arithmetic (VADD, VSUB, VMUL, VAXPY, ...) to this
//       block, reusing the same read / write pipeline.
//
// Which BRAM ports
//   Only the compute-side ports are used, the same ones the matrix engine uses:
//     Matrix A port B and Matrix B port B   (shared with the sequencer)
//     Matrix C port A                       (shared with write_back)
//   The sequencer and write_back multiplex these ports (vu_*_en selects).
//   Instructions run one after the other, so the matrix engine is idle
//   during a MOV. The DMA-side ports (loaders, unloader) stay free, so
//   streaming to / from DDR is not disturbed.
//
// Pipeline (BRAM read latency 1), n rows take n + 4 clocks:
//   R  read address presented on the source port          (rd_en_q)
//   D  BRAM output valid                                    (d_v)
//   C  all three BRAM outputs registered, no logic between  (c_v)
//      the BRAM and the flip-flops: keeps the 125 MHz paths short
//   W  source row selected, write presented on the destination port (wr_en_q)
//   done pulses when the last write has been taken by the BRAM.
//
// Memory codes: 0 = Matrix A, 1 = Matrix B, 2 = Matrix C (as in the ISA).
// prog_ctrl guarantees src != dst, both < 3, rows >= 1 and in range.
// ============================================================================
module mm_vector_unit #(
    parameter N     = 8,
    parameter DW    = 16,
    parameter DEPTH = 512
)(
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 aclk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_RESET aresetn" *)
    input  wire                      aclk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 aresetn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire                      aresetn,
    // ---------------- command, from prog_ctrl
    input  wire                      vu_start,     // 1-clock pulse
    input  wire [1:0]                vu_src_mem,
    input  wire [$clog2(DEPTH)-1:0] vu_src_row,
    input  wire [1:0]                vu_dst_mem,
    input  wire [$clog2(DEPTH)-1:0] vu_dst_row,
    input  wire [$clog2(DEPTH):0]   vu_rows,      // 1 .. DEPTH
    output reg                       vu_busy,
    output reg                       vu_done,      // 1-clock pulse
    // ---------------- Matrix A port B (muxed in the sequencer)
    output wire                      vu_a_en,
    output wire                      vu_a_we,
    output wire [$clog2(DEPTH)-1:0] vu_a_addr,
    output wire [N*DW-1:0]           vu_a_wdata,
    input  wire [N*DW-1:0]           a_rddata,
    // ---------------- Matrix B port B (muxed in the sequencer)
    output wire                      vu_b_en,
    output wire                      vu_b_we,
    output wire [$clog2(DEPTH)-1:0] vu_b_addr,
    output wire [N*DW-1:0]           vu_b_wdata,
    input  wire [N*DW-1:0]           b_rddata,
    // ---------------- Matrix C port A (muxed in write_back)
    output wire                      vu_c_en,
    output wire                      vu_c_we,
    output wire [$clog2(DEPTH)-1:0] vu_c_addr,
    output wire [N*DW-1:0]           vu_c_wdata,
    input  wire [N*DW-1:0]           c_rddata
);
    localparam AB = $clog2(DEPTH);
    localparam RW = N*DW;
    localparam [1:0] MEM_A = 2'd0, MEM_B = 2'd1, MEM_C = 2'd2;
    wire rst = ~aresetn;

    reg  [1:0]    src_q, dst_q;
    reg  [AB-1:0] rd_ptr, wr_ptr;
    reg  [AB:0]   rd_left;
    reg           rd_en_q, d_v, c_v, wr_en_q;
    reg  [AB-1:0] rd_addr_q, wr_addr_q;
    reg  [RW-1:0] wr_data_q;
    reg  [RW-1:0] cap_a, cap_b, cap_c;           // stage C: BRAM outputs, registered

    // source row (from the registered BRAM outputs)
    wire [RW-1:0] src_data = (src_q == MEM_A) ? cap_a :
                             (src_q == MEM_B) ? cap_b : cap_c;

    // ---------------------------------------------------------- port drive
    // a memory is either the source (read) or the destination (write) of a MOV
    assign vu_a_en    = (rd_en_q && src_q == MEM_A) || (wr_en_q && dst_q == MEM_A);
    assign vu_a_we    =  wr_en_q && dst_q == MEM_A;
    assign vu_a_addr  = (dst_q == MEM_A) ? wr_addr_q : rd_addr_q;
    assign vu_a_wdata = wr_data_q;
    assign vu_b_en    = (rd_en_q && src_q == MEM_B) || (wr_en_q && dst_q == MEM_B);
    assign vu_b_we    =  wr_en_q && dst_q == MEM_B;
    assign vu_b_addr  = (dst_q == MEM_B) ? wr_addr_q : rd_addr_q;
    assign vu_b_wdata = wr_data_q;
    assign vu_c_en    = (rd_en_q && src_q == MEM_C) || (wr_en_q && dst_q == MEM_C);
    assign vu_c_we    =  wr_en_q && dst_q == MEM_C;
    assign vu_c_addr  = (dst_q == MEM_C) ? wr_addr_q : rd_addr_q;
    assign vu_c_wdata = wr_data_q;

    // ---------------------------------------------------------- stage C
    // BRAM outputs straight into flip-flops (no reset, no enable, no logic)
    always @(posedge aclk) begin
        cap_a <= a_rddata;
        cap_b <= b_rddata;
        cap_c <= c_rddata;
    end

    // ---------------------------------------------------------- pipeline
    always @(posedge aclk) begin
        if (rst) begin
            vu_busy <= 1'b0;  vu_done <= 1'b0;
            src_q <= MEM_A;  dst_q <= MEM_B;
            rd_ptr <= {AB{1'b0}};  wr_ptr <= {AB{1'b0}};  rd_left <= {(AB+1){1'b0}};
            rd_en_q <= 1'b0;  d_v <= 1'b0;  c_v <= 1'b0;  wr_en_q <= 1'b0;
            rd_addr_q <= {AB{1'b0}};  wr_addr_q <= {AB{1'b0}};  wr_data_q <= {RW{1'b0}};
        end else begin
            vu_done <= 1'b0;

            if (vu_start && !vu_busy) begin
                vu_busy <= 1'b1;
                src_q   <= vu_src_mem;
                dst_q   <= vu_dst_mem;
                rd_ptr  <= vu_src_row;
                wr_ptr  <= vu_dst_row;
                rd_left <= vu_rows;
                rd_en_q <= 1'b0;  d_v <= 1'b0;  c_v <= 1'b0;  wr_en_q <= 1'b0;
            end else if (vu_busy) begin
                // R: present the next read
                if (rd_left != 0) begin
                    rd_en_q   <= 1'b1;
                    rd_addr_q <= rd_ptr;
                    rd_ptr    <= rd_ptr + 1'b1;
                    rd_left   <= rd_left - 1'b1;
                end else begin
                    rd_en_q   <= 1'b0;
                end
                // D: the BRAM took the address presented in the last clock
                d_v <= rd_en_q;
                // C: cap_a/b/c take the BRAM outputs at this edge
                c_v <= d_v;
                // W: select the source row and present the write
                wr_en_q <= c_v;
                if (c_v) begin
                    wr_data_q <= src_data;
                    wr_addr_q <= wr_ptr;
                    wr_ptr    <= wr_ptr + 1'b1;
                end
                // finished when the only thing left is the write the BRAM takes now
                if (rd_left == 0 && !rd_en_q && !d_v && !c_v) begin
                    vu_busy <= 1'b0;
                    vu_done <= 1'b1;
                    wr_en_q <= 1'b0;
                end
            end
        end
    end
endmodule
