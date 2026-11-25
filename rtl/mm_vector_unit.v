`timescale 1ns/1ps
// ============================================================================
// mm_vector_unit - 8-lane row engine on the compute side of the BRAMs
//                                     (block "vector_unit", v2.4 MOV, v2.5 ALU)
//
// One BRAM row = 8 int16 lanes. For every row i of an operation:
//   MOV    dst = a                                   (v2.4)
//   VADD   dst = sat(a + b)                          (v2.5)
//   VSUB   dst = sat(a - b)
//   VMUL   dst = sat(a * b)          Q15: sat((a*b + 2^14) >> 15)
//   VAXPY  dst = sat(a + k*b)        Q15: sat((a*2^15 + k*b + 2^14) >> 15)
// a = row i of source 1, b = row i of source 2. A source in memory 3 (S) is
// a scalar broadcast to all lanes (vu_s1 / vu_s2), so VMUL with a scalar
// source scales a vector and VAXPY with a = 0 is k*b. MOV has no source 2.
// All results saturate to int16; lanes are independent.
//
// Which BRAM ports
//   Only the compute-side ports, the same ones the matrix engine uses:
//     Matrix A port B and Matrix B port B   (shared with the sequencer)
//     Matrix C port A                       (shared with write_back)
//   Instructions run one at a time, so the matrix engine is idle; the
//   DMA-side ports stay free for streaming.
//
// Port schedule (v2.5): each memory has ONE compute-side port, and a row
// needs up to two reads and one write. Rows are issued in periods of T
// clocks; inside a period every access has a fixed offset, so no port is
// used twice in the same clock:
//   source 1 read at offset 0, source 2 read at offset 1 if it is in the
//   same memory as source 1 (else 0), the write at offset = number of reads
//   from the destination memory. T = most accesses to one memory per row:
//     three different memories (e.g. C = A + B)      T = 1, 1 row per clock
//     two operands in one memory (e.g. B = B + k*C)  T = 2
//     everything in one memory (A = A + A)           T = 3
//   Results wait in a 2-entry FIFO for their write offset.
//   Source and destination ranges must be either identical (in place) or
//   disjoint.
//
// Pipeline: issue -> BRAM -> capture (BRAM outputs straight into flip-flops)
//   -> operands -> multiply / add (8 DSP48) -> round, saturate -> FIFO ->
//   write. n rows take about T*n + 8 clocks.
//
// Memory codes: 0 = Matrix A, 1 = Matrix B, 2 = Matrix C, 3 = scalar.
// prog_ctrl checks the operands, sizes and ranges before vu_start.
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
    input  wire [2:0]                vu_op,        // 0 MOV, 1 VADD, 2 VSUB, 3 VMUL, 4 VAXPY
    input  wire                      vu_q15,
    input  wire [1:0]                vu_src_mem,   // source 1
    input  wire [$clog2(DEPTH)-1:0] vu_src_row,
    input  wire [1:0]                vu_src2_mem,  // source 2 (not used by MOV)
    input  wire [$clog2(DEPTH)-1:0] vu_src2_row,
    input  wire [1:0]                vu_dst_mem,
    input  wire [$clog2(DEPTH)-1:0] vu_dst_row,
    input  wire [$clog2(DEPTH):0]   vu_rows,      // 1 .. DEPTH
    input  wire [DW-1:0]             vu_s1,        // scalar for source 1 in memory S
    input  wire [DW-1:0]             vu_s2,        // scalar for source 2 in memory S
    input  wire [DW-1:0]             vu_k,         // VAXPY multiplier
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
    localparam [1:0] MEM_A = 2'd0, MEM_B = 2'd1, MEM_C = 2'd2, MEM_S = 2'd3;
    localparam [2:0] OP_MOV = 3'd0, OP_ADD = 3'd1, OP_SUB = 3'd2, OP_MUL = 3'd3, OP_AXPY = 3'd4;
    wire rst = ~aresetn;

    // ---------------------------------------------------------- schedule of the new command
    wire       n_r1 = (vu_src_mem != MEM_S);
    wire       n_r2 = (vu_op != OP_MOV) && (vu_src2_mem != MEM_S);
    wire [1:0] acc_a = {1'b0, n_r1 && vu_src_mem  == MEM_A} + {1'b0, n_r2 && vu_src2_mem == MEM_A} +
                       {1'b0, vu_dst_mem == MEM_A};
    wire [1:0] acc_b = {1'b0, n_r1 && vu_src_mem  == MEM_B} + {1'b0, n_r2 && vu_src2_mem == MEM_B} +
                       {1'b0, vu_dst_mem == MEM_B};
    wire [1:0] acc_c = {1'b0, n_r1 && vu_src_mem  == MEM_C} + {1'b0, n_r2 && vu_src2_mem == MEM_C} +
                       {1'b0, vu_dst_mem == MEM_C};
    wire [1:0] acc_ab  = (acc_a > acc_b) ? acc_a : acc_b;
    wire [1:0] n_t     = (acc_ab > acc_c) ? acc_ab : acc_c;          // 1..3
    wire       n_r2off = n_r1 && n_r2 && (vu_src2_mem == vu_src_mem);
    wire [1:0] n_woff  = {1'b0, n_r1 && vu_src_mem  == vu_dst_mem} +
                         {1'b0, n_r2 && vu_src2_mem == vu_dst_mem};

    // ---------------------------------------------------------- command registers
    reg  [2:0]    op_q;
    reg           q15_q, r1_q, r2_q, r2off_q;
    reg  [1:0]    m1_q, m2_q, md_q, tm1_q, woff_q, ph;
    reg  [AB-1:0] base1_q, base2_q, based_q, i_rd, i_wr;
    reg  [AB:0]   rd_left, wr_left;
    reg  [DW-1:0] s1_q, s2_q, k_q;
    reg           fin;

    // ---------------------------------------------------------- port registers
    reg           pa_en, pa_we, pb_en, pb_we, pc_en, pc_we;
    reg  [AB-1:0] pa_addr, pb_addr, pc_addr;
    reg  [RW-1:0] p_wdata;
    assign vu_a_en = pa_en;  assign vu_a_we = pa_we;  assign vu_a_addr = pa_addr;  assign vu_a_wdata = p_wdata;
    assign vu_b_en = pb_en;  assign vu_b_we = pb_we;  assign vu_b_addr = pb_addr;  assign vu_b_wdata = p_wdata;
    assign vu_c_en = pc_en;  assign vu_c_we = pc_we;  assign vu_c_addr = pc_addr;  assign vu_c_wdata = p_wdata;

    // ---------------------------------------------------------- result FIFO (2 entries)
    reg  [RW-1:0] f0, f1;
    reg  [1:0]    f_cnt;

    // ---------------------------------------------------------- issue decisions for the next clock
    wire [1:0]    phn   = (ph == tm1_q) ? 2'd0 : ph + 2'd1;
    wire          rd_go = vu_busy && !fin && (rd_left != 0);
    wire          rd1   = rd_go && r1_q && (phn == 2'd0);
    wire          rd2   = rd_go && r2_q && (phn == {1'b0, r2off_q});
    wire          tok   = rd_go && (phn == {1'b0, r2off_q});        // last read of the row
    wire          wr    = vu_busy && !fin && (f_cnt != 2'd0) && (phn == woff_q);
    wire [AB-1:0] a1    = base1_q + i_rd;
    wire [AB-1:0] a2    = base2_q + i_rd;
    wire [AB-1:0] ad    = based_q + i_wr;

    // ---------------------------------------------------------- tags that follow the reads
    reg  i_op1, i_op2, i_tok;            // the port presents this read now
    reg  d_op1, d_op2, d_tok;            // BRAM output valid now
    reg  c_op1, c_op2, c_tok;            // cap_* hold it now
    reg  o_tok, p1_v, p2_v;              // operands / products / result valid

    reg  [RW-1:0] cap_a, cap_b, cap_c;   // BRAM outputs, registered
    reg  [RW-1:0] opa, opb;              // operands of one row

    wire [RW-1:0] cap1 = (m1_q == MEM_A) ? cap_a : (m1_q == MEM_B) ? cap_b : cap_c;
    wire [RW-1:0] cap2 = (m2_q == MEM_A) ? cap_a : (m2_q == MEM_B) ? cap_b : cap_c;

    always @(posedge aclk) begin
        cap_a <= a_rddata;
        cap_b <= b_rddata;
        cap_c <= c_rddata;
    end

    // ---------------------------------------------------------- 8 lanes
    // stage 1: product (DSP48), sum, difference; stage 2: round, saturate
    wire [RW-1:0] res;                   // result row (stage 2 registers)
    genvar g;
    generate
        for (g = 0; g < N; g = g + 1) begin : g_lane
            wire signed [DW-1:0]   a  = opa[g*DW +: DW];
            wire signed [DW-1:0]   b  = opb[g*DW +: DW];
            wire signed [DW-1:0]   k  = k_q;
            wire signed [DW-1:0]   mx = (op_q == OP_MUL) ? a : k;
            reg  signed [2*DW-1:0] prod;          // a*b or k*b
            reg  signed [DW:0]     sum, dif;      // 17 bit
            reg  signed [DW-1:0]   a1r;
            reg         [DW-1:0]   yr;
            always @(posedge aclk) begin
                prod <= mx * b;
                sum  <= a + b;
                dif  <= a - b;
                a1r  <= a;
            end
            // stage 2 (34-bit signed arithmetic, sign extension written out)
            wire signed [2*DW+1:0] a_q15  = {{3{a1r[DW-1]}}, a1r, {(DW-1){1'b0}}};    // a * 2^15
            wire signed [2*DW+1:0] a_int  = {{(DW+2){a1r[DW-1]}}, a1r};               // a
            wire signed [2*DW+1:0] p_ext  = {{2{prod[2*DW-1]}}, prod};                // a*b or k*b
            wire signed [2*DW+1:0] s_ext  = {{(DW+1){sum[DW]}}, sum};
            wire signed [2*DW+1:0] d_ext  = {{(DW+1){dif[DW]}}, dif};
            wire signed [2*DW+1:0] axpy   = (q15_q ? a_q15 : a_int) + p_ext;
            wire signed [2*DW+1:0] pre    = (op_q == OP_MUL)  ? p_ext :
                                            (op_q == OP_AXPY) ? axpy  :
                                            (op_q == OP_SUB)  ? d_ext : s_ext;
            wire signed [2*DW+1:0] rnd_q  = (pre + 34'sd16384) >>> 15;
            wire                   do_q   = q15_q && (op_q == OP_MUL || op_q == OP_AXPY);
            wire signed [2*DW+1:0] v      = do_q ? rnd_q : pre;
            wire hi = (v > 34'sd32767);
            wire lo = (v < -34'sd32768);
            always @(posedge aclk)
                yr <= (op_q == OP_MOV) ? a1r : hi ? 16'h7FFF : lo ? 16'h8000 : v[DW-1:0];
            assign res[g*DW +: DW] = yr;
        end
    endgenerate

    // ---------------------------------------------------------- control
    always @(posedge aclk) begin
        if (rst) begin
            vu_busy <= 1'b0;  vu_done <= 1'b0;  fin <= 1'b0;
            op_q <= OP_MOV;  q15_q <= 1'b0;  r1_q <= 1'b0;  r2_q <= 1'b0;  r2off_q <= 1'b0;
            m1_q <= MEM_A;  m2_q <= MEM_A;  md_q <= MEM_B;  tm1_q <= 2'd0;  woff_q <= 2'd0;  ph <= 2'd0;
            base1_q <= {AB{1'b0}};  base2_q <= {AB{1'b0}};  based_q <= {AB{1'b0}};
            i_rd <= {AB{1'b0}};  i_wr <= {AB{1'b0}};  rd_left <= {(AB+1){1'b0}};  wr_left <= {(AB+1){1'b0}};
            s1_q <= {DW{1'b0}};  s2_q <= {DW{1'b0}};  k_q <= {DW{1'b0}};
            pa_en <= 1'b0;  pa_we <= 1'b0;  pb_en <= 1'b0;  pb_we <= 1'b0;  pc_en <= 1'b0;  pc_we <= 1'b0;
            pa_addr <= {AB{1'b0}};  pb_addr <= {AB{1'b0}};  pc_addr <= {AB{1'b0}};  p_wdata <= {RW{1'b0}};
            f0 <= {RW{1'b0}};  f1 <= {RW{1'b0}};  f_cnt <= 2'd0;
            i_op1 <= 1'b0;  i_op2 <= 1'b0;  i_tok <= 1'b0;
            d_op1 <= 1'b0;  d_op2 <= 1'b0;  d_tok <= 1'b0;
            c_op1 <= 1'b0;  c_op2 <= 1'b0;  c_tok <= 1'b0;
            o_tok <= 1'b0;  p1_v <= 1'b0;  p2_v <= 1'b0;
            opa <= {RW{1'b0}};  opb <= {RW{1'b0}};
        end else begin
            vu_done <= 1'b0;

            // ---------------- tags (valid bits) move one stage per clock
            i_op1 <= rd1;    i_op2 <= rd2;    i_tok <= tok;
            d_op1 <= i_op1;  d_op2 <= i_op2;  d_tok <= i_tok;
            c_op1 <= d_op1;  c_op2 <= d_op2;  c_tok <= d_tok;
            o_tok <= c_tok;  p1_v  <= o_tok;  p2_v  <= p1_v;

            // ---------------- operands: from the captured BRAM rows or the scalars
            if (c_op1) opa <= cap1;
            if (c_op2) opb <= cap2;
            if (c_tok && !r1_q) opa <= {N{s1_q}};
            if (c_tok && !r2_q) opb <= {N{s2_q}};

            if (vu_start && !vu_busy) begin
                // ---------------- new command
                vu_busy <= 1'b1;   fin <= 1'b0;
                op_q    <= vu_op;  q15_q <= vu_q15;
                r1_q    <= n_r1;   r2_q  <= n_r2;  r2off_q <= n_r2off;
                m1_q    <= vu_src_mem;  m2_q <= vu_src2_mem;  md_q <= vu_dst_mem;
                tm1_q   <= n_t - 2'd1;  woff_q <= n_woff;
                ph      <= n_t - 2'd1;              // first issue clock has phase 0
                base1_q <= vu_src_row;  base2_q <= vu_src2_row;  based_q <= vu_dst_row;
                i_rd    <= {AB{1'b0}};  i_wr <= {AB{1'b0}};
                rd_left <= vu_rows;     wr_left <= vu_rows;
                s1_q    <= vu_s1;  s2_q <= vu_s2;  k_q <= vu_k;
                f_cnt   <= 2'd0;
            end else if (vu_busy) begin
                ph <= phn;

                // ---------------- port registers for the next clock
                // (the schedule gives each memory at most one access per clock)
                pa_en <= (wr && md_q == MEM_A) || (rd1 && m1_q == MEM_A) || (rd2 && m2_q == MEM_A);
                pb_en <= (wr && md_q == MEM_B) || (rd1 && m1_q == MEM_B) || (rd2 && m2_q == MEM_B);
                pc_en <= (wr && md_q == MEM_C) || (rd1 && m1_q == MEM_C) || (rd2 && m2_q == MEM_C);
                pa_we <= wr && md_q == MEM_A;
                pb_we <= wr && md_q == MEM_B;
                pc_we <= wr && md_q == MEM_C;
                pa_addr <= (wr && md_q == MEM_A) ? ad : (rd1 && m1_q == MEM_A) ? a1 : a2;
                pb_addr <= (wr && md_q == MEM_B) ? ad : (rd1 && m1_q == MEM_B) ? a1 : a2;
                pc_addr <= (wr && md_q == MEM_C) ? ad : (rd1 && m1_q == MEM_C) ? a1 : a2;
                p_wdata <= f0;

                if (tok) begin
                    i_rd    <= i_rd + 1'b1;
                    rd_left <= rd_left - 1'b1;
                end
                if (wr) begin
                    i_wr    <= i_wr + 1'b1;
                    wr_left <= wr_left - 1'b1;
                    if (wr_left == 1) fin <= 1'b1;     // last write goes to the BRAM next clock
                end

                // ---------------- result FIFO: push on p2_v, pop on wr
                case ({p2_v, wr})
                    2'b10: begin
                        if (f_cnt == 2'd0) f0 <= res; else f1 <= res;
                        f_cnt <= f_cnt + 2'd1;
                    end
                    2'b01: begin
                        f0    <= f1;
                        f_cnt <= f_cnt - 2'd1;
                    end
                    2'b11: begin
                        if (f_cnt == 2'd1) f0 <= res;
                        else begin f0 <= f1;  f1 <= res; end
                    end
                    default: ;
                endcase

                // ---------------- the last write has been taken by the BRAM
                if (fin) begin
                    vu_busy <= 1'b0;
                    vu_done <= 1'b1;
                    fin     <= 1'b0;
                    pa_en <= 1'b0;  pb_en <= 1'b0;  pc_en <= 1'b0;
                    pa_we <= 1'b0;  pb_we <= 1'b0;  pc_we <= 1'b0;
                end
            end
        end
    end
endmodule
