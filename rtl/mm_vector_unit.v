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
// v2.5: VADD, VSUB, VMUL, VAXPY - element-wise on n rows (8 values per row).
//       The arithmetic runs on PE row 0 of the PE array (8 DSPs, no extra
//       DSPs): this block reads one row of x and one row of y per clock,
//       sends them to the 8 lanes as A*B + C, takes the 8 results back,
//       rounds (Q15) / saturates them and writes one row to the destination.
//         VADD  x + y      (B = 1, C = y)        VSUB  x - y   (B = 1, C = -y)
//         VMUL  x * y      (B = y, C = 0)        VAXPY s*x + y (B = s, C = y)
//       Q15 (VMUL, VAXPY): result = sat16((A*B + C*2^15 + 2^14) >>> 15)
//       Integer          : result = sat16(A*B + C)
//       x and y must be in different memories; the destination may be the
//       memory of x or y: then reads and writes share that port and the
//       engine leaves a free clock for each write (about 2 clocks per row).
// v2.8: VSHIFT - MOV with a lane shift sh (1..7): reads n+1 source rows and
//       writes n rows, row i = values 8i+sh .. 8i+sh+7 of the source taken
//       as one long vector (lanes sh..7 of row i, lanes 0..sh-1 of row i+1).
//       The previous row is kept in a register, so it is still 1 row/clock.
//       prog_ctrl adds whole rows of the shift (k / 8) to the source row.
//       Use: the shifted copies of a sample stream (delay line, FIR / LMS
//       data matrix) are built on chip from the new samples only.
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
    parameter AW    = 48,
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
    input  wire [2:0]                vu_op,        // 0 MOV, 1 VADD, 2 VSUB, 3 VMUL, 4 VAXPY (v2.5)
    input  wire                      vu_q15,       // VMUL / VAXPY: Q15 result (v2.5)
    input  wire [DW-1:0]             vu_scalar,    // VAXPY s (v2.5)
    input  wire [1:0]                vu_y_mem,     // second operand y (v2.5)
    input  wire [$clog2(DEPTH)-1:0] vu_y_row,
    input  wire [2:0]                vu_shift,     // MOV only: VSHIFT lane shift 0..7 (v2.8)
    output wire                      vu_busy,
    output wire                      vu_done,      // 1-clock pulse
    output reg                       vu_sat,       // last vector op saturated (v2.5)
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
    input  wire [N*DW-1:0]           c_rddata,
    // ---------------- v2.5: PE row 0 of the PE array as 8 lanes
    output wire                      vmode,
    output reg                       lane_v,
    output reg  [N*DW-1:0]           lane_x,
    output reg  [N*DW-1:0]           lane_b,
    output reg  [N*AW-1:0]           lane_c,
    input  wire [N*AW-1:0]           lane_res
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
    reg           mv_busy, mv_done;              // MOV engine (v2.4)
    reg  [2:0]    sh_q;                          // v2.8 VSHIFT: lane shift (0 = plain MOV)
    reg           skip_q;                        // v2.8: first source row only fills prev_q
    reg  [RW-1:0] prev_q;                        // v2.8: previous source row

    // source row (from the registered BRAM outputs)
    wire [RW-1:0] src_data = (src_q == MEM_A) ? cap_a :
                             (src_q == MEM_B) ? cap_b : cap_c;

    // v2.8 VSHIFT window: lanes sh .. 7 of the previous row, then lanes 0 .. sh-1
    // of this row (lane 0 = bits DW-1:0). sh = 0 is a plain MOV.
    wire [2*RW-1:0] pair = {src_data, prev_q};
    reg  [RW-1:0]   win;
    always @(*) begin
        case (sh_q)
            3'd1:    win = pair[1*DW +: RW];
            3'd2:    win = pair[2*DW +: RW];
            3'd3:    win = pair[3*DW +: RW];
            3'd4:    win = pair[4*DW +: RW];
            3'd5:    win = pair[5*DW +: RW];
            3'd6:    win = pair[6*DW +: RW];
            3'd7:    win = pair[7*DW +: RW];
            default: win = src_data;
        endcase
    end

    // ---------------------------------------------------------- port drive
    // a memory is either the source (read) or the destination (write) of a MOV
    wire          mv_a_en    = (rd_en_q && src_q == MEM_A) || (wr_en_q && dst_q == MEM_A);
    wire          mv_a_we    =  wr_en_q && dst_q == MEM_A;
    wire [AB-1:0] mv_a_addr  = (dst_q == MEM_A) ? wr_addr_q : rd_addr_q;
    wire          mv_b_en    = (rd_en_q && src_q == MEM_B) || (wr_en_q && dst_q == MEM_B);
    wire          mv_b_we    =  wr_en_q && dst_q == MEM_B;
    wire [AB-1:0] mv_b_addr  = (dst_q == MEM_B) ? wr_addr_q : rd_addr_q;
    wire          mv_c_en    = (rd_en_q && src_q == MEM_C) || (wr_en_q && dst_q == MEM_C);
    wire          mv_c_we    =  wr_en_q && dst_q == MEM_C;
    wire [AB-1:0] mv_c_addr  = (dst_q == MEM_C) ? wr_addr_q : rd_addr_q;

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
            mv_busy <= 1'b0;  mv_done <= 1'b0;
            src_q <= MEM_A;  dst_q <= MEM_B;
            rd_ptr <= {AB{1'b0}};  wr_ptr <= {AB{1'b0}};  rd_left <= {(AB+1){1'b0}};
            rd_en_q <= 1'b0;  d_v <= 1'b0;  c_v <= 1'b0;  wr_en_q <= 1'b0;
            rd_addr_q <= {AB{1'b0}};  wr_addr_q <= {AB{1'b0}};  wr_data_q <= {RW{1'b0}};
            sh_q <= 3'd0;  skip_q <= 1'b0;
        end else begin
            mv_done <= 1'b0;

            if (vu_start && vu_op == 3'd0 && !mv_busy) begin
                mv_busy <= 1'b1;
                src_q   <= vu_src_mem;
                dst_q   <= vu_dst_mem;
                rd_ptr  <= vu_src_row;
                wr_ptr  <= vu_dst_row;
                // VSHIFT reads one row more than it writes
                rd_left <= vu_rows + ((vu_shift != 3'd0) ? 1'b1 : 1'b0);
                sh_q    <= vu_shift;
                skip_q  <= (vu_shift != 3'd0);
                rd_en_q <= 1'b0;  d_v <= 1'b0;  c_v <= 1'b0;  wr_en_q <= 1'b0;
            end else if (mv_busy) begin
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
                // W: select the source row (shifted window for VSHIFT) and
                // present the write; VSHIFT's first source row is only kept
                wr_en_q <= c_v && !skip_q;
                if (c_v) begin
                    prev_q <= src_data;
                    skip_q <= 1'b0;
                    if (!skip_q) begin
                        wr_data_q <= win;
                        wr_addr_q <= wr_ptr;
                        wr_ptr    <= wr_ptr + 1'b1;
                    end
                end
                // finished when the only thing left is the write the BRAM takes now
                if (rd_left == 0 && !rd_en_q && !d_v && !c_v) begin
                    mv_busy <= 1'b0;
                    mv_done <= 1'b1;
                    wr_en_q <= 1'b0;
                end
            end
        end
    end

    // ================================================================ v2.5 arithmetic
    // Pipeline (x and y read together; one row per clock, or a free clock per
    // write when the destination memory is also a source memory):
    //   R   read addresses presented               (ar_rv)
    //   D   BRAM outputs valid                      (ar_dv)
    //   C   BRAM outputs registered (cap_*)         (ar_cv)
    //   L   lane inputs registered -> PE row 0      (lane_v)
    //   P1..P3  DSP stages in the PE (A/B, M, P)    (ar_p1..ar_p3: lane_res valid at P3)
    //   S   rounded / shifted result registered     (ar_sv)
    //   W   saturated row presented to the destination port (ar_wen)
    localparam [2:0] OP_MOV = 3'd0, OP_VADD = 3'd1, OP_VSUB = 3'd2, OP_VMUL = 3'd3, OP_VAXPY = 3'd4;
    localparam signed [AW-1:0] HALF = {{(AW-15){1'b0}}, 1'b1, 14'd0};      // 2^14
    localparam signed [AW-1:0] MAXV = {{(AW-DW+1){1'b0}}, {(DW-1){1'b1}}};
    localparam signed [AW-1:0] MINV = {{(AW-DW+1){1'b1}}, {(DW-1){1'b0}}};

    reg           ar_busy, ar_done;
    reg  [2:0]    op_q;
    reg           q15_q;
    reg  [DW-1:0] s_q;
    reg  [1:0]    xm_q, ym_q, dm_q;
    reg  [AB-1:0] x_ptr, y_ptr, w_ptr;
    reg  [AB:0]   ar_left;
    reg           ar_rv, ar_dv, ar_cv, ar_p1, ar_p2, ar_p3, ar_sv, ar_wen;
    reg  [AB-1:0] ar_rx, ar_ry, ar_waddr;
    reg  [RW-1:0] ar_wdata;
    reg  [N*AW-1:0] ar_s;                        // rounded / shifted lane results

    // destination shares a port with a source -> no read in the clock of a write
    wire ar_conflict = (dm_q == xm_q) || (dm_q == ym_q);
    // a write is presented next clock when the S stage is valid now
    wire ar_can_read = (ar_left != 0) && !(ar_conflict && ar_sv);

    wire [RW-1:0] x_row = (xm_q == MEM_A) ? cap_a : (xm_q == MEM_B) ? cap_b : cap_c;
    wire [RW-1:0] y_row = (ym_q == MEM_A) ? cap_a : (ym_q == MEM_B) ? cap_b : cap_c;

    assign vmode = ar_busy;

    // ---------------------------------------------------------- arithmetic port drive
    wire          ar_a_en   = (ar_rv && (xm_q == MEM_A || ym_q == MEM_A)) || (ar_wen && dm_q == MEM_A);
    wire          ar_a_we   =  ar_wen && dm_q == MEM_A;
    wire [AB-1:0] ar_a_addr = (ar_wen && dm_q == MEM_A) ? ar_waddr : (xm_q == MEM_A ? ar_rx : ar_ry);
    wire          ar_b_en   = (ar_rv && (xm_q == MEM_B || ym_q == MEM_B)) || (ar_wen && dm_q == MEM_B);
    wire          ar_b_we   =  ar_wen && dm_q == MEM_B;
    wire [AB-1:0] ar_b_addr = (ar_wen && dm_q == MEM_B) ? ar_waddr : (xm_q == MEM_B ? ar_rx : ar_ry);
    wire          ar_c_en   = (ar_rv && (xm_q == MEM_C || ym_q == MEM_C)) || (ar_wen && dm_q == MEM_C);
    wire          ar_c_we   =  ar_wen && dm_q == MEM_C;
    wire [AB-1:0] ar_c_addr = (ar_wen && dm_q == MEM_C) ? ar_waddr : (xm_q == MEM_C ? ar_rx : ar_ry);

    // ---------------------------------------------------------- shared outputs
    // only one engine runs at a time (prog_ctrl issues one instruction at a time)
    assign vu_a_en    = mv_a_en | ar_a_en;
    assign vu_a_we    = mv_a_we | ar_a_we;
    assign vu_a_addr  = ar_busy ? ar_a_addr : mv_a_addr;
    assign vu_a_wdata = ar_busy ? ar_wdata  : wr_data_q;
    assign vu_b_en    = mv_b_en | ar_b_en;
    assign vu_b_we    = mv_b_we | ar_b_we;
    assign vu_b_addr  = ar_busy ? ar_b_addr : mv_b_addr;
    assign vu_b_wdata = ar_busy ? ar_wdata  : wr_data_q;
    assign vu_c_en    = mv_c_en | ar_c_en;
    assign vu_c_we    = mv_c_we | ar_c_we;
    assign vu_c_addr  = ar_busy ? ar_c_addr : mv_c_addr;
    assign vu_c_wdata = ar_busy ? ar_wdata  : wr_data_q;
    assign vu_busy    = mv_busy | ar_busy;
    assign vu_done    = mv_done | ar_done;

    // ---------------------------------------------------------- lane operands (stage L)
    integer jl;
    always @(posedge aclk) begin
        for (jl = 0; jl < N; jl = jl + 1) begin
            lane_x[jl*DW +: DW] <= x_row[jl*DW +: DW];
            case (op_q)
                OP_VMUL:  lane_b[jl*DW +: DW] <= y_row[jl*DW +: DW];
                OP_VAXPY: lane_b[jl*DW +: DW] <= s_q;
                default:  lane_b[jl*DW +: DW] <= {{(DW-1){1'b0}}, 1'b1};      // VADD / VSUB: B = 1
            endcase
            case (op_q)
                OP_VADD:  lane_c[jl*AW +: AW] <=  {{(AW-DW){y_row[jl*DW+DW-1]}}, y_row[jl*DW +: DW]};
                OP_VSUB:  lane_c[jl*AW +: AW] <= -{{(AW-DW){y_row[jl*DW+DW-1]}}, y_row[jl*DW +: DW]};
                OP_VAXPY: lane_c[jl*AW +: AW] <= q15_q ?
                              ({{(AW-DW){y_row[jl*DW+DW-1]}}, y_row[jl*DW +: DW]} <<< 15) :
                               {{(AW-DW){y_row[jl*DW+DW-1]}}, y_row[jl*DW +: DW]};
                default:  lane_c[jl*AW +: AW] <= {AW{1'b0}};                  // VMUL
            endcase
        end
    end

    // ---------------------------------------------------------- round / saturate (stages S, W)
    wire [RW-1:0] sat_row;
    wire [N-1:0]  sat_lane;
    genvar g;
    generate
        for (g = 0; g < N; g = g + 1) begin : g_lane
            wire signed [AW-1:0] r  = lane_res[g*AW +: AW];
            wire signed [AW-1:0] rq = q15_q ? ((r + HALF) >>> 15) : r;
            always @(posedge aclk) ar_s[g*AW +: AW] <= rq;
            wire signed [AW-1:0] t  = ar_s[g*AW +: AW];
            wire hi = (t > MAXV);
            wire lo = (t < MINV);
            assign sat_lane[g]         = hi | lo;
            assign sat_row[g*DW +: DW] = hi ? MAXV[DW-1:0] : (lo ? MINV[DW-1:0] : t[DW-1:0]);
        end
    endgenerate

    // ---------------------------------------------------------- arithmetic control
    always @(posedge aclk) begin
        if (rst) begin
            ar_busy <= 1'b0;  ar_done <= 1'b0;  vu_sat <= 1'b0;
            op_q <= OP_VADD;  q15_q <= 1'b0;  s_q <= {DW{1'b0}};
            xm_q <= MEM_A;  ym_q <= MEM_B;  dm_q <= MEM_C;
            x_ptr <= {AB{1'b0}};  y_ptr <= {AB{1'b0}};  w_ptr <= {AB{1'b0}};  ar_left <= {(AB+1){1'b0}};
            ar_rv <= 1'b0;  ar_dv <= 1'b0;  ar_cv <= 1'b0;  lane_v <= 1'b0;
            ar_p1 <= 1'b0;  ar_p2 <= 1'b0;  ar_p3 <= 1'b0;  ar_sv <= 1'b0;  ar_wen <= 1'b0;
            ar_rx <= {AB{1'b0}};  ar_ry <= {AB{1'b0}};  ar_waddr <= {AB{1'b0}};  ar_wdata <= {RW{1'b0}};
        end else begin
            ar_done <= 1'b0;
            if (vu_start && vu_op != OP_MOV && !ar_busy && !mv_busy) begin
                ar_busy <= 1'b1;  vu_sat <= 1'b0;
                op_q    <= vu_op;  q15_q <= vu_q15;  s_q <= vu_scalar;
                xm_q    <= vu_src_mem;  ym_q <= vu_y_mem;  dm_q <= vu_dst_mem;
                x_ptr   <= vu_src_row;  y_ptr <= vu_y_row;  w_ptr <= vu_dst_row;
                ar_left <= vu_rows;
                ar_rv <= 1'b0;  ar_dv <= 1'b0;  ar_cv <= 1'b0;  lane_v <= 1'b0;
                ar_p1 <= 1'b0;  ar_p2 <= 1'b0;  ar_p3 <= 1'b0;  ar_sv <= 1'b0;  ar_wen <= 1'b0;
            end else if (ar_busy) begin
                // R: present the next x / y reads
                if (ar_can_read) begin
                    ar_rv   <= 1'b1;
                    ar_rx   <= x_ptr;  x_ptr <= x_ptr + 1'b1;
                    ar_ry   <= y_ptr;  y_ptr <= y_ptr + 1'b1;
                    ar_left <= ar_left - 1'b1;
                end else begin
                    ar_rv   <= 1'b0;
                end
                ar_dv  <= ar_rv;                 // D
                ar_cv  <= ar_dv;                 // C: cap_* valid next clock
                lane_v <= ar_cv;                 // L: lane operands registered
                ar_p1  <= lane_v;                // P1..P3 mirror the PE pipeline
                ar_p2  <= ar_p1;
                ar_p3  <= ar_p2;                 // lane_res valid while ar_p3
                ar_sv  <= ar_p3;                 // S: ar_s valid
                ar_wen <= ar_sv;                 // W: write presented
                if (ar_sv) begin
                    ar_wdata <= sat_row;
                    ar_waddr <= w_ptr;
                    w_ptr    <= w_ptr + 1'b1;
                    if (|sat_lane) vu_sat <= 1'b1;
                end
                // finished when the only thing left is the write the BRAM takes now
                if (ar_left == 0 && !ar_rv && !ar_dv && !ar_cv && !lane_v &&
                    !ar_p1 && !ar_p2 && !ar_p3 && !ar_sv) begin
                    ar_busy <= 1'b0;
                    ar_done <= 1'b1;
                    ar_wen  <= 1'b0;
                end
            end
        end
    end
endmodule
