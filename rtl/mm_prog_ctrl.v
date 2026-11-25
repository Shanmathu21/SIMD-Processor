`timescale 1ns/1ps
// ============================================================================
// mm_prog_ctrl - program sequencer: PC, instruction memory, decoder,
//                exceptions                    (block "prog_ctrl", v2.2 / v2.4 / v2.5)
//
// The ARM writes a program into the instruction memory (AXI-Lite, offsets
// 0x400 + 4*i in ctrl_regs), then writes PROG_CTRL.RUN. This block then
// fetches, decodes and executes one instruction after the other: MMUL drives
// the existing sequencer / write_back exactly like a register-mode START,
// MOV (v2.4) drives the vector_unit. END (or a fault) raises the interrupt
// once for the whole program.
// v2.4: RUN starts at PROG_ENTRY (ctrl_regs 0x68), so several programs can
// stay in the instruction memory and be started one after the other.
//
// Register mode (v2 behaviour) is unchanged: when no program runs, the
// start / size / base / option signals from ctrl_regs pass straight through.
//
// ---------------------------------------------------------------- format
//   31    28 27    24 23      16 15       8 7        0
//  +--------+--------+----------+----------+----------+
//  |  OPC   | FLAGS  |    RD    |   RS1    |   RS2    |     one 32-bit word
//  +--------+--------+----------+----------+----------+
//  operand (RD/RS1/RS2) for memory: {MEM[1:0], SLOT[5:0]}
//      MEM  0 = Matrix A BRAM, 1 = Matrix B, 2 = Matrix C, 3 = scalar (later)
//      SLOT = BRAM row / 8   (one slot = 8 rows = one 8x8 tile of int16)
//
// ---------------------------------------------------------------- opcodes
//   0  TRAP    illegal instruction (empty memory is all zero -> traps)
//   1  END     stop, PROG_STATUS.DONE, interrupt
//   2  CFG     M = RD, N = RS1, K = RS2              (FLAGS must be 0)
//   3  SETS    scalar s = {RS1, RS2} (16 bit, for VAXPY)  (v2.5, FLAGS must be 0)
//   4  MOV     RD <- RS1, RS2 slots (RS2 * 8 rows)   (v2.4, FLAGS must be 0)
//              any memory to any other (A, B, C; source != destination)
//   5  VADD    RD = RS1 + RS2        element-wise on an M x N block    (v2.5)
//   6  VSUB    RD = RS1 - RS2        (M, N from CFG, M*N/8 rows),
//   7  VMUL    RD = RS1 * RS2        run on PE row 0 as 8 vector lanes
//   8  VAXPY   RD = s * RS1 + RS2    FLAGS bit0 Q15 (VMUL, VAXPY only)
//              RS1 and RS2 in different memories; RD may be either of them
//  10  MMUL    C[RD] = A[RS1] * B[RS2]   sizes from CFG
//              FLAGS bit0 Q15 (round, >>15)  bit1 TA (A stored as A^T)
//                    bit2 ACC, bit3 PP: reserved, must be 0
//   9, 11-15: reserved for VPERM, MTRANS, LOOP, WAIT, SIGNAL
//             -> illegal-instruction fault for now
//
// ---------------------------------------------------------------- exceptions
//   A fault stops the program, sets PROG_STATUS.FAULT, EXC_CAUSE, EXC_PC
//   (address of the faulting instruction) and raises the interrupt.
//   1 ILLEGAL   TRAP or opcode not implemented
//   2 OPERAND   wrong memory in an operand, or reserved FLAGS bits set,
//               MOV with source = destination memory or the scalar memory,
//               vector op with both sources in one memory (v2.5)
//   3 SIZE      CFG size not a multiple of N / zero, or a matrix does not
//               fit in its BRAM from the given slot; MOV of 0 slots or
//               past the end of a memory
//   4 PC        ran past the last instruction without END
//   5 ABORT     PROG_CTRL.ABORT written (taken after the current instruction)
//
// ---------------------------------------------------------------- timing
//   FETCH -> DECODE -> (CFG: next) | (MMUL: CHK1 -> CHK2 -> ISSUE -> WAIT)
//                                  | (MOV: VWAIT)
//                                  | (VADD..VAXPY: CHK1 -> CHK2 -> VWAIT)
//   6 clocks of overhead per MMUL; the size check is pipelined over two
//   clocks like in ctrl_regs so the 125 MHz timing is kept.
//   MOV of n rows: n + 4 clocks in the vector_unit + 3 clocks here.
// ============================================================================
(* use_dsp = "no" *)              // 8x8 size products in LUTs: keep DSPs for the PEs
module mm_prog_ctrl #(
    parameter N      = 8,
    parameter DEPTH  = 512,
    parameter IDEPTH = 64          // instructions (at most 256)
)(
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 aclk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_RESET aresetn" *)
    input  wire                      aclk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 aresetn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire                      aresetn,
    // ---------------- register mode, from ctrl_regs
    input  wire                      r_start,
    input  wire [7:0]                r_dim_m,
    input  wire [7:0]                r_dim_n,
    input  wire [7:0]                r_dim_k,
    input  wire [$clog2(DEPTH)-1:0] r_a_base,
    input  wire [$clog2(DEPTH)-1:0] r_b_base,
    input  wire [$clog2(DEPTH)-1:0] r_c_base,
    input  wire                      r_ta,
    input  wire                      r_qshift,
    // ---------------- to sequencer and write_back
    output wire                      start,
    output wire [7:0]                dim_m,
    output wire [7:0]                dim_n,
    output wire [7:0]                dim_k,
    output wire [$clog2(DEPTH)-1:0] a_base,
    output wire [$clog2(DEPTH)-1:0] b_base,
    output wire [$clog2(DEPTH)-1:0] c_base,
    output wire                      ta,
    output wire                      qshift,
    // ---------------- from sequencer and write_back
    input  wire                      seq_busy,
    input  wire                      seq_done,
    input  wire                      wb_sat,
    // ---------------- to ctrl_regs
    output wire                      busy,       // multiply or program running
    output wire                      reg_done,   // done of a register-mode START
    // ---------------- program control, from / to ctrl_regs
    input  wire                      prog_run,   // 1-clock pulse
    input  wire                      prog_abort, // 1-clock pulse
    input  wire [7:0]                prog_entry, // first instruction of RUN (v2.4)
    input  wire                      imem_we,
    input  wire [7:0]                imem_waddr,
    input  wire [31:0]               imem_wdata,
    input  wire [7:0]                imem_raddr,
    output wire [31:0]               imem_rdata,
    output reg                       prog_running,
    output reg                       prog_done,  // sticky until the next RUN
    output reg                       prog_fault, // sticky until the next RUN
    output reg                       prog_sat,   // any MMUL saturated
    output wire [7:0]                prog_pc,
    output wire [7:0]                exc_pc,
    output reg  [3:0]                exc_cause,
    output reg                       prog_irq,   // 1-clock pulse: END or fault
    // ---------------- to / from vector_unit (v2.4)
    output reg                       vu_start,
    output reg  [1:0]                vu_src_mem,
    output reg  [$clog2(DEPTH)-1:0] vu_src_row,
    output reg  [1:0]                vu_dst_mem,
    output reg  [$clog2(DEPTH)-1:0] vu_dst_row,
    output reg  [$clog2(DEPTH):0]   vu_rows,
    output reg  [2:0]                vu_op,      // 0 MOV, 1 VADD, 2 VSUB, 3 VMUL, 4 VAXPY (v2.5)
    output reg                       vu_q15,
    output reg  [15:0]               vu_scalar,
    output reg  [1:0]                vu_y_mem,
    output reg  [$clog2(DEPTH)-1:0] vu_y_row,
    input  wire                      vu_sat,
    input  wire                      vu_busy,
    input  wire                      vu_done
);
    localparam LB  = $clog2(N);
    localparam AB  = $clog2(DEPTH);
    localparam IAW = (IDEPTH > 1) ? $clog2(IDEPTH) : 1;
    wire rst = ~aresetn;

    // ---------------------------------------------------------- ISA constants
    localparam [3:0] OP_TRAP = 4'd0, OP_END = 4'd1, OP_CFG = 4'd2, OP_SETS = 4'd3, OP_MOV = 4'd4,
                     OP_VADD = 4'd5, OP_VSUB = 4'd6, OP_VMUL = 4'd7, OP_VAXPY = 4'd8, OP_MMUL = 4'd10;
    localparam [1:0] MEM_A = 2'd0, MEM_B = 2'd1, MEM_C = 2'd2, MEM_S = 2'd3;
    localparam       NSLOT = DEPTH / N;           // slots per memory (64)
    localparam [3:0] EXC_NONE = 4'd0, EXC_ILLEGAL = 4'd1, EXC_OPERAND = 4'd2,
                     EXC_SIZE = 4'd3, EXC_PC = 4'd4, EXC_ABORT = 4'd5;

    // ---------------------------------------------------------- instruction memory
    // LUTRAM, one write port (AXI) and two asynchronous read ports (PC, AXI read-back).
    // Power-up contents are 0 = TRAP, so a program without END faults instead of
    // running random words.
    (* ram_style = "distributed" *) reg [31:0] imem [0:IDEPTH-1];
    integer ii;
    initial for (ii = 0; ii < IDEPTH; ii = ii + 1) imem[ii] = 32'd0;

    always @(posedge aclk)
        if (imem_we && !prog_running && imem_waddr < IDEPTH)
            imem[imem_waddr[IAW-1:0]] <= imem_wdata;

    assign imem_rdata = imem[imem_raddr[IAW-1:0]];

    // ---------------------------------------------------------- state
    localparam [2:0] S_IDLE = 3'd0, S_FETCH = 3'd1, S_DECODE = 3'd2, S_CHK1 = 3'd3,
                     S_CHK2 = 3'd4, S_ISSUE = 3'd5, S_WAIT = 3'd6, S_VWAIT = 3'd7;
    reg  [2:0]    state;
    reg  [7:0]    pc, epc;
    reg  [31:0]   ir;
    reg  [7:0]    cm, cn, ck;                 // sizes set by CFG
    reg  [AB-1:0] pab, pbb, pcb;              // base rows of the MMUL
    reg           p_ta, p_qs, p_start, abort_req;
    reg  [15:0]   mk_r, kn_r, mn_r;
    reg           dims_ok_r, dims_vok_r;
    // v2.5 vector instructions
    reg  [15:0]   scalar;                     // set by SETS
    reg           is_vec;                     // current instruction is VADD..VAXPY
    reg  [2:0]    v_op;
    reg           v_q15;
    reg  [1:0]    v_xm, v_ym, v_dm;

    wire [31:0]   imem_pc = imem[pc[IAW-1:0]];

    wire [3:0]    opc = ir[31:28];
    wire [3:0]    flg = ir[27:24];
    wire [7:0]    rd  = ir[23:16];
    wire [7:0]    rs1 = ir[15:8];
    wire [7:0]    rs2 = ir[7:0];

    function dim_ok;
        input [7:0] d;
        begin
            dim_ok = (d != 8'd0) && (d[LB-1:0] == 0);
        end
    endfunction

    // slot -> first BRAM row (slot * N), widened so the range check cannot wrap
    function [AB+LB:0] slot_row;
        input [5:0] s;
        begin
            slot_row = {{(AB+1){1'b0}}, s} << LB;
        end
    endfunction

    wire [17:0] a_end = {{(18-AB){1'b0}}, pab} + (mk_r >> LB);
    wire [17:0] b_end = {{(18-AB){1'b0}}, pbb} + (kn_r >> LB);
    wire [17:0] c_end = {{(18-AB){1'b0}}, pcb} + (mn_r >> LB);

    // operand checks for MMUL (decoded from ir)
    wire mmul_operands_ok = (flg[3:2] == 2'b00) &&
                            (rd[7:6]  == MEM_C) && (rs1[7:6] == MEM_A) && (rs2[7:6] == MEM_B) &&
                            (slot_row(rd[5:0])  < DEPTH) &&
                            (slot_row(rs1[5:0]) < DEPTH) &&
                            (slot_row(rs2[5:0]) < DEPTH);

    // operand / size checks for MOV: RD = {dst mem, slot}, RS1 = {src mem, slot}, RS2 = slots
    wire [8:0] mov_src_end = {3'b000, rs1[5:0]} + {1'b0, rs2};
    wire [8:0] mov_dst_end = {3'b000, rd[5:0]}  + {1'b0, rs2};
    wire mov_operands_ok = (flg == 4'd0) && (rd[7:6] != MEM_S) && (rs1[7:6] != MEM_S) &&
                           (rd[7:6] != rs1[7:6]);
    wire mov_size_ok     = (rs2 != 8'd0) && (mov_src_end <= NSLOT) && (mov_dst_end <= NSLOT);

    // operand checks for VADD..VAXPY (v2.5): RD = dst, RS1 = x, RS2 = y
    wire is_vop    = (opc == OP_VADD) || (opc == OP_VSUB) || (opc == OP_VMUL) || (opc == OP_VAXPY);
    wire vq15_ok   = (opc == OP_VMUL) || (opc == OP_VAXPY);       // Q15 flag allowed
    wire vec_operands_ok = (flg[3:1] == 3'b000) && (vq15_ok || !flg[0]) &&
                           (rd[7:6] != MEM_S) && (rs1[7:6] != MEM_S) && (rs2[7:6] != MEM_S) &&
                           (rs1[7:6] != rs2[7:6]);
    wire [17:0] vx_end = {{(18-AB){1'b0}}, pab} + (mn_r >> LB);
    wire [17:0] vy_end = {{(18-AB){1'b0}}, pbb} + (mn_r >> LB);
    wire [17:0] vd_end = {{(18-AB){1'b0}}, pcb} + (mn_r >> LB);
    wire [15:0] vrows  = mn_r >> LB;                          // rows of the M x N block

    // ---------------------------------------------------------- outputs
    assign start    = prog_running ? p_start : r_start;
    assign dim_m    = prog_running ? cm      : r_dim_m;
    assign dim_n    = prog_running ? cn      : r_dim_n;
    assign dim_k    = prog_running ? ck      : r_dim_k;
    assign a_base   = prog_running ? pab     : r_a_base;
    assign b_base   = prog_running ? pbb     : r_b_base;
    assign c_base   = prog_running ? pcb     : r_c_base;
    assign ta       = prog_running ? p_ta    : r_ta;
    assign qshift   = prog_running ? p_qs    : r_qshift;
    assign busy     = seq_busy | prog_running | vu_busy;
    assign reg_done = seq_done & ~prog_running;
    assign prog_pc  = pc;
    assign exc_pc   = epc;

    // ---------------------------------------------------------- FSM
    always @(posedge aclk) begin
        if (rst) begin
            state <= S_IDLE;  pc <= 8'd0;  epc <= 8'd0;  ir <= 32'd0;
            cm <= 8'd8;  cn <= 8'd8;  ck <= 8'd8;
            pab <= {AB{1'b0}};  pbb <= {AB{1'b0}};  pcb <= {AB{1'b0}};
            p_ta <= 1'b0;  p_qs <= 1'b1;  p_start <= 1'b0;  abort_req <= 1'b0;
            mk_r <= 16'd0;  kn_r <= 16'd0;  mn_r <= 16'd0;  dims_ok_r <= 1'b0;
            prog_running <= 1'b0;  prog_done <= 1'b0;  prog_fault <= 1'b0;  prog_sat <= 1'b0;
            exc_cause <= EXC_NONE;  prog_irq <= 1'b0;
            vu_start <= 1'b0;  vu_src_mem <= MEM_C;  vu_dst_mem <= MEM_B;
            vu_src_row <= {AB{1'b0}};  vu_dst_row <= {AB{1'b0}};  vu_rows <= {(AB+1){1'b0}};
            vu_op <= 3'd0;  vu_q15 <= 1'b0;  vu_scalar <= 16'd0;  vu_y_mem <= MEM_B;  vu_y_row <= {AB{1'b0}};
            scalar <= 16'd0;  is_vec <= 1'b0;  v_op <= 3'd1;  v_q15 <= 1'b0;
            v_xm <= MEM_A;  v_ym <= MEM_B;  v_dm <= MEM_C;  dims_vok_r <= 1'b0;
        end else begin
            p_start  <= 1'b0;
            prog_irq <= 1'b0;
            vu_start <= 1'b0;
            if (prog_abort && prog_running) abort_req <= 1'b1;

            case (state)
            // ------------------------------------------------ wait for RUN
            S_IDLE:
                if (prog_run && !seq_busy && !vu_busy) begin
                    pc <= prog_entry;  epc <= prog_entry;
                    prog_running <= 1'b1;
                    prog_done    <= 1'b0;
                    prog_fault   <= 1'b0;
                    prog_sat     <= 1'b0;
                    exc_cause    <= EXC_NONE;
                    abort_req    <= 1'b0;
                    state        <= S_FETCH;
                end

            // ------------------------------------------------ fetch
            S_FETCH:
                if (abort_req) begin
                    prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                    exc_cause <= EXC_ABORT;  epc <= pc;  state <= S_IDLE;
                end else if (pc >= IDEPTH) begin          // PROG_ENTRY beyond the memory
                    prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                    exc_cause <= EXC_PC;  epc <= pc;  state <= S_IDLE;
                end else begin
                    ir    <= imem_pc;
                    state <= S_DECODE;
                end

            // ------------------------------------------------ decode / execute short ops
            S_DECODE:
                case (opc)
                OP_END: begin
                    prog_running <= 1'b0;  prog_done <= 1'b1;  prog_irq <= 1'b1;
                    state <= S_IDLE;
                end
                OP_CFG:
                    if (flg != 4'd0) begin
                        prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                        exc_cause <= EXC_OPERAND;  epc <= pc;  state <= S_IDLE;
                    end else begin
                        cm <= rd;  cn <= rs1;  ck <= rs2;
                        if (pc == IDEPTH - 1) begin
                            prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                            exc_cause <= EXC_PC;  epc <= pc;  state <= S_IDLE;
                        end else begin
                            pc    <= pc + 8'd1;
                            state <= S_FETCH;
                        end
                    end
                OP_SETS:                             // v2.5: scalar for VAXPY
                    if (flg != 4'd0) begin
                        prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                        exc_cause <= EXC_OPERAND;  epc <= pc;  state <= S_IDLE;
                    end else begin
                        scalar <= {rs1, rs2};
                        if (pc == IDEPTH - 1) begin
                            prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                            exc_cause <= EXC_PC;  epc <= pc;  state <= S_IDLE;
                        end else begin
                            pc    <= pc + 8'd1;
                            state <= S_FETCH;
                        end
                    end
                OP_VADD, OP_VSUB, OP_VMUL, OP_VAXPY: // v2.5: lanes on PE row 0
                    if (!vec_operands_ok) begin
                        prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                        exc_cause <= EXC_OPERAND;  epc <= pc;  state <= S_IDLE;
                    end else begin
                        is_vec <= 1'b1;
                        v_op   <= (opc == OP_VADD) ? 3'd1 : (opc == OP_VSUB) ? 3'd2 :
                                  (opc == OP_VMUL) ? 3'd3 : 3'd4;
                        v_q15  <= flg[0];
                        v_xm   <= rs1[7:6];  v_ym <= rs2[7:6];  v_dm <= rd[7:6];
                        pab    <= slot_row(rs1[5:0]);   // x
                        pbb    <= slot_row(rs2[5:0]);   // y
                        pcb    <= slot_row(rd[5:0]);    // destination
                        state  <= S_CHK1;
                    end
                OP_MMUL:
                    if (!mmul_operands_ok) begin
                        prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                        exc_cause <= EXC_OPERAND;  epc <= pc;  state <= S_IDLE;
                    end else begin
                        is_vec <= 1'b0;
                        p_qs  <= flg[0];
                        p_ta  <= flg[1];
                        pab   <= slot_row(rs1[5:0]);
                        pbb   <= slot_row(rs2[5:0]);
                        pcb   <= slot_row(rd[5:0]);
                        state <= S_CHK1;
                    end
                OP_MOV:                              // v2.4: row copy in the vector_unit
                    if (!mov_operands_ok) begin
                        prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                        exc_cause <= EXC_OPERAND;  epc <= pc;  state <= S_IDLE;
                    end else if (!mov_size_ok) begin
                        prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                        exc_cause <= EXC_SIZE;  epc <= pc;  state <= S_IDLE;
                    end else begin
                        vu_src_mem <= rs1[7:6];
                        vu_src_row <= slot_row(rs1[5:0]);
                        vu_dst_mem <= rd[7:6];
                        vu_dst_row <= slot_row(rd[5:0]);
                        vu_rows    <= rs2 << LB;      // slots -> rows (at most DEPTH)
                        vu_op      <= 3'd0;           // MOV
                        is_vec     <= 1'b0;
                        vu_start   <= 1'b1;           // seen by the vector_unit next clock
                        state      <= S_VWAIT;
                    end
                default: begin                       // TRAP and not yet implemented
                    prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                    exc_cause <= EXC_ILLEGAL;  epc <= pc;  state <= S_IDLE;
                end
                endcase

            // ------------------------------------------------ size check, 2 clocks
            S_CHK1: begin
                mk_r      <= cm * ck;
                kn_r      <= ck * cn;
                mn_r      <= cm * cn;
                dims_ok_r <= dim_ok(cm) && dim_ok(cn) && dim_ok(ck);
                dims_vok_r <= dim_ok(cm) && dim_ok(cn);
                state     <= S_CHK2;
            end
            S_CHK2:
                if (is_vec) begin                    // v2.5: M x N block, M*N/8 rows each
                    if (dims_vok_r && vx_end <= DEPTH && vy_end <= DEPTH && vd_end <= DEPTH) begin
                        vu_op      <= v_op;
                        vu_q15     <= v_q15;
                        vu_scalar  <= scalar;
                        vu_src_mem <= v_xm;  vu_src_row <= pab;
                        vu_y_mem   <= v_ym;  vu_y_row   <= pbb;
                        vu_dst_mem <= v_dm;  vu_dst_row <= pcb;
                        vu_rows    <= vrows[AB:0];
                        vu_start   <= 1'b1;
                        state      <= S_VWAIT;
                    end else begin
                        prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                        exc_cause <= EXC_SIZE;  epc <= pc;  state <= S_IDLE;
                    end
                end else if (dims_ok_r && a_end <= DEPTH && b_end <= DEPTH && c_end <= DEPTH) begin
                    state <= S_ISSUE;
                end else begin
                    prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                    exc_cause <= EXC_SIZE;  epc <= pc;  state <= S_IDLE;
                end

            // ------------------------------------------------ start the multiply
            S_ISSUE:
                if (!seq_busy) begin
                    p_start <= 1'b1;              // seen by the sequencer next clock
                    state   <= S_WAIT;
                end

            // ------------------------------------------------ wait for the last C row
            S_WAIT:
                if (seq_done) begin
                    prog_sat <= prog_sat | wb_sat;
                    if (pc == IDEPTH - 1) begin
                        prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                        exc_cause <= EXC_PC;  epc <= pc;  state <= S_IDLE;
                    end else begin
                        pc    <= pc + 8'd1;
                        state <= S_FETCH;
                    end
                end

            // ------------------------------------------------ wait for the last copied row
            S_VWAIT:
                if (vu_done) begin
                    if (is_vec) prog_sat <= prog_sat | vu_sat;
                    if (pc == IDEPTH - 1) begin
                        prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                        exc_cause <= EXC_PC;  epc <= pc;  state <= S_IDLE;
                    end else begin
                        pc    <= pc + 8'd1;
                        state <= S_FETCH;
                    end
                end

            default: state <= S_IDLE;
            endcase
        end
    end
endmodule
