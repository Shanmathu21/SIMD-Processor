`timescale 1ns/1ps
// ============================================================================
// mm_prog_ctrl - program sequencer: PC, instruction memory, decoder, loops,
//                events, exceptions   (block "prog_ctrl", v2.2 / v2.4 / v2.5 / v2.7)
//
// The ARM writes a program into the instruction memory (AXI-Lite, offsets
// 0x400 + 4*i in ctrl_regs), then writes PROG_CTRL.RUN. This block then
// fetches, decodes and executes one instruction after the other: MMUL drives
// the existing sequencer / write_back exactly like a register-mode START,
// MOV (v2.4) and the vector instructions (v2.5) drive the vector_unit. END
// (or a fault) raises the interrupt once for the whole program.
// v2.4: RUN starts at PROG_ENTRY (ctrl_regs 0x68), so several programs can
//       stay in the instruction memory and be started one after the other.
// v2.5: SETS, VADD, VSUB, VMUL, VAXPY, run on PE row 0 as 8 vector lanes.
// v2.7: LOOP (hardware loops, 4 levels), WAIT (for a DMA load or an ARM
//       event), SIGNAL (interrupt without stopping) and the PP flag (operand
//       slots alternate between the two BRAM halves on every loop pass), so
//       one RUN can process a stream of blocks while the DMA fills the other
//       half.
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
//   4  MOV     RD <- RS1, RS2 slots (RS2 * 8 rows)   (v2.4)
//              any memory to any other (A, B, C; source != destination)
//              FLAGS bit3 PP (v2.7), bits 2:0 must be 0
//   5  VADD    RD = RS1 + RS2        element-wise on an M x N block    (v2.5)
//   6  VSUB    RD = RS1 - RS2        (M, N from CFG, M*N/8 rows; v2.9:
//                                     only M*N must be a multiple of 8),
//   7  VMUL    RD = RS1 * RS2        run on PE row 0 as 8 vector lanes
//   8  VAXPY   RD = s * RS1 + RS2    FLAGS bit0 Q15 (VMUL, VAXPY only),
//              bit3 PP (v2.7), bits 2:1 must be 0
//              RS1 and RS2 in different memories; RD may be either of them
//  10  MMUL    C[RD] = A[RS1] * B[RS2]   sizes from CFG
//              FLAGS bit0 Q15 (round, >>15)  bit1 TA (A stored as A^T)
//                    bit2 ACC (reserved, must be 0)  bit3 PP (v2.7)
//  12  LOOP    repeat the instructions after LOOP up to and including
//              address RS1, RD times (1..255)                     (v2.7)
//              FLAGS bits 2:0 = ping/pong memories of this loop (A, B, C),
//              bit3 and RS2 must be 0. Loops nest 4 deep; an inner loop must
//              end at or before the end of the loop around it.
//  13  WAIT    wait until event RD (0..7) has a count > 0, then take one (v2.7)
//              events 0-5: set by the ARM (EVENT register)
//              event 6: stream_loader_a finished a DMA transfer (TLAST)
//              event 7: stream_loader_b finished a DMA transfer
//              {RS1, RS2} = timeout in units of 1024 clocks, 0 = wait forever
//  14  SIGNAL  set SIG_FLAGS bit RD (0..7), count SIG_COUNT, raise the
//              interrupt and continue                              (v2.7)
//   9  VSHIFT  RD = RS1 shifted by k = RS2 values (0..255), M x N block   (v2.8)
//              (M*N/8 rows written, M*N/8 + 1 read when k mod 8 != 0):
//              row i of RD = values 8i+k .. 8i+k+7 of RS1 read as one vector.
//              RD and RS1 in different memories (as MOV); FLAGS bit3 PP.
//  11, 15: reserved for MTRANS -> illegal-instruction fault for now
//
// PP (ping/pong): inside a loop, on every second pass (2nd, 4th, ...) an
//   operand of an instruction with PP set is moved to the other half of its
//   BRAM (slot XOR 32 = row XOR 256) if its memory is in the ping/pong mask
//   of the innermost loop. Outside a loop PP has no effect. PP works on
//   MMUL, MOV and the vector instructions.
//
// Events are 4-bit counters (saturating at 15), so two DMA transfers that
// finish before a WAIT are both counted. They are not cleared by RUN; the
// ARM clears them through the EVENT register before a stream starts.
//
// ---------------------------------------------------------------- exceptions
//   A fault stops the program, sets PROG_STATUS.FAULT, EXC_CAUSE, EXC_PC
//   (address of the faulting instruction) and raises the interrupt.
//   1 ILLEGAL   TRAP or opcode not implemented
//   2 OPERAND   wrong memory in an operand, or reserved FLAGS bits set,
//               MOV with source = destination memory or the scalar memory,
//               vector op with both sources in one memory (v2.5),
//               LOOP end not after the LOOP / outside the memory, event > 7
//   3 SIZE      CFG size not a multiple of N / zero (vector ops, VSHIFT: M*N
//               not a nonzero multiple of N, v2.9), or a matrix does not
//               fit in its BRAM from the given slot; MOV of 0 slots or
//               past the end of a memory; LOOP count 0
//   4 PC        ran past the last instruction without END, or PROG_ENTRY
//               beyond the memory
//   5 ABORT     PROG_CTRL.ABORT written (taken after the current instruction,
//               or at once during a WAIT)
//   6 LOOP      a fifth nested LOOP, or an inner loop ending after its outer loop
//   7 TIMEOUT   WAIT timed out
//
// ---------------------------------------------------------------- timing
//   FETCH -> DECODE -> (CFG, SETS, WAIT, SIGNAL: NEXT) | (LOOP: FETCH)
//                    | (MMUL: CHK1 -> CHK2 -> ISSUE -> WAIT -> NEXT)
//                    | (MOV: VWAIT -> NEXT)
//                    | (VADD..VAXPY, VSHIFT: CHK1 -> CHK2 -> VWAIT -> NEXT)
//   NEXT goes back to the loop start, leaves a finished loop, or steps the
//   PC. 7 clocks of overhead per MMUL; the size check is pipelined over two
//   clocks like in ctrl_regs so the 125 MHz timing is kept.
//   MOV of n rows: n + 4 clocks in the vector_unit + 4 clocks here.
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
    output reg                       prog_sat,   // any MMUL / vector op saturated
    output wire [7:0]                prog_pc,
    output wire [7:0]                exc_pc,
    output reg  [3:0]                exc_cause,
    output reg                       prog_irq,   // 1-clock pulse: END, fault or SIGNAL
    // ---------------- to / from vector_unit (v2.4, v2.5)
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
    output reg  [2:0]                vu_shift,   // v2.8 VSHIFT lane shift (MOV engine)
    input  wire                      vu_sat,
    input  wire                      vu_busy,
    input  wire                      vu_done,
    // ---------------- v2.7: events, signals, loops (from / to ctrl_regs, loaders)
    input  wire [7:0]                ev_inc,      // EVENT write bits 7:0 (1-clock pulses)
    input  wire [7:0]                ev_clr,      // EVENT write bits 15:8 (1-clock pulses)
    input  wire                      load_a_done, // stream_loader_a: DMA transfer finished
    input  wire                      load_b_done, // stream_loader_b: DMA transfer finished
    input  wire [7:0]                sig_clr,     // SIG_FLAGS write-1-to-clear
    output wire [31:0]               ev_count,    // 8 x 4-bit event counters
    output reg  [7:0]                sig_flags,
    output reg  [15:0]               sig_count,   // SIGNALs since RUN
    output wire                      prog_waiting,
    output wire [2:0]                loop_depth
);
    localparam LB  = $clog2(N);
    localparam AB  = $clog2(DEPTH);
    localparam IAW = (IDEPTH > 1) ? $clog2(IDEPTH) : 1;
    wire rst = ~aresetn;

    // ---------------------------------------------------------- ISA constants
    localparam [3:0] OP_TRAP = 4'd0, OP_END = 4'd1, OP_CFG = 4'd2, OP_SETS = 4'd3, OP_MOV = 4'd4,
                     OP_VADD = 4'd5, OP_VSUB = 4'd6, OP_VMUL = 4'd7, OP_VAXPY = 4'd8,
                     OP_VSHIFT = 4'd9, OP_MMUL = 4'd10,
                     OP_LOOP = 4'd12, OP_WAIT = 4'd13, OP_SIGNAL = 4'd14;
    localparam [1:0] MEM_A = 2'd0, MEM_B = 2'd1, MEM_C = 2'd2, MEM_S = 2'd3;
    localparam       NSLOT = DEPTH / N;           // slots per memory (64)
    localparam [5:0] HSLOT = NSLOT / 2;           // slot offset of the upper half (32)
    localparam [3:0] EXC_NONE = 4'd0, EXC_ILLEGAL = 4'd1, EXC_OPERAND = 4'd2,
                     EXC_SIZE = 4'd3, EXC_PC = 4'd4, EXC_ABORT = 4'd5,
                     EXC_LOOP = 4'd6, EXC_TIMEOUT = 4'd7;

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
    localparam [3:0] S_IDLE = 4'd0, S_FETCH = 4'd1, S_DECODE = 4'd2, S_CHK1 = 4'd3,
                     S_CHK2 = 4'd4, S_ISSUE = 4'd5, S_WAIT = 4'd6, S_VWAIT = 4'd7,
                     S_NEXT = 4'd8, S_EVWAIT = 4'd9;
    reg  [3:0]    state;
    reg  [7:0]    pc, epc;
    reg  [31:0]   ir;
    reg  [7:0]    cm, cn, ck;                 // sizes set by CFG
    reg  [AB-1:0] pab, pbb, pcb;              // base rows of the MMUL / vector op
    reg           p_ta, p_qs, p_start, abort_req;
    reg  [15:0]   mk_r, kn_r, mn_r;
    reg           dims_ok_r, dims_vok_r;
    reg  [25:0]   tmo_cnt;                    // WAIT timeout, counts clocks down
    reg           tmo_on;
    // v2.5 vector instructions
    reg  [15:0]   scalar;                     // set by SETS
    reg           is_vec;                     // current instruction is VADD..VAXPY
    reg  [2:0]    v_op;
    reg           v_q15;
    reg  [1:0]    v_xm, v_ym, v_dm;
    // v2.8 VSHIFT
    reg           is_shf;                     // current instruction is VSHIFT
    reg  [2:0]    v_sh;                       // lane shift (k mod 8)
    reg  [AB+1:0] sh_src;                     // first source row incl. k / 8, wide for the check

    wire [31:0]   imem_pc = imem[pc[IAW-1:0]];

    wire [3:0]    opc = ir[31:28];
    wire [3:0]    flg = ir[27:24];
    wire [7:0]    rd  = ir[23:16];
    wire [7:0]    rs1 = ir[15:8];
    wire [7:0]    rs2 = ir[7:0];

    // ---------------------------------------------------------- loop stack (4 levels)
    reg  [7:0]    ls_start [0:3];
    reg  [7:0]    ls_end   [0:3];
    reg  [7:0]    ls_cnt   [0:3];             // passes still to run, including this one
    reg  [2:0]    ls_mask  [0:3];             // ping/pong memories {C, B, A}
    reg  [3:0]    ls_odd;                     // this pass is the 2nd, 4th, ...
    reg  [2:0]    sp;                         // 0 = no loop, 1..4 = depth
    wire [1:0]    top     = sp[1:0] - 2'd1;   // innermost loop (valid when sp != 0)
    wire          in_loop = (sp != 3'd0);

    // ---------------------------------------------------------- ping/pong operands
    // v2.8 timing: the flips are decided in S_FETCH from the instruction being
    // fetched (imem_pc) and registered with ir. The loop state cannot change
    // between FETCH and DECODE, so the result is the same as deciding in DECODE,
    // but the loop-stack lookup is no longer in front of the size checks.
    wire [3:0]    pp_mask = in_loop ? {1'b0, ls_mask[top]} : 4'b0000;
    wire          pp_on_f = imem_pc[27] && in_loop && ls_odd[top];
    reg           flip_rd, flip_rs1, flip_rs2;
    always @(posedge aclk) begin
        if (rst) begin
            flip_rd <= 1'b0;  flip_rs1 <= 1'b0;  flip_rs2 <= 1'b0;
        end else if (state == S_FETCH) begin
            flip_rd  <= pp_on_f && pp_mask[imem_pc[23:22]];
            flip_rs1 <= pp_on_f && pp_mask[imem_pc[15:14]];
            flip_rs2 <= pp_on_f && pp_mask[imem_pc[7:6]];
        end
    end
    wire [5:0]    s_rd  = rd[5:0]  ^ (flip_rd  ? HSLOT : 6'd0);   // effective slots
    wire [5:0]    s_rs1 = rs1[5:0] ^ (flip_rs1 ? HSLOT : 6'd0);
    wire [5:0]    s_rs2 = rs2[5:0] ^ (flip_rs2 ? HSLOT : 6'd0);

    function dim_ok;
        input [7:0] d;
        begin
            dim_ok = (d != 8'd0) && (d[LB-1:0] == 0);
        end
    endfunction

    // v2.9: vector ops and VSHIFT need only M*N to fill whole rows (M*N a nonzero
    // multiple of N), so 8x1, 1x8, 4x2, 12x8 ... are accepted. (M*N) mod N only
    // depends on M mod N and N mod N: a 3-bit product, no full multiply here.
    wire [LB-1:0] vmn_lo  = cm[LB-1:0] * cn[LB-1:0];
    wire          vdim_ok = (cm != 8'd0) && (cn != 8'd0) && (vmn_lo == {LB{1'b0}});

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
    wire mmul_operands_ok = (flg[2] == 1'b0) &&
                            (rd[7:6]  == MEM_C) && (rs1[7:6] == MEM_A) && (rs2[7:6] == MEM_B);

    // operand / size checks for MOV: RD = {dst mem, slot}, RS1 = {src mem, slot}, RS2 = slots
    wire [8:0] mov_src_end = {3'b000, s_rs1} + {1'b0, rs2};
    wire [8:0] mov_dst_end = {3'b000, s_rd}  + {1'b0, rs2};
    wire mov_operands_ok = (flg[2:0] == 3'd0) && (rd[7:6] != MEM_S) && (rs1[7:6] != MEM_S) &&
                           (rd[7:6] != rs1[7:6]);
    wire mov_size_ok     = (rs2 != 8'd0) && (mov_src_end <= NSLOT) && (mov_dst_end <= NSLOT);

    // operand checks for VADD..VAXPY (v2.5): RD = dst, RS1 = x, RS2 = y; bit3 = PP (v2.7)
    wire vq15_ok   = (opc == OP_VMUL) || (opc == OP_VAXPY);       // Q15 flag allowed
    wire vec_operands_ok = (flg[2:1] == 2'b00) && (vq15_ok || !flg[0]) &&
                           (rd[7:6] != MEM_S) && (rs1[7:6] != MEM_S) && (rs2[7:6] != MEM_S) &&
                           (rs1[7:6] != rs2[7:6]);
    wire [17:0] vx_end = {{(18-AB){1'b0}}, pab} + (mn_r >> LB);
    wire [17:0] vy_end = {{(18-AB){1'b0}}, pbb} + (mn_r >> LB);
    wire [17:0] vd_end = {{(18-AB){1'b0}}, pcb} + (mn_r >> LB);
    wire [15:0] vrows  = mn_r >> LB;                          // rows of the M x N block

    // VSHIFT (v2.8): RD = dst, RS1 = src, RS2 = shift k in values; FLAGS bit3 = PP.
    // Source and destination in different memories (as MOV), not the scalar memory.
    wire shf_operands_ok = (flg[2:0] == 3'd0) && (rd[7:6] != MEM_S) && (rs1[7:6] != MEM_S) &&
                           (rd[7:6] != rs1[7:6]);
    wire [17:0] vs_end = {{(16-AB){1'b0}}, sh_src} + (mn_r >> LB) + ((v_sh != 3'd0) ? 18'd1 : 18'd0);

    // LOOP checks: RD = count, RS1 = last instruction of the body, FLAGS[2:0] = ping/pong mask
    wire loop_operands_ok = (flg[3] == 1'b0) && (rs2 == 8'd0) && (rs1 > pc) && (rs1 < IDEPTH);
    wire loop_nest_ok     = (sp != 3'd4) && (!in_loop || rs1 <= ls_end[top]);

    // ---------------------------------------------------------- events (8 x 4-bit counters)
    wire [2:0]    ev_n     = rd[2:0];
    wire [3:0]    ev_sel   = ev_count[{ev_n, 2'b00} +: 4];
    wire          ev_avail = (ev_sel != 4'd0);
    wire          wait_ok  = (flg == 4'd0) && (rd[7:3] == 5'd0);
    // WAIT takes one count of event ev_n in this clock
    wire          ev_take  = (state == S_DECODE && opc == OP_WAIT && wait_ok && ev_avail) ||
                             (state == S_EVWAIT && !abort_req && ev_avail);
    wire [7:0]    ev_hw    = {load_b_done, load_a_done, 6'd0};

    genvar ge;
    generate
        for (ge = 0; ge < 8; ge = ge + 1) begin : g_ev
            reg  [3:0] cnt;
            wire inc = ev_inc[ge] | ev_hw[ge];
            wire dec = ev_take && (ev_n == ge);
            always @(posedge aclk) begin
                if (rst || ev_clr[ge])          cnt <= 4'd0;
                else if (inc && !dec)           cnt <= (cnt == 4'd15) ? 4'd15 : cnt + 4'd1;
                else if (dec && !inc)           cnt <= cnt - 4'd1;
            end
            assign ev_count[4*ge +: 4] = cnt;
        end
    endgenerate

    // ---------------------------------------------------------- outputs
    assign start        = prog_running ? p_start : r_start;
    assign dim_m        = prog_running ? cm      : r_dim_m;
    assign dim_n        = prog_running ? cn      : r_dim_n;
    assign dim_k        = prog_running ? ck      : r_dim_k;
    assign a_base       = prog_running ? pab     : r_a_base;
    assign b_base       = prog_running ? pbb     : r_b_base;
    assign c_base       = prog_running ? pcb     : r_c_base;
    assign ta           = prog_running ? p_ta    : r_ta;
    assign qshift       = prog_running ? p_qs    : r_qshift;
    assign busy         = seq_busy | prog_running | vu_busy;
    assign reg_done     = seq_done & ~prog_running;
    assign prog_pc      = pc;
    assign exc_pc       = epc;
    assign prog_waiting = (state == S_EVWAIT);
    assign loop_depth   = sp;

    // ---------------------------------------------------------- FSM
    integer li;
    always @(posedge aclk) begin
        if (rst) begin
            state <= S_IDLE;  pc <= 8'd0;  epc <= 8'd0;  ir <= 32'd0;
            cm <= 8'd8;  cn <= 8'd8;  ck <= 8'd8;
            pab <= {AB{1'b0}};  pbb <= {AB{1'b0}};  pcb <= {AB{1'b0}};
            p_ta <= 1'b0;  p_qs <= 1'b1;  p_start <= 1'b0;  abort_req <= 1'b0;
            mk_r <= 16'd0;  kn_r <= 16'd0;  mn_r <= 16'd0;  dims_ok_r <= 1'b0;  dims_vok_r <= 1'b0;
            prog_running <= 1'b0;  prog_done <= 1'b0;  prog_fault <= 1'b0;  prog_sat <= 1'b0;
            exc_cause <= EXC_NONE;  prog_irq <= 1'b0;
            vu_start <= 1'b0;  vu_src_mem <= MEM_C;  vu_dst_mem <= MEM_B;
            vu_src_row <= {AB{1'b0}};  vu_dst_row <= {AB{1'b0}};  vu_rows <= {(AB+1){1'b0}};
            vu_op <= 3'd0;  vu_q15 <= 1'b0;  vu_scalar <= 16'd0;  vu_y_mem <= MEM_B;  vu_y_row <= {AB{1'b0}};
            scalar <= 16'd0;  is_vec <= 1'b0;  v_op <= 3'd1;  v_q15 <= 1'b0;
            is_shf <= 1'b0;  v_sh <= 3'd0;  sh_src <= {(AB+2){1'b0}};  vu_shift <= 3'd0;
            v_xm <= MEM_A;  v_ym <= MEM_B;  v_dm <= MEM_C;
            sp <= 3'd0;  ls_odd <= 4'd0;
            for (li = 0; li < 4; li = li + 1) begin
                ls_start[li] <= 8'd0;  ls_end[li] <= 8'd0;  ls_cnt[li] <= 8'd0;  ls_mask[li] <= 3'd0;
            end
            sig_flags <= 8'd0;  sig_count <= 16'd0;
            tmo_cnt <= 26'd0;  tmo_on <= 1'b0;
        end else begin
            p_start   <= 1'b0;
            prog_irq  <= 1'b0;
            vu_start  <= 1'b0;
            sig_flags <= sig_flags & ~sig_clr;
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
                    sp           <= 3'd0;
                    ls_odd       <= 4'd0;
                    sig_flags    <= 8'd0;
                    sig_count    <= 16'd0;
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
                        state <= S_NEXT;
                    end
                OP_SETS:                             // v2.5: scalar for VAXPY
                    if (flg != 4'd0) begin
                        prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                        exc_cause <= EXC_OPERAND;  epc <= pc;  state <= S_IDLE;
                    end else begin
                        scalar <= {rs1, rs2};
                        state  <= S_NEXT;
                    end
                OP_VADD, OP_VSUB, OP_VMUL, OP_VAXPY: // v2.5: lanes on PE row 0
                    if (!vec_operands_ok) begin
                        prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                        exc_cause <= EXC_OPERAND;  epc <= pc;  state <= S_IDLE;
                    end else begin
                        is_vec <= 1'b1;
                        is_shf <= 1'b0;
                        v_op   <= (opc == OP_VADD) ? 3'd1 : (opc == OP_VSUB) ? 3'd2 :
                                  (opc == OP_VMUL) ? 3'd3 : 3'd4;
                        v_q15  <= flg[0];
                        v_xm   <= rs1[7:6];  v_ym <= rs2[7:6];  v_dm <= rd[7:6];
                        pab    <= slot_row(s_rs1);      // x  (PP applied, v2.7)
                        pbb    <= slot_row(s_rs2);      // y
                        pcb    <= slot_row(s_rd);       // destination
                        state  <= S_CHK1;
                    end
                OP_MMUL:
                    if (!mmul_operands_ok) begin
                        prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                        exc_cause <= EXC_OPERAND;  epc <= pc;  state <= S_IDLE;
                    end else begin
                        is_vec <= 1'b0;
                        is_shf <= 1'b0;
                        p_qs  <= flg[0];
                        p_ta  <= flg[1];
                        pab   <= slot_row(s_rs1);
                        pbb   <= slot_row(s_rs2);
                        pcb   <= slot_row(s_rd);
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
                        vu_src_row <= slot_row(s_rs1);
                        vu_dst_mem <= rd[7:6];
                        vu_dst_row <= slot_row(s_rd);
                        vu_rows    <= rs2 << LB;      // slots -> rows (at most DEPTH)
                        vu_op      <= 3'd0;           // MOV
                        vu_shift   <= 3'd0;
                        is_vec     <= 1'b0;
                        is_shf     <= 1'b0;
                        vu_start   <= 1'b1;           // seen by the vector_unit next clock
                        state      <= S_VWAIT;
                    end
                OP_VSHIFT:                           // v2.8: shifted row copy (MOV engine)
                    if (!shf_operands_ok) begin
                        prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                        exc_cause <= EXC_OPERAND;  epc <= pc;  state <= S_IDLE;
                    end else begin
                        is_vec <= 1'b0;
                        is_shf <= 1'b1;
                        v_xm   <= rs1[7:6];  v_dm <= rd[7:6];
                        v_sh   <= rs2[2:0];
                        sh_src <= slot_row(s_rs1) + {{(AB-3){1'b0}}, rs2[7:3]};
                        pcb    <= slot_row(s_rd);
                        state  <= S_CHK1;
                    end
                OP_LOOP:                             // v2.7: push a loop
                    if (!loop_operands_ok) begin
                        prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                        exc_cause <= EXC_OPERAND;  epc <= pc;  state <= S_IDLE;
                    end else if (rd == 8'd0) begin
                        prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                        exc_cause <= EXC_SIZE;  epc <= pc;  state <= S_IDLE;
                    end else if (!loop_nest_ok) begin
                        prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                        exc_cause <= EXC_LOOP;  epc <= pc;  state <= S_IDLE;
                    end else begin
                        ls_start[sp[1:0]] <= pc + 8'd1;
                        ls_end[sp[1:0]]   <= rs1;
                        ls_cnt[sp[1:0]]   <= rd;
                        ls_mask[sp[1:0]]  <= flg[2:0];
                        ls_odd[sp[1:0]]   <= 1'b0;
                        sp                <= sp + 3'd1;
                        pc                <= pc + 8'd1;  // the body follows (rs1 > pc)
                        state             <= S_FETCH;
                    end
                OP_WAIT:                             // v2.7: wait for an event
                    if (!wait_ok) begin
                        prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                        exc_cause <= EXC_OPERAND;  epc <= pc;  state <= S_IDLE;
                    end else if (ev_avail) begin
                        state <= S_NEXT;             // count taken by ev_take
                    end else begin
                        tmo_on  <= ({rs1, rs2} != 16'd0);
                        tmo_cnt <= {rs1, rs2, 10'h3FF};
                        state   <= S_EVWAIT;
                    end
                OP_SIGNAL:                           // v2.7: interrupt, keep running
                    if (flg != 4'd0 || rd[7:3] != 5'd0) begin
                        prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                        exc_cause <= EXC_OPERAND;  epc <= pc;  state <= S_IDLE;
                    end else begin
                        sig_flags <= (sig_flags & ~sig_clr) | (8'd1 << rd[2:0]);
                        sig_count <= sig_count + 16'd1;
                        prog_irq  <= 1'b1;
                        state     <= S_NEXT;
                    end
                default: begin                       // TRAP and not yet implemented
                    prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                    exc_cause <= EXC_ILLEGAL;  epc <= pc;  state <= S_IDLE;
                end
                endcase

            // ------------------------------------------------ size check, 2 clocks
            S_CHK1: begin
                mk_r       <= cm * ck;
                kn_r       <= ck * cn;
                mn_r       <= cm * cn;
                dims_ok_r  <= dim_ok(cm) && dim_ok(cn) && dim_ok(ck);
                dims_vok_r <= vdim_ok;               // v2.9: M*N whole rows
                state      <= S_CHK2;
            end
            S_CHK2:
                if (is_shf) begin                    // v2.8: M x N block, M*N/8 rows written
                    if (dims_vok_r && vs_end <= DEPTH && vd_end <= DEPTH) begin
                        vu_op      <= 3'd0;          // MOV engine with a lane shift
                        vu_shift   <= v_sh;
                        vu_src_mem <= v_xm;  vu_src_row <= sh_src[AB-1:0];
                        vu_dst_mem <= v_dm;  vu_dst_row <= pcb;
                        vu_rows    <= vrows[AB:0];
                        vu_start   <= 1'b1;
                        state      <= S_VWAIT;
                    end else begin
                        prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                        exc_cause <= EXC_SIZE;  epc <= pc;  state <= S_IDLE;
                    end
                end else if (is_vec) begin                   // v2.5: M x N block, M*N/8 rows each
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
                    state    <= S_NEXT;
                end

            // ------------------------------------------------ wait for the last copied / computed row
            S_VWAIT:
                if (vu_done) begin
                    if (is_vec) prog_sat <= prog_sat | vu_sat;
                    state <= S_NEXT;
                end

            // ------------------------------------------------ v2.7: wait for an event
            S_EVWAIT:
                if (abort_req) begin
                    prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                    exc_cause <= EXC_ABORT;  epc <= pc;  state <= S_IDLE;
                end else if (ev_avail) begin
                    state <= S_NEXT;              // count taken by ev_take
                end else if (tmo_on && tmo_cnt == 26'd0) begin
                    prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                    exc_cause <= EXC_TIMEOUT;  epc <= pc;  state <= S_IDLE;
                end else if (tmo_on) begin
                    tmo_cnt <= tmo_cnt - 26'd1;
                end

            // ------------------------------------------------ next instruction
            // end of the innermost loop body: go back or leave the loop (and check
            // the loop around it at the same address); otherwise PC + 1
            S_NEXT:
                if (in_loop && pc == ls_end[top]) begin
                    if (ls_cnt[top] != 8'd1) begin
                        ls_cnt[top] <= ls_cnt[top] - 8'd1;
                        ls_odd[top] <= ~ls_odd[top];
                        pc          <= ls_start[top];
                        state       <= S_FETCH;
                    end else begin
                        sp <= sp - 3'd1;          // stay in S_NEXT for the outer loop
                    end
                end else if (pc == IDEPTH - 1) begin
                    prog_running <= 1'b0;  prog_fault <= 1'b1;  prog_irq <= 1'b1;
                    exc_cause <= EXC_PC;  epc <= pc;  state <= S_IDLE;
                end else begin
                    pc    <= pc + 8'd1;
                    state <= S_FETCH;
                end

            default: state <= S_IDLE;
            endcase
        end
    end
endmodule
