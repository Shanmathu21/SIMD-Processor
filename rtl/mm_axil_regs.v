`timescale 1ns/1ps
// ============================================================================
// mm_axil_regs - AXI-Lite control/status registers  (block "AXI-Lite regs")
//
// All commands come from software (Vitis) through these registers.
//
//  Offset  Name          Access  Meaning
//  0x00    CTRL          W       bit0 START matrix multiply (self clearing)
//  0x04    STATUS        R       bit0 BUSY, bit1 DONE, bit2 SAT, bit3 ERR,
//                                bit4 UNLOAD_BUSY
//  0x08    IRQ_EN        RW      bit0 enable interrupt on DONE / ERR
//  0x0C    IRQ_STAT      RW1C    bit0 pending (write 1 to clear)
//  0x10    DIM_M         RW      rows of A and C        (multiple of 8)
//  0x14    DIM_N         RW      columns of B and C     (multiple of 8)
//  0x18    DIM_K         RW      columns of A / rows of B (multiple of 8)
//  0x1C    A_BASE        RW      first row of A in Matrix A BRAM
//  0x20    B_BASE        RW      first row of B in Matrix B BRAM
//  0x24    C_BASE        RW      first row of C in Matrix C BRAM
//  0x28    OPTIONS       RW      bit0 Q15 (round, >>15), bit1 TA (A stored as A^T)
//  0x2C    LOAD_B_ADDR   RW      first Matrix B row for the next DMA 1 stream (re-arms B loader)
//  0x30    LOAD_A_ADDR   RW      first Matrix A row for the next DMA 0 stream (re-arms A loader)
//  0x34    LOAD_A_COUNT  R       rows received by the A loader since LOAD_A_ADDR was written
//  0x38    UNLOAD_ADDR   RW      first Matrix C BRAM row to send to DDR
//  0x3C    UNLOAD_ROWS   RW      write = number of rows -> starts the C stream
//  0x40    CYCLES        R       clock cycles of the last multiply
//  0x44    INFO          R       {8'h4D, N, DEPTH[15:0]}
//  0x48    LOAD_B_COUNT  R       rows received by the B loader since LOAD_B_ADDR was written
//  0x4C    HWCFG         R       {CLK_MHZ[15:0], 8'd2 (version), 8'd9 (minor: v2.9)}
//                                (minor 0 = v2 / v2.2, 4 = MOV + PROG_ENTRY, 5 = vector lanes,
//                                 7 = loops / events, on top of the vector lanes, 8 = VSHIFT,
//                                 9 = vector ops on any M x N of whole rows)
//  ---- v2.2: program mode (see mm_prog_ctrl.v for the instruction set)
//  0x50    PROG_CTRL     W       bit0 RUN program from address 0, bit1 ABORT
//  0x54    PROG_STATUS   R       bit0 RUNNING, bit1 DONE, bit2 FAULT, bit3 SAT,
//                                bit4 WAITING (in a WAIT), bits 7:5 loop depth (v2.7)
//  0x58    PROG_PC       R       current program counter
//  0x5C    EXC_CAUSE     R       0 none, 1 illegal, 2 operand, 3 size, 4 PC, 5 abort,
//                                6 loop, 7 timeout (v2.7)
//  0x60    EXC_PC        R       address of the faulting instruction
//  0x64    IMEM_DEPTH    R       number of instruction words (0 on v2 = no program mode)
//  0x68    PROG_ENTRY    RW      first instruction executed by RUN (v2.4, reset 0)
//  0x6C    EVENT         RW      v2.7: W bits 7:0 add 1 to events 0-7, bits 15:8 clear them;
//                                R = 8 x 4-bit event counters (event i in bits 4i+3:4i);
//                                events 6 / 7 also count finished DMA loads into A / B
//  0x70    SIG_FLAGS     R/W1C   v2.7: bit n set by SIGNAL n
//  0x74    SIG_COUNT     R       v2.7: SIGNALs since RUN
//  0x400 + 4*i  IMEM[i]  RW      instruction memory (writes ignored while a program runs)
//
// v2: one DMA + one loader per matrix (A on HP0, B on HP2), so A and B load
// at the same time. LOAD_DEST is gone; each loader has its own address.
//
// START is refused (STATUS.ERR = 1, IRQ raised) if a dimension is 0, not a
// multiple of N, above 255, or a matrix does not fit in its BRAM.
// START and RUN are ignored while a multiply or a program is running (busy).
// The interrupt (IRQ_STAT bit0) is raised by a register-mode DONE / ERR and
// by a program END, fault or SIGNAL (v2.7); PROG_STATUS / SIG_FLAGS tell which.
// ============================================================================
(* use_dsp = "no" *)
module mm_axil_regs #(
    parameter N     = 8,
    parameter DEPTH = 512,
    parameter CLK_MHZ = 125,
    parameter IDEPTH = 64,
    parameter C_S_AXI_ADDR_WIDTH = 12
)(
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 aclk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF S_AXI, ASSOCIATED_RESET aresetn" *)
    input  wire                           aclk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 aresetn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire                           aresetn,
    // ---------------- AXI4-Lite slave
    input  wire [C_S_AXI_ADDR_WIDTH-1:0]  s_axi_awaddr,
    input  wire [2:0]                     s_axi_awprot,
    input  wire                           s_axi_awvalid,
    output reg                            s_axi_awready,
    input  wire [31:0]                    s_axi_wdata,
    input  wire [3:0]                     s_axi_wstrb,
    input  wire                           s_axi_wvalid,
    output reg                            s_axi_wready,
    output wire [1:0]                     s_axi_bresp,
    output reg                            s_axi_bvalid,
    input  wire                           s_axi_bready,
    input  wire [C_S_AXI_ADDR_WIDTH-1:0]  s_axi_araddr,
    input  wire [2:0]                     s_axi_arprot,
    input  wire                           s_axi_arvalid,
    output reg                            s_axi_arready,
    output reg  [31:0]                    s_axi_rdata,
    output wire [1:0]                     s_axi_rresp,
    output reg                            s_axi_rvalid,
    input  wire                           s_axi_rready,
    // ---------------- to mm_tile_ctrl / mm_writeback
    output reg                            start,
    output wire [7:0]                     dim_m,
    output wire [7:0]                     dim_n,
    output wire [7:0]                     dim_k,
    output wire [$clog2(DEPTH)-1:0]       a_base,
    output wire [$clog2(DEPTH)-1:0]       b_base,
    output wire [$clog2(DEPTH)-1:0]       c_base,
    output wire                           ta,
    output wire                           qshift,
    input  wire                           busy,
    input  wire                           done,
    input  wire                           sat,
    // ---------------- to / from stream_loader_a and stream_loader_b
    output reg                            load_a_arm,
    output wire [$clog2(DEPTH)-1:0]       load_a_addr,
    input  wire [15:0]                    rows_a,
    output reg                            load_b_arm,
    output wire [$clog2(DEPTH)-1:0]       load_b_addr,
    input  wire [15:0]                    rows_b,
    // ---------------- to / from mm_axis_unloader
    output reg                            unload_go,
    output wire [$clog2(DEPTH)-1:0]       unload_addr,
    output wire [15:0]                    unload_rows,
    input  wire                           unload_busy,
    // ---------------- to / from prog_ctrl (v2.2)
    output reg                            prog_run,
    output reg                            prog_abort,
    output wire [7:0]                     prog_entry,
    output reg  [7:0]                     ev_inc,       // v2.7, 1-clock pulses
    output reg  [7:0]                     ev_clr,
    output reg  [7:0]                     sig_clr,
    input  wire [31:0]                    ev_count,
    input  wire [7:0]                     sig_flags,
    input  wire [15:0]                    sig_count,
    input  wire                           prog_waiting,
    input  wire [2:0]                     loop_depth,
    output reg                            imem_we,
    output reg  [7:0]                     imem_waddr,
    output reg  [31:0]                    imem_wdata,
    output wire [7:0]                     imem_raddr,
    input  wire [31:0]                    imem_rdata,
    input  wire                           prog_running,
    input  wire                           prog_done,
    input  wire                           prog_fault,
    input  wire                           prog_sat,
    input  wire [7:0]                     prog_pc,
    input  wire [7:0]                     exc_pc,
    input  wire [3:0]                     exc_cause,
    input  wire                           prog_irq,
    // ---------------- interrupt to PS (IRQ_F2P)
    (* X_INTERFACE_INFO = "xilinx.com:signal:interrupt:1.0 irq INTERRUPT" *)
    (* X_INTERFACE_PARAMETER = "SENSITIVITY LEVEL_HIGH" *)
    output wire                           irq
);
    localparam LB = $clog2(N);
    localparam AB = $clog2(DEPTH);
    localparam [7:0]  INFO_N = N;
    localparam [15:0] INFO_D = DEPTH;
    localparam [15:0] CFG_MHZ = CLK_MHZ;
    wire rst = ~aresetn;

    // ---------------------------------------------------------- registers
    reg [31:0] r_m, r_n, r_k, r_abase, r_bbase, r_cbase, r_opt;
    reg [31:0] r_lbaddr, r_laddr, r_uaddr, r_urows, r_cycles;
    reg        r_done, r_err, irq_en, irq_pend;

    assign dim_m       = r_m[7:0];
    assign dim_n       = r_n[7:0];
    assign dim_k       = r_k[7:0];
    assign a_base      = r_abase[AB-1:0];
    assign b_base      = r_bbase[AB-1:0];
    assign c_base      = r_cbase[AB-1:0];
    assign qshift      = r_opt[0];
    assign ta          = r_opt[1];
    assign load_a_addr = r_laddr[AB-1:0];
    assign load_b_addr = r_lbaddr[AB-1:0];
    assign unload_addr = r_uaddr[AB-1:0];
    assign unload_rows = r_urows[15:0];
    reg  [7:0]  r_entry;
    assign prog_entry  = r_entry;
    assign irq         = irq_en & irq_pend;

    // ---------------------------------------------------------- config check
    function dim_ok;
        input [31:0] d;
        begin
            dim_ok = (d != 0) && (d <= 255) && (d[LB-1:0] == 0);
        end
    endfunction

    // Timing: the check is pipelined over 2 clocks (it was 18 logic levels
    // in one clock and failed 100 MHz). Stage 1 registers the products and
    // the per-dimension checks, stage 2 registers the address-range compares.
    // cfg_settle (below) holds off the next AXI write until both stages have
    // seen the newest register values, so START never uses a stale result.
    reg  [15:0] mk_r, kn_r, mn_r;
    reg         dims_ok_r, cfg_ok;
    reg  [1:0]  cfg_settle;

    always @(posedge aclk) begin
        // stage 1
        mk_r      <= r_m[7:0] * r_k[7:0];
        kn_r      <= r_k[7:0] * r_n[7:0];
        mn_r      <= r_m[7:0] * r_n[7:0];
        dims_ok_r <= dim_ok(r_m) && dim_ok(r_n) && dim_ok(r_k);
        // stage 2
        cfg_ok    <= dims_ok_r &&
                     ({1'b0, r_abase} + (mk_r >> LB) <= DEPTH) &&
                     ({1'b0, r_bbase} + (kn_r >> LB) <= DEPTH) &&
                     ({1'b0, r_cbase} + (mn_r >> LB) <= DEPTH);
    end

    // ---------------------------------------------------------- write channel
    assign s_axi_bresp = 2'b00;
    assign s_axi_rresp = 2'b00;
    wire        wr_hs = s_axi_awready & s_axi_awvalid;      // AW and W taken together
    wire [5:0]  wsel  = s_axi_awaddr[7:2];
    wire        wr_reg  = (s_axi_awaddr[11:8]  == 4'h0);      // 0x000-0x0FF registers
    wire        wr_imem = (s_axi_awaddr[11:10] == 2'b01);     // 0x400-0x7FF instructions

    always @(posedge aclk) begin
        if (rst) begin
            s_axi_awready <= 1'b0;  s_axi_wready <= 1'b0;  s_axi_bvalid <= 1'b0;
            start <= 1'b0;  load_a_arm <= 1'b0;  load_b_arm <= 1'b0;  unload_go <= 1'b0;
            prog_run <= 1'b0;  prog_abort <= 1'b0;
            imem_we <= 1'b0;  imem_waddr <= 8'd0;  imem_wdata <= 32'd0;
            ev_inc <= 8'd0;  ev_clr <= 8'd0;  sig_clr <= 8'd0;
            r_m <= 32'd8;  r_n <= 32'd8;  r_k <= 32'd8;
            r_abase <= 0;  r_bbase <= 0;  r_cbase <= 0;  r_opt <= 32'd1;
            r_lbaddr <= 0;  r_laddr <= 0;  r_uaddr <= 0;  r_urows <= 0;
            r_cycles <= 0;  r_done <= 1'b0;  r_err <= 1'b0;
            irq_en <= 1'b0;  irq_pend <= 1'b0;  cfg_settle <= 2'd3;
            r_entry <= 8'd0;
        end else begin
            start <= 1'b0;  load_a_arm <= 1'b0;  load_b_arm <= 1'b0;  unload_go <= 1'b0;
            prog_run <= 1'b0;  prog_abort <= 1'b0;  imem_we <= 1'b0;
            ev_inc <= 8'd0;  ev_clr <= 8'd0;  sig_clr <= 8'd0;

            // wait for the 2-stage config check to see the last write
            if (wr_hs)               cfg_settle <= 2'd3;
            else if (cfg_settle != 0) cfg_settle <= cfg_settle - 2'd1;

            if (!s_axi_awready && s_axi_awvalid && s_axi_wvalid && !s_axi_bvalid &&
                cfg_settle == 0) begin
                s_axi_awready <= 1'b1;  s_axi_wready <= 1'b1;
            end else begin
                s_axi_awready <= 1'b0;  s_axi_wready <= 1'b0;
            end

            if (wr_hs) begin
                s_axi_bvalid <= 1'b1;
                if (wr_imem) begin
                    // instruction word; ignored while a program runs or beyond IDEPTH
                    if (!prog_running && s_axi_awaddr[9:2] < IDEPTH) begin
                        imem_we    <= 1'b1;
                        imem_waddr <= s_axi_awaddr[9:2];
                        imem_wdata <= s_axi_wdata;
                    end
                end else if (wr_reg) case (wsel)
                    6'h00: if (s_axi_wdata[0] && !busy) begin       // START
                        if (cfg_ok) begin
                            start    <= 1'b1;
                            r_done   <= 1'b0;
                            r_err    <= 1'b0;
                            r_cycles <= 32'd0;
                        end else begin
                            r_err    <= 1'b1;
                            r_done   <= 1'b1;
                            irq_pend <= 1'b1;
                        end
                    end
                    6'h02: irq_en  <= s_axi_wdata[0];
                    6'h03: if (s_axi_wdata[0]) irq_pend <= 1'b0;
                    6'h04: r_m     <= s_axi_wdata;
                    6'h05: r_n     <= s_axi_wdata;
                    6'h06: r_k     <= s_axi_wdata;
                    6'h07: r_abase <= s_axi_wdata;
                    6'h08: r_bbase <= s_axi_wdata;
                    6'h09: r_cbase <= s_axi_wdata;
                    6'h0A: r_opt   <= s_axi_wdata;
                    6'h0B: begin r_lbaddr <= s_axi_wdata;  load_b_arm <= 1'b1; end
                    6'h0C: begin r_laddr  <= s_axi_wdata;  load_a_arm <= 1'b1; end
                    6'h0E: r_uaddr <= s_axi_wdata;
                    6'h0F: begin
                        r_urows <= s_axi_wdata;
                        if (!unload_busy) unload_go <= 1'b1;
                    end
                    6'h14: begin                                    // PROG_CTRL
                        if (s_axi_wdata[0] && !busy) begin
                            prog_run <= 1'b1;
                            r_cycles <= 32'd0;
                        end
                        if (s_axi_wdata[1]) prog_abort <= 1'b1;
                    end
                    6'h1A: r_entry <= s_axi_wdata[7:0];             // PROG_ENTRY
                    6'h1B: begin                                    // EVENT
                        ev_inc <= s_axi_wdata[7:0];
                        ev_clr <= s_axi_wdata[15:8];
                    end
                    6'h1C: sig_clr <= s_axi_wdata[7:0];             // SIG_FLAGS W1C
                    default: ;
                endcase
            end else if (s_axi_bvalid && s_axi_bready) begin
                s_axi_bvalid <= 1'b0;
            end

            // status from the datapath
            if (busy) r_cycles <= r_cycles + 32'd1;
            if (done) begin                       // register-mode multiply finished
                r_done   <= 1'b1;
                irq_pend <= 1'b1;
            end
            if (prog_irq) irq_pend <= 1'b1;       // program END or fault
        end
    end

    // ---------------------------------------------------------- read channel
    wire [5:0] rsel    = s_axi_araddr[7:2];
    wire       rd_reg  = (s_axi_araddr[11:8]  == 4'h0);
    wire       rd_imem = (s_axi_araddr[11:10] == 2'b01);
    localparam [31:0] IDEPTH_W = IDEPTH;
    assign imem_raddr = s_axi_araddr[9:2];

    always @(posedge aclk) begin
        if (rst) begin
            s_axi_arready <= 1'b0;  s_axi_rvalid <= 1'b0;  s_axi_rdata <= 32'd0;
        end else begin
            if (!s_axi_arready && s_axi_arvalid && !s_axi_rvalid) begin
                s_axi_arready <= 1'b1;
                s_axi_rvalid  <= 1'b1;
                if (rd_imem)
                    s_axi_rdata <= (s_axi_araddr[9:2] < IDEPTH) ? imem_rdata : 32'd0;
                else if (!rd_reg)
                    s_axi_rdata <= 32'd0;
                else case (rsel)
                    6'h01: s_axi_rdata <= {27'd0, unload_busy, r_err, sat, r_done, busy};
                    6'h02: s_axi_rdata <= {31'd0, irq_en};
                    6'h03: s_axi_rdata <= {31'd0, irq_pend};
                    6'h04: s_axi_rdata <= r_m;
                    6'h05: s_axi_rdata <= r_n;
                    6'h06: s_axi_rdata <= r_k;
                    6'h07: s_axi_rdata <= r_abase;
                    6'h08: s_axi_rdata <= r_bbase;
                    6'h09: s_axi_rdata <= r_cbase;
                    6'h0A: s_axi_rdata <= r_opt;
                    6'h0B: s_axi_rdata <= r_lbaddr;
                    6'h0C: s_axi_rdata <= r_laddr;
                    6'h0D: s_axi_rdata <= {16'd0, rows_a};
                    6'h0E: s_axi_rdata <= r_uaddr;
                    6'h0F: s_axi_rdata <= r_urows;
                    6'h10: s_axi_rdata <= r_cycles;
                    6'h11: s_axi_rdata <= {8'h4D, INFO_N, INFO_D};
                    6'h12: s_axi_rdata <= {16'd0, rows_b};
                    6'h13: s_axi_rdata <= {CFG_MHZ, 8'd2, 8'd9};       // v2.9 (vector sizes), v2.8 VSHIFT, v2.7 loops, v2.5 lanes
                    6'h15: s_axi_rdata <= {24'd0, loop_depth, prog_waiting, prog_sat, prog_fault,
                                           prog_done, prog_running};
                    6'h16: s_axi_rdata <= {24'd0, prog_pc};
                    6'h17: s_axi_rdata <= {28'd0, exc_cause};
                    6'h18: s_axi_rdata <= {24'd0, exc_pc};
                    6'h19: s_axi_rdata <= IDEPTH_W;
                    6'h1A: s_axi_rdata <= {24'd0, r_entry};
                    6'h1B: s_axi_rdata <= ev_count;
                    6'h1C: s_axi_rdata <= {24'd0, sig_flags};
                    6'h1D: s_axi_rdata <= {16'd0, sig_count};
                    default: s_axi_rdata <= 32'd0;
                endcase
            end else begin
                s_axi_arready <= 1'b0;
                if (s_axi_rvalid && s_axi_rready) s_axi_rvalid <= 1'b0;
            end
        end
    end
endmodule
