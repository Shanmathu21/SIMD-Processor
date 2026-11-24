`timescale 1ns/1ps
// ============================================================================
// mm_tile_ctrl - matrix-multiply sequencer          (block "Sequencer")
//
//   C(MxN) = A(MxK) * B(KxN)          (ta = 0, A stored row-major MxK)
//   C(MxN) = (A^T)^T * B              (ta = 1, rs A stored as A^T, KxM)
//
// All matrices are row-major in BRAM, one BRAM row = N int16 values.
// M, N, K must be multiples of N (checked by mm_axil_regs).
//
// PRODUCER (Load): reads one A row (BRAM_A) and one B row (BRAM_B) per
//   clock and writes them into the LUTRAM slot (ping or pong) the array is
//   not using. N clocks fill one slot = one A tile + one B tile.
// CONSUMER (Execute): when a slot is full -> pe_fire (all PEs load in one
//   clock), then N MAC clocks with A->right, B->down. The next K step is
//   fired on the last MAC clock, so the array never waits for data.
//   After the last K step the N accumulator rows go to write-back.
//
// Loop order: tile row ti (outer), tile column tj, K step s (inner).
// Row pointers use additions only:
//   A tile = a_base + ti*a_di + s*a_ds, row stride a_sr
//   B tile = b_base + tj      + s*b_ds, row stride b_sr
//   C tile = c_base + ti*c_di + tj    , row stride c_sr
// ============================================================================
module mm_tile_ctrl #(
    parameter N     = 8,
    parameter DW    = 16,
    parameter DEPTH = 512,
    parameter SLOTS = 32
)(
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 aclk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_RESET aresetn" *)
    input  wire                      aclk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 aresetn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire                      aresetn,
    // ---------------- command (from mm_axil_regs)
    input  wire                      start,
    input  wire [7:0]                dim_m,
    input  wire [7:0]                dim_n,
    input  wire [7:0]                dim_k,
    input  wire [$clog2(DEPTH)-1:0]  a_base,
    input  wire [$clog2(DEPTH)-1:0]  b_base,
    input  wire [$clog2(DEPTH)-1:0]  c_base,
    input  wire                      ta,
    output reg                       busy,
    output reg                       done,       // 1-clock pulse
    // ---------------- BRAM_A read port (Matrix A BRAM, port B)
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_A CLK" *)
    (* X_INTERFACE_PARAMETER = "MASTER_TYPE OTHER,MEM_WIDTH 128,MEM_SIZE 8192,READ_LATENCY 1" *)
    output wire                      bram_a_clk,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_A RST" *)
    output wire                      bram_a_rst,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_A EN" *)
    output wire                      bram_a_en,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_A WE" *)
    output wire [0:0]                bram_a_we,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_A ADDR" *)
    output wire [$clog2(DEPTH)-1:0]  bram_a_addr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_A DIN" *)
    output wire [N*DW-1:0]           bram_a_wrdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_A DOUT" *)
    input  wire [N*DW-1:0]           bram_a_rddata,
    // ---------------- BRAM_B read port (Matrix B BRAM, port B)
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_B CLK" *)
    (* X_INTERFACE_PARAMETER = "MASTER_TYPE OTHER,MEM_WIDTH 128,MEM_SIZE 8192,READ_LATENCY 1" *)
    output wire                      bram_b_clk,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_B RST" *)
    output wire                      bram_b_rst,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_B EN" *)
    output wire                      bram_b_en,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_B WE" *)
    output wire [0:0]                bram_b_we,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_B ADDR" *)
    output wire [$clog2(DEPTH)-1:0]  bram_b_addr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_B DIN" *)
    output wire [N*DW-1:0]           bram_b_wrdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_B DOUT" *)
    input  wire [N*DW-1:0]           bram_b_rddata,
    // ---------------- to mm_lutram_buf
    output wire                      lut_wr_v,
    output wire [$clog2(N)-1:0]      lut_wr_row,
    output wire [$clog2(SLOTS)-1:0]  lut_wr_slot,
    output wire                      lut_wr_ta,
    output wire [N*DW-1:0]           lut_wr_a,
    output wire [N*DW-1:0]           lut_wr_b,
    output wire [$clog2(SLOTS)-1:0]  lut_rd_slot,
    // ---------------- to / from mm_pe_array
    output wire                      pe_fire,
    output wire                      pe_shift,
    output wire                      pe_mac_v,
    output wire                      pe_mac_first,
    output wire [$clog2(N)-1:0]      pe_rd_row,
    input  wire                      pe_busy,
    // ---------------- to mm_writeback
    output wire                      wb_v,
    output wire [$clog2(DEPTH)-1:0]  wb_addr
);
    localparam LB = $clog2(N);
    localparam SB = $clog2(SLOTS);
    localparam AB = $clog2(DEPTH);

    wire rst = ~aresetn;

    // ------------------------------------------------ latched command
    reg  [7:0]    ti_n, tj_n, kt_n;
    reg  [AB-1:0] a_di, a_ds, a_sr, b_ds, b_sr, c_di, c_sr, b0;
    reg           ta_r;

    // ------------------------------------------------ producer state
    reg           p_active;
    reg  [7:0]    p_ti, p_tj, p_s;
    reg  [LB-1:0] p_r;
    reg           p_slot;
    reg  [AB-1:0] a_ti, a_s, pa, b_tj, b_s, pb;
    reg  [AB-1:0] ra, rb;                       // BRAM read addresses
    reg           pt0_v, pt0_last, pt0_slot;    // address issued
    reg  [LB-1:0] pt0_row;
    reg           pt1_v, pt1_last, pt1_slot;    // BRAM data valid -> LUTRAM write
    reg  [LB-1:0] pt1_row;
    reg  [1:0]    slot_full;

    // ------------------------------------------------ consumer state
    localparam [2:0] CS_IDLE = 3'd0, CS_RUN = 3'd1, CS_FLUSH = 3'd2,
                     CS_READ = 3'd3, CS_FIN  = 3'd4;
    reg  [2:0]    cs;
    reg           c_slot;
    reg           regs_v;                       // Reg A/B hold a valid K step
    reg  [LB-1:0] rc;                           // MAC clock inside the step
    reg  [7:0]    cur_step, c_next;
    reg  [7:0]    c_ti, c_tj;
    reg  [AB-1:0] c_tib, c_tile, c_wp;
    reg  [LB-1:0] rr;                           // read-out row
    reg  [1:0]    fin_cnt;

    wire last_mac  = regs_v && (rc == N-1);
    wire tile_end  = last_mac && (cur_step == kt_n - 8'd1);
    wire can_fire  = (cs == CS_RUN) && slot_full[c_slot] && (!regs_v || (last_mac && !tile_end));

    // ------------------------------------------------ outputs
    assign bram_a_clk    = aclk;
    assign bram_a_rst    = 1'b0;
    assign bram_a_en     = busy;
    assign bram_a_we     = 1'b0;
    assign bram_a_addr   = ra;
    assign bram_a_wrdata = {N*DW{1'b0}};
    assign bram_b_clk    = aclk;
    assign bram_b_rst    = 1'b0;
    assign bram_b_en     = busy;
    assign bram_b_we     = 1'b0;
    assign bram_b_addr   = rb;
    assign bram_b_wrdata = {N*DW{1'b0}};

    assign lut_wr_v      = pt1_v;
    assign lut_wr_row    = pt1_row;
    assign lut_wr_slot   = {{(SB-1){1'b0}}, pt1_slot};
    assign lut_wr_ta     = ta_r;
    assign lut_wr_a      = bram_a_rddata;
    assign lut_wr_b      = bram_b_rddata;
    assign lut_rd_slot   = {{(SB-1){1'b0}}, c_slot};

    assign pe_fire       = can_fire;
    assign pe_shift      = regs_v && !last_mac;
    assign pe_mac_v      = regs_v;
    assign pe_mac_first  = regs_v && (rc == 0) && (cur_step == 8'd0);
    assign pe_rd_row     = rr;

    assign wb_v          = (cs == CS_READ);
    assign wb_addr       = c_wp;

    // ================================================================ FSM
    always @(posedge aclk) begin
        if (rst) begin
            busy <= 1'b0;  done <= 1'b0;
            p_active <= 1'b0;  pt0_v <= 1'b0;  pt1_v <= 1'b0;  slot_full <= 2'b00;
            cs <= CS_IDLE;  regs_v <= 1'b0;  c_slot <= 1'b0;  p_slot <= 1'b0;
            rc <= 0;  rr <= 0;  cur_step <= 8'd0;  c_next <= 8'd0;  fin_cnt <= 2'd0;
            ra <= {AB{1'b0}};  rb <= {AB{1'b0}};  ta_r <= 1'b0;
        end else begin
            done <= 1'b0;

            // BRAM latency: pt0 (address issued) -> pt1 (data valid, LUTRAM write)
            pt1_v <= pt0_v;  pt1_last <= pt0_last;  pt1_slot <= pt0_slot;  pt1_row <= pt0_row;
            pt0_v <= 1'b0;
            if (pt1_v && pt1_last) slot_full[pt1_slot] <= 1'b1;   // slot is ready
            if (can_fire)          slot_full[c_slot]   <= 1'b0;   // slot consumed

            if (start && !busy) begin
                // ---------------- latch command, compute strides
                busy <= 1'b1;
                ta_r <= ta;
                ti_n <= dim_m >> LB;   tj_n <= dim_n >> LB;   kt_n <= dim_k >> LB;
                if (ta) begin            // A^T stored KxM
                    a_di <= 1;  a_ds <= dim_m;  a_sr <= dim_m >> LB;
                end else begin           // A stored MxK
                    a_di <= dim_k;  a_ds <= 1;  a_sr <= dim_k >> LB;
                end
                b_ds <= dim_n;  b_sr <= dim_n >> LB;  b0 <= b_base;
                c_di <= dim_n;  c_sr <= dim_n >> LB;
                // ---------------- producer
                p_active <= 1'b1;
                p_ti <= 8'd0;  p_tj <= 8'd0;  p_s <= 8'd0;  p_r <= 0;  p_slot <= 1'b0;
                a_ti <= a_base;  a_s <= a_base;  pa <= a_base;
                b_tj <= b_base;  b_s <= b_base;  pb <= b_base;
                slot_full <= 2'b00;
                // ---------------- consumer
                cs <= CS_RUN;  c_slot <= 1'b0;  regs_v <= 1'b0;  rc <= 0;
                cur_step <= 8'd0;  c_next <= 8'd0;
                c_ti <= 8'd0;  c_tj <= 8'd0;
                c_tib <= c_base;  c_tile <= c_base;  c_wp <= c_base;  rr <= 0;
            end else begin
                // ======================= PRODUCER: BRAM -> LUTRAM
                // a slot is only started when it is empty
                if (p_active && (p_r != 0 || !slot_full[p_slot])) begin
                    ra <= pa;  rb <= pb;
                    pt0_v <= 1'b1;  pt0_row <= p_r;  pt0_slot <= p_slot;
                    pt0_last <= (p_r == N-1);
                    if (p_r != N-1) begin
                        p_r <= p_r + 1'b1;
                        pa  <= pa + a_sr;
                        pb  <= pb + b_sr;
                    end else begin
                        p_r    <= 0;
                        p_slot <= ~p_slot;
                        if (p_s != kt_n - 8'd1) begin                  // next K step
                            p_s <= p_s + 8'd1;
                            a_s <= a_s + a_ds;   pa <= a_s + a_ds;
                            b_s <= b_s + b_ds;   pb <= b_s + b_ds;
                        end else if (p_tj != tj_n - 8'd1) begin        // next tile column
                            p_s  <= 8'd0;  p_tj <= p_tj + 8'd1;
                            a_s  <= a_ti;  pa   <= a_ti;
                            b_tj <= b_tj + 1'b1;  b_s <= b_tj + 1'b1;  pb <= b_tj + 1'b1;
                        end else if (p_ti != ti_n - 8'd1) begin        // next tile row
                            p_s  <= 8'd0;  p_tj <= 8'd0;  p_ti <= p_ti + 8'd1;
                            a_ti <= a_ti + a_di;  a_s <= a_ti + a_di;  pa <= a_ti + a_di;
                            b_tj <= b0;  b_s <= b0;  pb <= b0;
                        end else begin
                            p_active <= 1'b0;                           // all loaded
                        end
                    end
                end

                // ======================= CONSUMER: fire / MAC / read-out
                case (cs)
                    CS_RUN: begin
                        if (can_fire) begin
                            regs_v   <= 1'b1;
                            rc       <= 0;
                            cur_step <= c_next;
                            c_next   <= c_next + 8'd1;
                            c_slot   <= ~c_slot;
                        end else if (regs_v) begin
                            if (!last_mac) rc <= rc + 1'b1;
                            else begin
                                regs_v <= 1'b0;
                                if (tile_end) begin
                                    cs     <= CS_FLUSH;
                                    c_next <= 8'd0;
                                end
                            end
                        end
                    end
                    CS_FLUSH: begin                         // last accumulate lands
                        if (!pe_busy) begin
                            cs   <= CS_READ;
                            rr   <= 0;
                            c_wp <= c_tile;
                        end
                    end
                    CS_READ: begin                          // one C row per clock
                        rr   <= rr + 1'b1;
                        c_wp <= c_wp + c_sr;
                        if (rr == N-1) begin
                            if (c_tj != tj_n - 8'd1) begin
                                c_tj   <= c_tj + 8'd1;
                                c_tile <= c_tile + 1'b1;
                                cs     <= CS_RUN;
                            end else if (c_ti != ti_n - 8'd1) begin
                                c_ti   <= c_ti + 8'd1;
                                c_tj   <= 8'd0;
                                c_tib  <= c_tib + c_di;
                                c_tile <= c_tib + c_di;
                                cs     <= CS_RUN;
                            end else begin
                                cs      <= CS_FIN;
                                fin_cnt <= 2'd0;
                            end
                        end
                    end
                    CS_FIN: begin                           // wait for last BRAM write
                        fin_cnt <= fin_cnt + 2'd1;
                        if (fin_cnt == 2'd2) begin
                            cs   <= CS_IDLE;
                            busy <= 1'b0;
                            done <= 1'b1;
                        end
                    end
                    default: ;
                endcase
            end
        end
    end
endmodule
