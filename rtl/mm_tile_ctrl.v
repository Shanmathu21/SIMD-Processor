`timescale 1ns/1ps
// ============================================================================
// mm_tile_ctrl - matrix-multiply sequencer, outer-product version
//                                                        (block "sequencer")
//
//   C(MxN) = A(MxK) * B(KxN)     ta = 0 : A stored row-major (M x K)
//                                ta = 1 : A stored as A^T     (K x M)
// All matrices row-major in BRAM, one BRAM row = N int16 values.
//
// ISSUE (one clock per k, no waiting):
//   for each output tile (ti, tj), for each K block s, for c = 0..N-1:
//     read BRAM A row  (ta=0: row ti*N+c of block s | ta=1: A^T row s*N+c)
//     read BRAM B row  s*N+c of tile column tj
//   The reads leave as a continuous stream; transpose_feed turns the A rows
//   into columns and lines everything up for the PE array.
//
// READ-OUT (overlapped): when the PE array pulses tile_ready, its shadow
//   registers hold the finished tile. The 8 rows go to write_back (one per
//   clock) while the array already computes the next tile.
//
// v2.4: while the sequencer is idle, the vector_unit (MOV) can use port B of
//   Matrix A and B for reads and writes (vu_*_en selects it); its read data
//   comes back on feed_a / feed_b, which transpose_feed ignores (feed_v = 0).
//
// Pointers use additions only:
//   A block = a_base + ti*a_di + s*a_ds, row step a_sr
//   B block = b_base + tj      + s*b_ds, row step b_sr
//   C tile  = c_base + ti*c_di + tj    , row step c_sr
// ============================================================================
module mm_tile_ctrl #(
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
    // ---------------- to mm_transpose_feed (aligned with the BRAM read data)
    output reg                       feed_v,
    output reg  [$clog2(N)-1:0]      feed_pos,
    output reg                       feed_first,
    output reg                       feed_last,
    output wire                      feed_ta,
    output wire [N*DW-1:0]           feed_a,
    output wire [N*DW-1:0]           feed_b,
    // ---------------- to / from mm_pe_array
    input  wire                      tile_ready,
    output wire [$clog2(N)-1:0]      pe_rd_row,
    // ---------------- to mm_writeback
    output wire                      wb_v,
    output wire [$clog2(DEPTH)-1:0]  wb_addr,
    // ---------------- v2.4: vector_unit shares port B of Matrix A and B
    // (only while the sequencer is idle; reads come back on feed_a / feed_b)
    input  wire                      vu_a_en,
    input  wire                      vu_a_we,
    input  wire [$clog2(DEPTH)-1:0]  vu_a_addr,
    input  wire [N*DW-1:0]           vu_a_wdata,
    input  wire                      vu_b_en,
    input  wire                      vu_b_we,
    input  wire [$clog2(DEPTH)-1:0]  vu_b_addr,
    input  wire [N*DW-1:0]           vu_b_wdata
);
    localparam LB = $clog2(N);
    localparam AB = $clog2(DEPTH);
    wire rst = ~aresetn;

    // ------------------------------------------------ latched command
    reg  [7:0]    ti_n, tj_n, kt_n;
    reg  [AB-1:0] a_di, a_ds, a_sr, b_ds, b_sr, c_di, c_sr, b0;
    reg           ta_r;

    // ------------------------------------------------ issue state
    reg           issuing;
    reg  [7:0]    p_ti, p_tj, p_s;
    reg  [LB-1:0] p_c;
    reg  [AB-1:0] a_ti, a_s, pa, b_tj, b_s, pb;
    reg  [AB-1:0] ra, rb;                         // BRAM read addresses
    reg           i_v, i_first, i_last;           // address issued this clock
    reg  [LB-1:0] i_pos;

    // ------------------------------------------------ read-out state
    reg           rd_active;
    reg  [LB-1:0] rr;
    reg  [7:0]    c_ti, c_tj;
    reg  [AB-1:0] c_tib, c_tile, c_wp;
    reg  [15:0]   tiles_left;
    reg  [2:0]    fin_cnt;
    reg           fin;

    // ------------------------------------------------ outputs
    // port B of Matrix A / B: sequencer reads, or the vector_unit (v2.4) when it
    // drives vu_*_en (never at the same time: prog_ctrl runs one instruction at a time)
    assign bram_a_clk    = aclk;                     assign bram_a_rst = 1'b0;
    assign bram_a_en     = busy | vu_a_en;           assign bram_a_we  = vu_a_we;
    assign bram_a_addr   = vu_a_en ? vu_a_addr : ra; assign bram_a_wrdata = vu_a_wdata;
    assign bram_b_clk    = aclk;                     assign bram_b_rst = 1'b0;
    assign bram_b_en     = busy | vu_b_en;           assign bram_b_we  = vu_b_we;
    assign bram_b_addr   = vu_b_en ? vu_b_addr : rb; assign bram_b_wrdata = vu_b_wdata;

    assign feed_ta   = ta_r;
    assign feed_a    = bram_a_rddata;
    assign feed_b    = bram_b_rddata;
    assign pe_rd_row = rr;
    assign wb_v      = rd_active;
    assign wb_addr   = c_wp;

    // next output tile (read-out order = issue order: ti outer, tj inner)
    wire          c_last_tj = (c_tj == tj_n - 8'd1);
    wire [AB-1:0] c_tile_nx = c_last_tj ? (c_tib + c_di) : (c_tile + 1'b1);
    wire          fin_row   = rd_active && (rr == N-1);

    // ================================================================ FSM
    always @(posedge aclk) begin
        if (rst) begin
            busy <= 1'b0;  done <= 1'b0;  issuing <= 1'b0;  ta_r <= 1'b0;
            i_v <= 1'b0;  i_first <= 1'b0;  i_last <= 1'b0;  i_pos <= 0;
            feed_v <= 1'b0;  feed_first <= 1'b0;  feed_last <= 1'b0;  feed_pos <= 0;
            rd_active <= 1'b0;  rr <= 0;  fin <= 1'b0;  fin_cnt <= 3'd0;
            ra <= {AB{1'b0}};  rb <= {AB{1'b0}};  c_wp <= {AB{1'b0}};
        end else begin
            done <= 1'b0;

            // BRAM latency 1: flags issued with the address -> data one clock later
            feed_v <= i_v;  feed_first <= i_first;  feed_last <= i_last;  feed_pos <= i_pos;
            i_v    <= 1'b0;  i_first <= 1'b0;  i_last <= 1'b0;

            if (start && !busy) begin
                // ---------------- latch command, compute strides
                busy <= 1'b1;   ta_r <= ta;
                ti_n <= dim_m >> LB;   tj_n <= dim_n >> LB;   kt_n <= dim_k >> LB;
                if (ta) begin            // A^T stored KxM
                    a_di <= 1;      a_ds <= dim_m;  a_sr <= dim_m >> LB;
                end else begin           // A stored MxK
                    a_di <= dim_k;  a_ds <= 1;      a_sr <= dim_k >> LB;
                end
                b_ds <= dim_n;  b_sr <= dim_n >> LB;  b0 <= b_base;
                c_di <= dim_n;  c_sr <= dim_n >> LB;
                // ---------------- issue
                issuing <= 1'b1;
                p_ti <= 8'd0;  p_tj <= 8'd0;  p_s <= 8'd0;  p_c <= 0;
                a_ti <= a_base;  a_s <= a_base;  pa <= a_base;
                b_tj <= b_base;  b_s <= b_base;  pb <= b_base;
                // ---------------- read-out
                rd_active <= 1'b0;  rr <= 0;  fin <= 1'b0;  fin_cnt <= 3'd0;
                c_ti <= 8'd0;  c_tj <= 8'd0;  c_tib <= c_base;  c_tile <= c_base;
                tiles_left <= (dim_m >> LB) * (dim_n >> LB);
            end else begin
                // ======================= ISSUE: one A row + one B row per clock
                if (issuing) begin
                    ra <= pa;  rb <= pb;
                    i_v     <= 1'b1;
                    i_pos   <= p_c;
                    i_first <= (p_s == 8'd0) && (p_c == 0);
                    i_last  <= (p_s == kt_n - 8'd1) && (p_c == N-1);
                    if (p_c != N-1) begin
                        p_c <= p_c + 1'b1;
                        pa  <= pa + a_sr;
                        pb  <= pb + b_sr;
                    end else begin
                        p_c <= 0;
                        if (p_s != kt_n - 8'd1) begin                  // next K block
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
                            issuing <= 1'b0;                            // all issued
                        end
                    end
                end

                // ======================= READ-OUT: shadow rows -> write_back
                if (rd_active) begin
                    rr   <= rr + 1'b1;
                    c_wp <= c_wp + c_sr;
                end
                if (fin_row) begin                                      // tile written
                    c_tj   <= c_last_tj ? 8'd0 : c_tj + 8'd1;
                    if (c_last_tj) begin
                        c_ti  <= c_ti + 8'd1;
                        c_tib <= c_tib + c_di;
                    end
                    c_tile     <= c_tile_nx;
                    tiles_left <= tiles_left - 16'd1;
                    if (tiles_left == 16'd1) fin <= 1'b1;
                end
                if (tile_ready) begin                                   // new tile ready
                    rd_active <= 1'b1;
                    rr        <= 0;
                    c_wp      <= fin_row ? c_tile_nx : c_tile;
                end else if (fin_row) begin
                    rd_active <= 1'b0;
                end

                // ======================= FINISH: wait for the last BRAM C write
                if (fin) begin
                    fin_cnt <= fin_cnt + 3'd1;
                    if (fin_cnt == 3'd4) begin
                        fin  <= 1'b0;
                        busy <= 1'b0;
                        done <= 1'b1;
                    end
                end
            end
        end
    end
endmodule
