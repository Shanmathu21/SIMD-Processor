`timescale 1ns/1ps
// ============================================================================
// mm_writeback - write-back stage                   (block "Write-back")
//
// One row of N 48-bit results arrives per clock (wb_v). Each lane:
//   qshift = 1 : y = sat16( (x + 2^(QF-1)) >>> QF )   Q15 result, rounded
//   qshift = 0 : y = sat16( x )                       plain integer result
// v2: three pipeline stages so the path fits a 125 MHz clock:
//   s1 register the row (it comes from the PE array's row multiplexer)
//   s2 round and shift          s3 saturate -> BRAM C write registers
// The row is written to Matrix C BRAM (port A) three clocks after wb_v.
// sat is a sticky flag (cleared by start) set when any lane saturates.
// v2.4: the vector_unit (MOV) can take the BRAM C port while write_back is
// idle (vu_c_en selects it); c_rddata passes the port's read data out.
// ============================================================================
module mm_writeback #(
    parameter N     = 8,
    parameter DW    = 16,
    parameter AW    = 48,
    parameter QF    = 15,
    parameter DEPTH = 512
)(
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 aclk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_RESET aresetn" *)
    input  wire                      aclk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 aresetn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire                      aresetn,
    input  wire                      start,      // clears sat
    input  wire                      qshift,
    input  wire                      wb_v,
    input  wire [$clog2(DEPTH)-1:0]  wb_addr,
    input  wire [N*AW-1:0]           row_acc,
    output reg                       sat,
    // ---------------- BRAM_C write port (Matrix C BRAM, port A)
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_C CLK" *)
    (* X_INTERFACE_PARAMETER = "MASTER_TYPE OTHER,MEM_WIDTH 128,MEM_SIZE 8192,READ_LATENCY 1" *)
    output wire                      bram_c_clk,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_C RST" *)
    output wire                      bram_c_rst,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_C EN" *)
    output wire                      bram_c_en,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_C WE" *)
    output wire [0:0]                bram_c_we,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_C ADDR" *)
    output wire [$clog2(DEPTH)-1:0]  bram_c_addr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_C DIN" *)
    output wire [N*DW-1:0]           bram_c_wrdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_C DOUT" *)
    input  wire [N*DW-1:0]           bram_c_rddata,
    // ---------------- v2.4: vector_unit shares this port (Matrix C port A)
    // only while write_back is idle; c_rddata returns the BRAM read data
    input  wire                      vu_c_en,
    input  wire                      vu_c_we,
    input  wire [$clog2(DEPTH)-1:0]  vu_c_addr,
    input  wire [N*DW-1:0]           vu_c_wdata,
    output wire [N*DW-1:0]           c_rddata
);
    wire rst = ~aresetn;

    localparam signed [AW-1:0] MAXV = {{(AW-DW+1){1'b0}}, {(DW-1){1'b1}}};
    localparam signed [AW-1:0] MINV = {{(AW-DW+1){1'b1}}, {(DW-1){1'b0}}};
    localparam signed [AW-1:0] HALF = {{(AW-QF){1'b0}}, 1'b1, {(QF-1){1'b0}}};
    localparam signed [DW-1:0] MAXO = {1'b0, {(DW-1){1'b1}}};
    localparam signed [DW-1:0] MINO = {1'b1, {(DW-1){1'b0}}};
    localparam AB = $clog2(DEPTH);

    // ---------------- s1: register the incoming row
    reg  [N*AW-1:0] row1;
    reg             v1;
    reg  [AB-1:0]   a1;
    // ---------------- s2: rounded / shifted lanes
    reg  [N*AW-1:0] row2;
    reg             v2;
    reg  [AB-1:0]   a2;

    wire [N*AW-1:0] r_row;
    wire [N*DW-1:0] y_row;
    wire [N-1:0]    s_row;

    genvar g;
    generate
        for (g = 0; g < N; g = g + 1) begin : g_lane
            wire signed [AW-1:0] x   = row1[g*AW +: AW];
            wire signed [AW-1:0] rnd = x + HALF;
            assign r_row[g*AW +: AW] = qshift ? (rnd >>> QF) : x;
            wire signed [AW-1:0] r   = row2[g*AW +: AW];
            wire hi = (r > MAXV);
            wire lo = (r < MINV);
            assign s_row[g]          = hi | lo;
            assign y_row[g*DW +: DW] = hi ? MAXO : (lo ? MINO : r[DW-1:0]);
        end
    endgenerate

    // ---------------- s3: BRAM C write registers
    reg             c_en_r, c_we_r;
    reg  [AB-1:0]   c_addr_r;
    reg  [N*DW-1:0] c_data_r;

    // v2.4: the vector_unit takes the port while it drives vu_c_en
    assign bram_c_clk    = aclk;
    assign bram_c_rst    = 1'b0;
    assign bram_c_en     = c_en_r | vu_c_en;
    assign bram_c_we     = vu_c_en ? vu_c_we    : c_we_r;
    assign bram_c_addr   = vu_c_en ? vu_c_addr  : c_addr_r;
    assign bram_c_wrdata = vu_c_en ? vu_c_wdata : c_data_r;
    assign c_rddata      = bram_c_rddata;

    always @(posedge aclk) begin
        row1 <= row_acc;  a1 <= wb_addr;
        row2 <= r_row;    a2 <= a1;
        if (rst) begin
            v1 <= 1'b0;  v2 <= 1'b0;
            c_en_r <= 1'b0;  c_we_r <= 1'b0;  sat <= 1'b0;
            c_addr_r <= 0;   c_data_r <= 0;
        end else begin
            v1 <= wb_v;
            v2 <= v1;
            c_en_r <= v2;
            c_we_r <= v2;
            if (v2) begin
                c_addr_r <= a2;
                c_data_r <= y_row;
            end
            if (start)               sat <= 1'b0;
            else if (v2 && (|s_row)) sat <= 1'b1;
        end
    end
endmodule
