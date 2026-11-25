`timescale 1ns/1ps
// ============================================================================
// mm_axis_loader - DMA MM2S stream -> one matrix BRAM (port A)
//                         (blocks "stream_loader_a" and "stream_loader_b")
//
// v2: one loader per matrix. stream_loader_a is fed by DMA 0 (HP0) and
// writes Matrix A BRAM, stream_loader_b by DMA 1 (HP2) into Matrix B BRAM,
// so A and B load at the same time.
//
// One 128-bit beat = one BRAM row = 8 int16 values (element 0 in [15:0]).
//   load_arm (pulse) : write pointer <= load_addr, rows_loaded <= 0
// Every beat is written at the pointer, then the pointer increments.
// v2.7: load_done pulses for one clock after the beat with TLAST (the end of
// one DMA transfer) has been written into the BRAM; prog_ctrl counts it as
// event 6 (loader A) or 7 (loader B) for the WAIT instruction.
// The stream is always accepted (a BRAM takes one row every clock).
// ============================================================================
module mm_axis_loader #(
    parameter N     = 8,
    parameter DW    = 16,
    parameter DEPTH = 512
)(
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 aclk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF S_AXIS, ASSOCIATED_RESET aresetn" *)
    input  wire                      aclk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 aresetn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire                      aresetn,
    // ---------------- control (from mm_axil_regs)
    input  wire                      load_arm,
    input  wire [$clog2(DEPTH)-1:0]  load_addr,
    output reg  [15:0]               rows_loaded,
    output reg                       load_done,   // v2.7: transfer finished
    // ---------------- AXI-Stream slave (from AXI DMA M_AXIS_MM2S)
    input  wire [N*DW-1:0]           s_axis_tdata,
    input  wire [N*DW/8-1:0]         s_axis_tkeep,
    input  wire                      s_axis_tlast,
    input  wire                      s_axis_tvalid,
    output wire                      s_axis_tready,
    // ---------------- BRAM write port (matrix BRAM, port A)
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM CLK" *)
    (* X_INTERFACE_PARAMETER = "MASTER_TYPE OTHER,MEM_WIDTH 128,MEM_SIZE 8192,READ_LATENCY 1" *)
    output wire                      bram_clk,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM RST" *)
    output wire                      bram_rst,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM EN" *)
    output reg                       bram_en,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM WE" *)
    output reg  [0:0]                bram_we,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM ADDR" *)
    output reg  [$clog2(DEPTH)-1:0]  bram_addr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM DIN" *)
    output reg  [N*DW-1:0]           bram_wrdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM DOUT" *)
    input  wire [N*DW-1:0]           bram_rddata
);
    localparam AB = $clog2(DEPTH);
    wire rst = ~aresetn;

    reg  [AB-1:0] ptr;
    reg           last_q;                // the TLAST beat is being written now
    wire          beat = s_axis_tvalid & s_axis_tready;

    assign s_axis_tready = aresetn;
    assign bram_clk      = aclk;
    assign bram_rst      = 1'b0;

    always @(posedge aclk) begin
        if (rst) begin
            ptr <= {AB{1'b0}};  rows_loaded <= 16'd0;
            last_q <= 1'b0;  load_done <= 1'b0;
            bram_en <= 1'b0;  bram_we <= 1'b0;  bram_addr <= 0;  bram_wrdata <= 0;
        end else begin
            bram_en <= 1'b0;  bram_we <= 1'b0;
            last_q    <= 1'b0;
            load_done <= last_q;            // one clock after the BRAM write
            if (load_arm) begin
                ptr         <= load_addr;
                rows_loaded <= 16'd0;
            end else if (beat) begin
                bram_en     <= 1'b1;  bram_we <= 1'b1;
                bram_addr   <= ptr;   bram_wrdata <= s_axis_tdata;
                ptr         <= ptr + 1'b1;
                rows_loaded <= rows_loaded + 16'd1;
                last_q      <= s_axis_tlast;
            end
        end
    end
endmodule
