`timescale 1ns/1ps
// ============================================================================
// axis_bfm - AXI-Stream BFMs used in place of the AXI DMA.
// axis_master_bfm : acts like DMA MM2S.  u_m.send(data, last)
//                   gap_pct = chance (0-100) of an idle clock before a beat
// axis_slave_bfm  : acts like DMA S2MM. Collects beats into data[]/last[]/
//                   keep[]; count = beats received; ready_pct = chance that
//                   TREADY is high in a clock (back-pressure test).
// ============================================================================
module axis_master_bfm #(
    parameter W = 128
)(
    input  wire           aclk,
    output reg  [W-1:0]   tdata  = '0,
    output reg  [W/8-1:0] tkeep  = '1,
    output reg            tlast  = 1'b0,
    output reg            tvalid = 1'b0,
    input  wire           tready
);
    int gap_pct = 0;
    int seed    = 11;

    task automatic send(input [W-1:0] d, input bit last);
        @(negedge aclk);
        while ((($random(seed) & 32'h7FFF_FFFF) % 100) < gap_pct) begin
            tvalid = 1'b0;
            @(negedge aclk);
        end
        tdata = d;  tlast = last;  tkeep = '1;  tvalid = 1'b1;
        @(negedge aclk);
        while (!tready) @(negedge aclk);   // stays valid until accepted
        // accepted on the posedge before this negedge
        tvalid = 1'b0;  tlast = 1'b0;
    endtask
endmodule

module axis_slave_bfm #(
    parameter W   = 128,
    parameter MAX = 4096
)(
    input  wire           aclk,
    input  wire [W-1:0]   tdata,
    input  wire [W/8-1:0] tkeep,
    input  wire           tlast,
    input  wire           tvalid,
    output reg            tready = 1'b0
);
    int ready_pct = 100;
    int seed      = 23;
    int count     = 0;
    logic [W-1:0]   data [0:MAX-1];
    logic [W/8-1:0] keep [0:MAX-1];
    logic           last [0:MAX-1];

    always @(negedge aclk)
        tready = ((($random(seed) & 32'h7FFF_FFFF) % 100) < ready_pct);

    always @(posedge aclk)
        if (tvalid && tready && count < MAX) begin
            data[count] <= tdata;
            keep[count] <= tkeep;
            last[count] <= tlast;
            count       <= count + 1;
        end

    task automatic clear();
        count = 0;
    endtask
endmodule
