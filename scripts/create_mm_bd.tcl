# ============================================================================
# create_mm_bd.tcl - block design "mm_system", version 2
#                                         (sourced by create_mm_project.tcl)
#
#  Xilinx IPs : ZYNQ7 Processing System (FCLK0 = 125 MHz, HP0 + HP2),
#               2 x AXI DMA  (DMA 0: A in + C out on HP0, DMA 1: B in on HP2),
#               AXI Interconnect (GP0 control), 2 x AXI SmartConnect (HP0, HP2),
#               3 x Block Memory Generator (Matrix A / B / C BRAM),
#               Processor System Reset, Concat (interrupts)
#  Our blocks : ctrl_regs, prog_ctrl (v2.2, loops/events v2.7), vector_unit (v2.4, lanes v2.5), stream_loader_a, stream_loader_b, sequencer,
#               transpose_feed, pe_array_8x8, write_back, stream_unloader
#               (module references - each is one box in the diagram)
#
#  v2 changes : outer-product PE array (no Cannon, no LUTRAM), double-buffered
#               transpose, shadow accumulators, one DMA + HP port per input
#               matrix, 125 MHz, pipelined write-back.
# ============================================================================
set bd_name mm_system
set clk_mhz 125
create_bd_design $bd_name

# newest installed version of the first IP name that exists
proc mm_ip {names} {
    foreach n $names {
        set defs [get_ipdefs -all -quiet -filter "NAME == $n"]
        if {[llength $defs] > 0} { return [lindex [lsort $defs] end] }
    }
    error "None of these IPs are installed: $names"
}
proc mm_net {src dsts} {
    foreach d $dsts { connect_bd_net [get_bd_pins $src] [get_bd_pins $d] }
}

# ---------------------------------------------------------------- Zynq PS
set ps7 [create_bd_cell -type ip -vlnv [mm_ip processing_system7] processing_system7_0]
apply_bd_automation -rule xilinx.com:bd_rule:processing_system7 \
    -config {make_external "FIXED_IO, DDR" apply_board_preset "1" Master "Disable" Slave "Disable"} $ps7
set_property -dict [list \
    CONFIG.PCW_FPGA0_PERIPHERAL_FREQMHZ $clk_mhz \
    CONFIG.PCW_USE_M_AXI_GP0 {1} \
    CONFIG.PCW_USE_S_AXI_HP0 {1} \
    CONFIG.PCW_S_AXI_HP0_DATA_WIDTH {64} \
    CONFIG.PCW_USE_S_AXI_HP2 {1} \
    CONFIG.PCW_S_AXI_HP2_DATA_WIDTH {64} \
    CONFIG.PCW_USE_FABRIC_INTERRUPT {1} \
    CONFIG.PCW_IRQ_F2P_INTR {1} \
] $ps7

# ---------------------------------------------------------------- AXI DMAs
# DMA 0: A into the PL (MM2S) and C back to DDR (S2MM), on HP0
set dma0 [create_bd_cell -type ip -vlnv [mm_ip axi_dma] axi_dma_0]
set_property -dict [list \
    CONFIG.c_include_sg {0} \
    CONFIG.c_sg_length_width {23} \
    CONFIG.c_m_axi_mm2s_data_width {128} \
    CONFIG.c_m_axis_mm2s_tdata_width {128} \
    CONFIG.c_m_axi_s2mm_data_width {128} \
    CONFIG.c_s_axis_s2mm_tdata_width {128} \
    CONFIG.c_mm2s_burst_size {16} \
    CONFIG.c_s2mm_burst_size {16} \
] $dma0
# DMA 1: B into the PL only (no S2MM channel), on HP2
set dma1 [create_bd_cell -type ip -vlnv [mm_ip axi_dma] axi_dma_1]
set_property -dict [list \
    CONFIG.c_include_sg {0} \
    CONFIG.c_sg_length_width {23} \
    CONFIG.c_include_s2mm {0} \
    CONFIG.c_m_axi_mm2s_data_width {128} \
    CONFIG.c_m_axis_mm2s_tdata_width {128} \
    CONFIG.c_mm2s_burst_size {16} \
] $dma1

# ---------------------------------------------------------------- BRAMs
# True dual port, 512 x 128 bit (= 4096 int16 = one 64x64 matrix), latency 1
proc mm_bram {name} {
    set b [create_bd_cell -type ip -vlnv [mm_ip blk_mem_gen] $name]
    set_property -dict [list \
        CONFIG.use_bram_block {Stand_Alone} \
        CONFIG.Memory_Type {True_Dual_Port_RAM} \
        CONFIG.Write_Width_A {128} CONFIG.Read_Width_A {128} CONFIG.Write_Depth_A {512} \
        CONFIG.Write_Width_B {128} CONFIG.Read_Width_B {128} \
        CONFIG.Enable_A {Use_ENA_Pin} CONFIG.Enable_B {Use_ENB_Pin} \
        CONFIG.Register_PortA_Output_of_Memory_Primitives {false} \
        CONFIG.Register_PortB_Output_of_Memory_Primitives {false} \
        CONFIG.Use_RSTA_Pin {false} CONFIG.Use_RSTB_Pin {false} \
        CONFIG.Port_B_Clock {100} CONFIG.Port_B_Write_Rate {50} CONFIG.Port_B_Enable_Rate {100} \
    ] $b
    return $b
}
mm_bram bram_matrix_a
mm_bram bram_matrix_b
mm_bram bram_matrix_c

# ---------------------------------------------------------------- our blocks
foreach {cell module} {
    ctrl_regs        mm_axil_regs
    prog_ctrl        mm_prog_ctrl
    vector_unit      mm_vector_unit
    stream_loader_a  mm_axis_loader
    stream_loader_b  mm_axis_loader
    sequencer        mm_tile_ctrl
    transpose_feed   mm_transpose_feed
    pe_array_8x8     mm_pe_array
    write_back       mm_writeback
    stream_unloader  mm_axis_unloader
} {
    create_bd_cell -type module -reference $module $cell
}
set_property CONFIG.CLK_MHZ $clk_mhz [get_bd_cells ctrl_regs]

set cc [create_bd_cell -type ip -vlnv [mm_ip {xlconcat ilconcat}] irq_concat]
set_property CONFIG.NUM_PORTS {4} $cc

# ---------------------------------------------------------------- AXI buses
# GP0 (control): PS -> AXI Interconnect -> DMA 0 regs, DMA 1 regs, ctrl_regs
apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config {Clk_master {Auto} Clk_slave {Auto} Clk_xbar {Auto} \
    Master {/processing_system7_0/M_AXI_GP0} Slave {/axi_dma_0/S_AXI_LITE} ddr_seg {Auto} \
    intc_ip {New AXI Interconnect} master_apm {0}} [get_bd_intf_pins axi_dma_0/S_AXI_LITE]
apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config {Clk_master {Auto} Clk_slave {Auto} Clk_xbar {Auto} \
    Master {/processing_system7_0/M_AXI_GP0} Slave {/axi_dma_1/S_AXI_LITE} ddr_seg {Auto} \
    intc_ip {Auto} master_apm {0}} [get_bd_intf_pins axi_dma_1/S_AXI_LITE]
apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config {Clk_master {Auto} Clk_slave {Auto} Clk_xbar {Auto} \
    Master {/processing_system7_0/M_AXI_GP0} Slave {/ctrl_regs/S_AXI} ddr_seg {Auto} \
    intc_ip {Auto} master_apm {0}} [get_bd_intf_pins ctrl_regs/S_AXI]
# HP0 (data, A in + C out): DMA 0 MM2S + S2MM -> SmartConnect -> PS DDR
apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config {Clk_master {Auto} Clk_slave {Auto} Clk_xbar {Auto} \
    Master {/axi_dma_0/M_AXI_MM2S} Slave {/processing_system7_0/S_AXI_HP0} ddr_seg {Auto} \
    intc_ip {New AXI SmartConnect} master_apm {0}} [get_bd_intf_pins processing_system7_0/S_AXI_HP0]
apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config {Clk_master {Auto} Clk_slave {Auto} Clk_xbar {Auto} \
    Master {/axi_dma_0/M_AXI_S2MM} Slave {/processing_system7_0/S_AXI_HP0} ddr_seg {Auto} \
    intc_ip {Auto} master_apm {0}} [get_bd_intf_pins axi_dma_0/M_AXI_S2MM]
# HP2 (data, B in): DMA 1 MM2S -> its own SmartConnect -> PS DDR (other DDR port)
apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config {Clk_master {Auto} Clk_slave {Auto} Clk_xbar {Auto} \
    Master {/axi_dma_1/M_AXI_MM2S} Slave {/processing_system7_0/S_AXI_HP2} ddr_seg {Auto} \
    intc_ip {New AXI SmartConnect} master_apm {0}} [get_bd_intf_pins processing_system7_0/S_AXI_HP2]

# ---------------------------------------------------------------- clock / reset
set clk  [get_bd_pins processing_system7_0/FCLK_CLK0]
set rstc [lindex [get_bd_cells -filter {VLNV =~ "*proc_sys_reset*"}] 0]
set rstn [get_bd_pins $rstc/peripheral_aresetn]
foreach c {prog_ctrl vector_unit stream_loader_a stream_loader_b sequencer transpose_feed pe_array_8x8 write_back stream_unloader} {
    connect_bd_net $clk  [get_bd_pins $c/aclk]
    connect_bd_net $rstn [get_bd_pins $c/aresetn]
}

# ---------------------------------------------------------------- streams + BRAM ports
connect_bd_intf_net [get_bd_intf_pins axi_dma_0/M_AXIS_MM2S]   [get_bd_intf_pins stream_loader_a/S_AXIS]
connect_bd_intf_net [get_bd_intf_pins axi_dma_1/M_AXIS_MM2S]   [get_bd_intf_pins stream_loader_b/S_AXIS]
connect_bd_intf_net [get_bd_intf_pins stream_unloader/M_AXIS]  [get_bd_intf_pins axi_dma_0/S_AXIS_S2MM]
connect_bd_intf_net [get_bd_intf_pins stream_loader_a/BRAM]    [get_bd_intf_pins bram_matrix_a/BRAM_PORTA]
connect_bd_intf_net [get_bd_intf_pins sequencer/BRAM_A]        [get_bd_intf_pins bram_matrix_a/BRAM_PORTB]
connect_bd_intf_net [get_bd_intf_pins stream_loader_b/BRAM]    [get_bd_intf_pins bram_matrix_b/BRAM_PORTA]
connect_bd_intf_net [get_bd_intf_pins sequencer/BRAM_B]        [get_bd_intf_pins bram_matrix_b/BRAM_PORTB]
connect_bd_intf_net [get_bd_intf_pins write_back/BRAM_C]       [get_bd_intf_pins bram_matrix_c/BRAM_PORTA]
connect_bd_intf_net [get_bd_intf_pins stream_unloader/BRAM_C]  [get_bd_intf_pins bram_matrix_c/BRAM_PORTB]

# ---------------------------------------------------------------- control nets
# v2.2: ctrl_regs -> prog_ctrl (register mode passes through, program mode
# takes over) -> sequencer / write_back
foreach p {start dim_m dim_n dim_k a_base b_base c_base ta qshift} { mm_net ctrl_regs/$p prog_ctrl/r_$p }
foreach p {start dim_m dim_n dim_k a_base b_base c_base ta} { mm_net prog_ctrl/$p sequencer/$p }
mm_net prog_ctrl/start             write_back/start
mm_net prog_ctrl/qshift            write_back/qshift
mm_net sequencer/busy              prog_ctrl/seq_busy
mm_net sequencer/done              prog_ctrl/seq_done
mm_net write_back/sat              {ctrl_regs/sat prog_ctrl/wb_sat}
mm_net prog_ctrl/busy              ctrl_regs/busy
mm_net prog_ctrl/reg_done          ctrl_regs/done
foreach p {prog_run prog_abort imem_we imem_waddr imem_wdata imem_raddr} { mm_net ctrl_regs/$p prog_ctrl/$p }
foreach p {imem_rdata prog_running prog_done prog_fault prog_sat prog_pc exc_pc exc_cause prog_irq} {
    mm_net prog_ctrl/$p ctrl_regs/$p
}
mm_net ctrl_regs/prog_entry prog_ctrl/prog_entry
# v2.7: events / signals / loop depth between ctrl_regs and prog_ctrl; the
# loaders report finished DMA transfers (events 6 and 7 for WAIT)
foreach p {ev_inc ev_clr sig_clr} { mm_net ctrl_regs/$p prog_ctrl/$p }
foreach p {ev_count sig_flags sig_count prog_waiting loop_depth} { mm_net prog_ctrl/$p ctrl_regs/$p }
mm_net stream_loader_a/load_done prog_ctrl/load_a_done
mm_net stream_loader_b/load_done prog_ctrl/load_b_done

# v2.4: vector_unit (MOV). Commands from prog_ctrl; it shares the compute-side
# BRAM ports through the sequencer (A, B port B) and write_back (C port A).
foreach p {vu_start vu_src_mem vu_src_row vu_dst_mem vu_dst_row vu_rows} { mm_net prog_ctrl/$p vector_unit/$p }
foreach p {vu_busy vu_done} { mm_net vector_unit/$p prog_ctrl/$p }
# v2.5: vector instructions run on PE row 0 of the PE array (8 lanes)
foreach p {vu_op vu_q15 vu_scalar vu_y_mem vu_y_row vu_shift} { mm_net prog_ctrl/$p vector_unit/$p }
mm_net vector_unit/vu_sat prog_ctrl/vu_sat
foreach p {vmode lane_v lane_x lane_b lane_c} { mm_net vector_unit/$p pe_array_8x8/$p }
mm_net pe_array_8x8/lane_res vector_unit/lane_res
foreach p {vu_a_en vu_a_we vu_a_addr vu_a_wdata vu_b_en vu_b_we vu_b_addr vu_b_wdata} {
    mm_net vector_unit/$p sequencer/$p
}
foreach p {vu_c_en vu_c_we vu_c_addr vu_c_wdata} { mm_net vector_unit/$p write_back/$p }
mm_net write_back/c_rddata vector_unit/c_rddata
mm_net ctrl_regs/load_a_arm        stream_loader_a/load_arm
mm_net ctrl_regs/load_a_addr       stream_loader_a/load_addr
mm_net stream_loader_a/rows_loaded ctrl_regs/rows_a
mm_net ctrl_regs/load_b_arm        stream_loader_b/load_arm
mm_net ctrl_regs/load_b_addr       stream_loader_b/load_addr
mm_net stream_loader_b/rows_loaded ctrl_regs/rows_b
foreach p {unload_go unload_addr unload_rows} { mm_net ctrl_regs/$p stream_unloader/$p }
mm_net stream_unloader/unload_busy ctrl_regs/unload_busy

# ---------------------------------------------------------------- datapath nets
mm_net sequencer/feed_v      transpose_feed/in_v
mm_net sequencer/feed_pos    transpose_feed/in_pos
mm_net sequencer/feed_first  transpose_feed/in_first
mm_net sequencer/feed_last   transpose_feed/in_last
mm_net sequencer/feed_ta     transpose_feed/ta
mm_net sequencer/feed_a      {transpose_feed/a_row vector_unit/a_rddata}
mm_net sequencer/feed_b      {transpose_feed/b_row vector_unit/b_rddata}
foreach p {a_vec b_vec mac_v mac_first mac_last} { mm_net transpose_feed/$p pe_array_8x8/$p }
mm_net pe_array_8x8/tile_ready sequencer/tile_ready
mm_net sequencer/pe_rd_row     pe_array_8x8/pe_rd_row
mm_net pe_array_8x8/row_acc    write_back/row_acc
mm_net sequencer/wb_v          write_back/wb_v
mm_net sequencer/wb_addr       write_back/wb_addr

# ---------------------------------------------------------------- interrupts
mm_net ctrl_regs/irq            irq_concat/In0
mm_net axi_dma_0/mm2s_introut   irq_concat/In1
mm_net axi_dma_0/s2mm_introut   irq_concat/In2
mm_net axi_dma_1/mm2s_introut   irq_concat/In3
mm_net irq_concat/dout          processing_system7_0/IRQ_F2P

# ---------------------------------------------------------------- addresses
# fixed, so the software can rely on them
assign_bd_address
foreach s [get_bd_addr_segs -of_objects [get_bd_addr_spaces processing_system7_0/Data]] {
    if {[string match *axi_dma_0* $s]} { set_property offset 0x40400000 $s }
    if {[string match *axi_dma_1* $s]} { set_property offset 0x40410000 $s }
    if {[string match *ctrl_regs* $s]} { set_property offset 0x43C00000 $s }
}

# ---------------------------------------------------------------- finish
regenerate_bd_layout
validate_bd_design
save_bd_design

puts "INFO: address map (use these in Vitis / mm_accel.h):"
foreach s [get_bd_addr_segs -of_objects [get_bd_addr_spaces processing_system7_0/Data]] {
    puts [format "   %-45s 0x%08X  %s" $s [get_property offset $s] [get_property range $s]]
}

set wrapper [make_wrapper -files [get_files ${bd_name}.bd] -top]
add_files -norecurse [list $wrapper]
set_property top ${bd_name}_wrapper [current_fileset]
update_compile_order -fileset sources_1
puts "INFO: block design $bd_name created. Next: source scripts/build_bitstream.tcl"
