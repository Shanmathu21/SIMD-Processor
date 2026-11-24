# ============================================================================
# create_mm_bd.tcl - block design "mm_system"   (sourced by create_mm_project.tcl)
#
#  Xilinx IPs : ZYNQ7 Processing System, AXI DMA (128-bit streams),
#               AXI Interconnect (GP0) + AXI SmartConnect (HP0),
#               3 x Block Memory Generator (Matrix A / B / C BRAM),
#               Processor System Reset, Concat (interrupts)
#  Our blocks : ctrl_regs, stream_loader, sequencer, lutram_pingpong,
#               pe_array_8x8, write_back, stream_unloader  (module references)
# ============================================================================
set bd_name mm_system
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
    CONFIG.PCW_FPGA0_PERIPHERAL_FREQMHZ {100} \
    CONFIG.PCW_USE_M_AXI_GP0 {1} \
    CONFIG.PCW_USE_S_AXI_HP0 {1} \
    CONFIG.PCW_S_AXI_HP0_DATA_WIDTH {64} \
    CONFIG.PCW_USE_FABRIC_INTERRUPT {1} \
    CONFIG.PCW_IRQ_F2P_INTR {1} \
] $ps7

# ---------------------------------------------------------------- AXI DMA
set dma [create_bd_cell -type ip -vlnv [mm_ip axi_dma] axi_dma_0]
set_property -dict [list \
    CONFIG.c_include_sg {0} \
    CONFIG.c_sg_length_width {23} \
    CONFIG.c_m_axi_mm2s_data_width {128} \
    CONFIG.c_m_axis_mm2s_tdata_width {128} \
    CONFIG.c_m_axi_s2mm_data_width {128} \
    CONFIG.c_s_axis_s2mm_tdata_width {128} \
    CONFIG.c_mm2s_burst_size {16} \
    CONFIG.c_s2mm_burst_size {16} \
] $dma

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
    stream_loader    mm_axis_loader
    sequencer        mm_tile_ctrl
    lutram_pingpong  mm_lutram_buf
    pe_array_8x8     mm_pe_array
    write_back       mm_writeback
    stream_unloader  mm_axis_unloader
} {
    create_bd_cell -type module -reference $module $cell
}

set cc [create_bd_cell -type ip -vlnv [mm_ip {xlconcat ilconcat}] irq_concat]
set_property CONFIG.NUM_PORTS {3} $cc

# ---------------------------------------------------------------- AXI buses
# GP0 (control): PS -> AXI Interconnect -> DMA registers + ctrl_regs
apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config {Clk_master {Auto} Clk_slave {Auto} Clk_xbar {Auto} \
    Master {/processing_system7_0/M_AXI_GP0} Slave {/axi_dma_0/S_AXI_LITE} ddr_seg {Auto} \
    intc_ip {New AXI Interconnect} master_apm {0}} [get_bd_intf_pins axi_dma_0/S_AXI_LITE]
apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config {Clk_master {Auto} Clk_slave {Auto} Clk_xbar {Auto} \
    Master {/processing_system7_0/M_AXI_GP0} Slave {/ctrl_regs/S_AXI} ddr_seg {Auto} \
    intc_ip {Auto} master_apm {0}} [get_bd_intf_pins ctrl_regs/S_AXI]
# HP0 (data): DMA MM2S + S2MM -> SmartConnect -> PS DDR
apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config {Clk_master {Auto} Clk_slave {Auto} Clk_xbar {Auto} \
    Master {/axi_dma_0/M_AXI_MM2S} Slave {/processing_system7_0/S_AXI_HP0} ddr_seg {Auto} \
    intc_ip {New AXI SmartConnect} master_apm {0}} [get_bd_intf_pins processing_system7_0/S_AXI_HP0]
apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config {Clk_master {Auto} Clk_slave {Auto} Clk_xbar {Auto} \
    Master {/axi_dma_0/M_AXI_S2MM} Slave {/processing_system7_0/S_AXI_HP0} ddr_seg {Auto} \
    intc_ip {Auto} master_apm {0}} [get_bd_intf_pins axi_dma_0/M_AXI_S2MM]

# ---------------------------------------------------------------- clock / reset
set clk  [get_bd_pins processing_system7_0/FCLK_CLK0]
set rstc [lindex [get_bd_cells -filter {VLNV =~ "*proc_sys_reset*"}] 0]
set rstn [get_bd_pins $rstc/peripheral_aresetn]
foreach c {stream_loader sequencer lutram_pingpong pe_array_8x8 write_back stream_unloader} {
    connect_bd_net $clk [get_bd_pins $c/aclk]
}
foreach c {stream_loader sequencer pe_array_8x8 write_back stream_unloader} {
    connect_bd_net $rstn [get_bd_pins $c/aresetn]
}

# ---------------------------------------------------------------- streams + BRAM ports
connect_bd_intf_net [get_bd_intf_pins axi_dma_0/M_AXIS_MM2S]   [get_bd_intf_pins stream_loader/S_AXIS]
connect_bd_intf_net [get_bd_intf_pins stream_unloader/M_AXIS]  [get_bd_intf_pins axi_dma_0/S_AXIS_S2MM]
connect_bd_intf_net [get_bd_intf_pins stream_loader/BRAM_A]    [get_bd_intf_pins bram_matrix_a/BRAM_PORTA]
connect_bd_intf_net [get_bd_intf_pins sequencer/BRAM_A]        [get_bd_intf_pins bram_matrix_a/BRAM_PORTB]
connect_bd_intf_net [get_bd_intf_pins stream_loader/BRAM_B]    [get_bd_intf_pins bram_matrix_b/BRAM_PORTA]
connect_bd_intf_net [get_bd_intf_pins sequencer/BRAM_B]        [get_bd_intf_pins bram_matrix_b/BRAM_PORTB]
connect_bd_intf_net [get_bd_intf_pins write_back/BRAM_C]       [get_bd_intf_pins bram_matrix_c/BRAM_PORTA]
connect_bd_intf_net [get_bd_intf_pins stream_unloader/BRAM_C]  [get_bd_intf_pins bram_matrix_c/BRAM_PORTB]

# ---------------------------------------------------------------- control nets
foreach p {start dim_m dim_n dim_k a_base b_base c_base ta} { mm_net ctrl_regs/$p sequencer/$p }
mm_net ctrl_regs/start            write_back/start
mm_net ctrl_regs/qshift           write_back/qshift
mm_net sequencer/busy             ctrl_regs/busy
mm_net sequencer/done             ctrl_regs/done
mm_net write_back/sat             ctrl_regs/sat
foreach p {load_arm load_addr load_dest}     { mm_net ctrl_regs/$p stream_loader/$p }
mm_net stream_loader/rows_loaded  ctrl_regs/rows_loaded
foreach p {unload_go unload_addr unload_rows} { mm_net ctrl_regs/$p stream_unloader/$p }
mm_net stream_unloader/unload_busy ctrl_regs/unload_busy

# ---------------------------------------------------------------- datapath nets
foreach p {lut_wr_v lut_wr_row lut_wr_slot lut_wr_ta lut_wr_a lut_wr_b lut_rd_slot} {
    mm_net sequencer/$p lutram_pingpong/$p
}
foreach p {a_all b_all}  { mm_net lutram_pingpong/$p pe_array_8x8/$p }
foreach p {pe_fire pe_shift pe_mac_v pe_mac_first pe_rd_row} { mm_net sequencer/$p pe_array_8x8/$p }
mm_net pe_array_8x8/pe_busy  sequencer/pe_busy
mm_net pe_array_8x8/row_acc  write_back/row_acc
mm_net sequencer/wb_v        write_back/wb_v
mm_net sequencer/wb_addr     write_back/wb_addr

# ---------------------------------------------------------------- interrupts
mm_net ctrl_regs/irq            irq_concat/In0
mm_net axi_dma_0/mm2s_introut   irq_concat/In1
mm_net axi_dma_0/s2mm_introut   irq_concat/In2
mm_net irq_concat/dout          processing_system7_0/IRQ_F2P

# ---------------------------------------------------------------- finish
assign_bd_address
regenerate_bd_layout
validate_bd_design
save_bd_design

puts "INFO: address map (use these in Vitis / xparameters.h):"
foreach s [get_bd_addr_segs -of_objects [get_bd_addr_spaces processing_system7_0/Data]] {
    puts [format "   %-45s 0x%08X  %s" $s [get_property offset $s] [get_property range $s]]
}

set wrapper [make_wrapper -files [get_files ${bd_name}.bd] -top]
add_files -norecurse [list $wrapper]
set_property top ${bd_name}_wrapper [current_fileset]
update_compile_order -fileset sources_1
puts "INFO: block design $bd_name created. Next: source scripts/build_bitstream.tcl"
